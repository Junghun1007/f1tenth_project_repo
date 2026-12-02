import http from "node:http";
import type { ClientChannel } from "ssh2";
import type { Result, SessionEnded } from "../core/api";
import { attachCommand, killCommand, lastLogCommand, nomachineCommand, startCommand, stopCommand, timestamp } from "../core/commands";
import { remotePath, shQuote } from "../core/shell";
import { canStart } from "../core/conflicts";
import { parseRemoteStatus, parseTailscale, REMOTE_STATUS_SCRIPT } from "../core/status";
import type { Profile, StatusSnapshot } from "../core/types";
import { targets, type Target } from "../core/route";
import { NEED_PASSPHRASE, SshManager, type SshConnectOptions } from "./ssh";
import { tailscaleStatusJson } from "./tailscale";
import { probe } from "./probe";

export interface ServiceEvents {
  status(s: StatusSnapshot): void;
  sessionEnded(e: SessionEnded): void;
  termData(id: number, data: string): void;
  termExit(id: number): void;
  webUrl(url: string | null): void;
}

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
const errMsg = (e: unknown) => (e instanceof Error ? e.message : String(e));

export const SUDOERS_HINT = (user: string) =>
  `젯슨에서 sudo visudo -f /etc/sudoers.d/nomachine 로 다음 한 줄을 넣으세요:\n${user} ALL=(root) NOPASSWD: /usr/NX/bin/nxserver --shutdown, /usr/NX/bin/nxserver --startup`;

export class LauncherService {
  readonly ssh = new SshManager();
  private profile: Profile | null = null;
  /** 이번 연결에 쓴 경로·주소 */
  private target: Target | null = null;
  private pollTimer: NodeJS.Timeout | null = null;
  private slow = false;
  private snapshot: StatusSnapshot = { ssh: "disconnected", tailscale: { state: "unknown" }, webReady: false };
  private known = new Set<string>();
  private stopping = new Set<string>();
  private terms = new Map<number, ClientChannel>();
  private nextTerm = 1;
  private webLocalPort: number | null = null;

  constructor(private ev: ServiceEvents) {
    this.ssh.on("state", (s) => {
      this.snapshot = { ...this.snapshot, ssh: s };
      this.ev.status(this.snapshot);
      if (s === "connected") this.poll();
    });
    this.ssh.on("rtt", (ms: number) => (this.snapshot.rttMs = ms));
  }

  runningCount(): number {
    return this.snapshot.remote?.sessions.length ?? 0;
  }

  setSlow(slow: boolean) {
    this.slow = slow;
  }

  /** 연결 방식에 맞는 주소를 고른다. 자동이면 같은 와이파이 주소가 바로 응답할 때만 그쪽을 쓴다 */
  private async pickTarget(profile: Profile): Promise<Target | null> {
    const list = targets(profile);
    if (list.length <= 1) return list[0] ?? null;
    for (const t of list.slice(0, -1)) {
      if ((await probe(t.host, profile.port, 800)).ok) return t;
    }
    return list[list.length - 1];
  }

  async connect(
    profile: Profile, verifierFor: (host: string) => SshConnectOptions["verifyHost"], passphrase?: string,
  ): Promise<Result & { needPassphrase?: boolean }> {
    this.disconnect();
    const target = await this.pickTarget(profile);
    if (!target) return { ok: false, error: "접속할 주소가 없습니다 (연결 방식에 맞는 주소를 입력하세요)" };
    this.profile = profile;
    this.target = target;
    try {
      await this.ssh.connect({ host: target.host, port: profile.port, user: profile.user, keyPath: profile.keyPath, passphrase, verifyHost: verifierFor(target.host) });
    } catch (e) {
      const m = errMsg(e);
      if (m === NEED_PASSPHRASE) return { ok: false, needPassphrase: true };
      if (/authentication/i.test(m)) {
        return { ok: false, error: `키 인증에 실패했습니다. 젯슨에 공개키를 등록하세요: ssh-copy-id -i ${profile.keyPath}.pub ${profile.user}@${target.host}` };
      }
      if (target.via === "lan" && /ENOTFOUND|EHOSTUNREACH|ETIMEDOUT|ECONNREFUSED|Timed out/i.test(m)) {
        return { ok: false, error: `같은 와이파이 주소(${target.host})로 접속하지 못했습니다: ${m}` };
      }
      return { ok: false, error: m };
    }
    try {
      this.webLocalPort = await this.ssh.forward(profile.webPort);
    } catch {
      this.webLocalPort = null;
    }
    this.known.clear();
    this.schedule(0);
    return { ok: true };
  }

  disconnect() {
    if (this.pollTimer) clearTimeout(this.pollTimer);
    this.pollTimer = null;
    for (const ch of this.terms.values()) ch.close();
    this.terms.clear();
    this.ssh.close();
    this.webLocalPort = null;
    this.profile = null;
    this.target = null;
    this.snapshot = { ssh: "disconnected", tailscale: { state: "unknown" }, webReady: false };
    this.ev.webUrl(null);
    this.ev.status(this.snapshot);
  }

  private schedule(ms: number) {
    if (this.pollTimer) clearTimeout(this.pollTimer);
    this.pollTimer = setTimeout(() => this.poll(), ms);
  }

  private polling = false;
  private pollAgain = false;

  /** 폴링은 한 번에 하나만. 도는 중에 요청이 오면 끝난 뒤 바로 한 번 더 돈다 (늦게 끝난 옛 결과가 새 결과를 덮지 않게). */
  private async poll() {
    if (this.polling) {
      this.pollAgain = true;
      return;
    }
    this.polling = true;
    try {
      await this.pollOnce();
    } finally {
      this.polling = false;
    }
    if (this.pollAgain && this.profile) {
      this.pollAgain = false;
      this.schedule(0);
    }
  }

  private async pollOnce() {
    const profile = this.profile;
    if (!profile) return;
    const target = this.target ?? { via: "tailscale" as const, host: profile.host };
    const [tsJson, reach] = await Promise.all([tailscaleStatusJson(), probe(target.host, profile.port)]);
    const tailscale = parseTailscale(tsJson, profile.host);
    let remote = this.snapshot.remote;
    let error: string | undefined;
    if (this.ssh.state === "connected") {
      try {
        const r = await this.ssh.exec(REMOTE_STATUS_SCRIPT, 6000);
        remote = parseRemoteStatus(r.stdout);
      } catch (e) {
        error = errMsg(e);
      }
    }
    const webReady = await this.webAlive();
    if (remote) this.detectEnded(remote.sessions.map((s) => s.name));
    const webUrl = this.webLocalPort ? `http://127.0.0.1:${this.webLocalPort}/` : undefined;
    const wasReady = this.snapshot.webReady;
    this.snapshot = { ssh: this.ssh.state, rttMs: this.snapshot.rttMs, via: target.via, activeHost: target.host, tailscale, reach, remote, webReady, webUrl, error };
    this.ev.status(this.snapshot);
    if (webReady !== wasReady) this.ev.webUrl(webReady && webUrl ? webUrl : null);
    if (this.profile === profile) this.schedule(this.slow ? 10000 : 2000);
  }

  private webAlive(): Promise<boolean> {
    const port = this.webLocalPort;
    if (!port || this.ssh.state !== "connected") return Promise.resolve(false);
    return new Promise((resolve) => {
      const req = http.get({ host: "127.0.0.1", port, path: "/api/params", timeout: 1500 }, (res) => {
        res.resume();
        resolve(res.statusCode === 200);
      });
      req.on("timeout", () => req.destroy());
      req.on("error", () => resolve(false));
    });
  }

  /** 앱이 멈추지 않았는데 사라진 세션 → 마지막 로그 50줄을 알린다 */
  private detectEnded(names: string[]) {
    const now = new Set(names);
    for (const n of this.known) {
      if (!now.has(n) && !this.stopping.has(n)) {
        this.ssh.exec(lastLogCommand(n)).then(
          (r) => this.ev.sessionEnded({ name: n, log: r.stdout }),
          () => this.ev.sessionEnded({ name: n, log: "" }),
        );
      }
      this.stopping.delete(n);
    }
    this.known = now;
  }

  private sessions() {
    return this.snapshot.remote?.sessions ?? [];
  }

  async start(profile: Profile, presetId: string, opts?: { useDefaults?: boolean }): Promise<Result> {
    const found = profile.presets.find((p) => p.id === presetId);
    const preset = found && opts?.useDefaults ? { ...found, useDefaults: true } : found;
    if (!preset) return { ok: false, error: "프리셋을 찾을 수 없습니다" };
    if (this.snapshot.remote && !this.snapshot.remote.tmux) return { ok: false, error: "젯슨에 tmux가 없습니다: sudo apt install tmux" };
    const gate = canStart(preset, this.sessions());
    if (!gate.ok) return { ok: false, error: gate.reason };
    try {
      const r = await this.ssh.exec(startCommand(profile, preset, timestamp()));
      if (r.code !== 0) return { ok: false, error: r.stderr.trim() || `시작 실패 (code ${r.code})` };
      this.schedule(300);
      return { ok: true };
    } catch (e) {
      return { ok: false, error: errMsg(e) };
    }
  }

  async stop(name: string): Promise<Result<{ stopped: boolean }>> {
    this.stopping.add(name);
    try {
      await this.ssh.exec(stopCommand(name));
      for (let i = 0; i < 15; i++) {
        await sleep(1000);
        const r = await this.ssh.exec(`tmux has-session -t ${shQuote(name)} 2>/dev/null`);
        if (r.code !== 0) {
          this.schedule(0);
          return { ok: true, value: { stopped: true } };
        }
      }
      return { ok: true, value: { stopped: false } };
    } catch (e) {
      this.stopping.delete(name);
      return { ok: false, error: errMsg(e) };
    }
  }

  async kill(name: string): Promise<Result> {
    this.stopping.add(name);
    try {
      await this.ssh.exec(killCommand(name));
      this.schedule(0);
      return { ok: true };
    } catch (e) {
      return { ok: false, error: errMsg(e) };
    }
  }

  async nomachine(on: boolean): Promise<Result> {
    try {
      const r = await this.ssh.exec(nomachineCommand(on), 30000);
      this.schedule(500);
      if (r.code === 0) return { ok: true };
      if (/password|sudo/i.test(r.stderr)) return { ok: false, error: SUDOERS_HINT(this.profile?.user ?? "<user>") };
      return { ok: false, error: r.stderr.trim() || `실패 (code ${r.code})` };
    } catch (e) {
      return { ok: false, error: errMsg(e) };
    }
  }

  async openTerm(opts: { attach?: string; cols: number; rows: number }): Promise<Result<number>> {
    try {
      const ch = await this.ssh.openPty(opts.cols, opts.rows, opts.attach ? attachCommand(opts.attach) : undefined);
      const id = this.nextTerm++;
      this.terms.set(id, ch);
      ch.on("data", (d: Buffer) => this.ev.termData(id, d.toString("utf8")));
      ch.stderr.on("data", (d: Buffer) => this.ev.termData(id, d.toString("utf8")));
      ch.on("close", () => {
        this.terms.delete(id);
        this.ev.termExit(id);
      });
      if (!opts.attach && this.profile) {
        // 새 셸은 작업 폴더로 이동하고 ROS 환경을 불러온 상태로 시작
        ch.write(`cd ${remotePath(this.profile.workdir)} && source /opt/ros/humble/setup.bash 2>/dev/null; [ -f install/setup.bash ] && source install/setup.bash; clear\n`);
      }
      return { ok: true, value: id };
    } catch (e) {
      return { ok: false, error: errMsg(e) };
    }
  }

  termWrite(id: number, data: string) {
    this.terms.get(id)?.write(data);
  }

  termResize(id: number, cols: number, rows: number) {
    this.terms.get(id)?.setWindow(rows, cols, 0, 0);
  }

  termClose(id: number) {
    this.terms.get(id)?.close();
  }
}

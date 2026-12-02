import { EventEmitter } from "node:events";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { homedir } from "node:os";
import net from "node:net";
import { Client, utils, type ClientChannel, type ConnectConfig } from "ssh2";
import type { SshState } from "../core/types";

export interface SshConnectOptions {
  host: string;
  port: number;
  user: string;
  keyPath: string;
  passphrase?: string;
  /** 처음 보는/바뀐 호스트 키 확인. true면 접속 진행 */
  verifyHost(fingerprint: string): Promise<boolean>;
}

export interface ExecResult { code: number; stdout: string; stderr: string }

export const DISCONNECTED = "연결이 끊겼습니다";
export const NEED_PASSPHRASE = "NEED_PASSPHRASE";

export function expandHome(p: string): string {
  return p === "~" ? homedir() : p.startsWith("~/") || p.startsWith("~\\") ? homedir() + p.slice(1) : p;
}

function agentPath(): string | undefined {
  if (process.platform === "win32") return "\\\\.\\pipe\\openssh-ssh-agent";
  return process.env.SSH_AUTH_SOCK || undefined;
}

export function fingerprint(key: Buffer): string {
  return "SHA256:" + createHash("sha256").update(key).digest("base64").replace(/=+$/, "");
}

/**
 * ssh2 연결 하나를 유지한다. 끊기면 지수 백오프(최대 10초)로 다시 붙는다.
 * events: "state"(SshState), "rtt"(ms)
 */
export class SshManager extends EventEmitter {
  private client: Client | null = null;
  private opts: SshConnectOptions | null = null;
  private closing = false;
  private retry = 0;
  private retryTimer: NodeJS.Timeout | null = null;
  private servers = new Set<net.Server>();
  state: SshState = "disconnected";

  private setState(s: SshState) {
    if (this.state !== s) {
      this.state = s;
      this.emit("state", s);
    }
  }

  private buildConfig(o: SshConnectOptions): ConnectConfig {
    const cfg: ConnectConfig = {
      host: o.host, port: o.port, username: o.user,
      readyTimeout: 8000, keepaliveInterval: 5000, keepaliveCountMax: 2,
      hostVerifier: ((key: Buffer, verify: (ok: boolean) => void) => {
        o.verifyHost(fingerprint(key)).then(verify, () => verify(false));
      }) as unknown as ConnectConfig["hostVerifier"],
    };
    let keyData: Buffer | undefined;
    try {
      keyData = readFileSync(expandHome(o.keyPath));
    } catch {
      keyData = undefined;
    }
    const agent = agentPath();
    if (keyData) {
      const parsed = utils.parseKey(keyData, o.passphrase);
      if (parsed instanceof Error) {
        const encrypted = /passphrase|encrypted/i.test(parsed.message);
        if (!encrypted) throw new Error(`SSH 키를 읽을 수 없습니다: ${parsed.message}`);
        if (!agent) throw new Error(NEED_PASSPHRASE);
      } else {
        cfg.privateKey = keyData;
        if (o.passphrase) cfg.passphrase = o.passphrase;
      }
    } else if (!agent) {
      throw new Error(`SSH 키 파일이 없습니다: ${o.keyPath}`);
    }
    if (agent) cfg.agent = agent;
    return cfg;
  }

  async connect(o: SshConnectOptions): Promise<void> {
    this.closing = false;
    this.opts = o;
    this.retry = 0;
    if (this.retryTimer) clearTimeout(this.retryTimer);
    this.setState("connecting");
    try {
      await this.open();
    } catch (e) {
      this.setState("disconnected");
      this.opts = null;
      throw e;
    }
  }

  private open(): Promise<void> {
    const o = this.opts!;
    const cfg = this.buildConfig(o);
    return new Promise((resolve, reject) => {
      const c = new Client();
      let ready = false;
      c.on("ready", () => {
        ready = true;
        this.client?.end();
        this.client = c;
        this.retry = 0;
        this.setState("connected");
        resolve();
      });
      c.on("error", (err) => {
        if (!ready) reject(err);
      });
      c.on("close", () => {
        if (this.client === c) {
          this.client = null;
          this.scheduleReconnect();
        }
      });
      c.connect(cfg);
    });
  }

  private scheduleReconnect() {
    if (this.closing || !this.opts) {
      this.setState("disconnected");
      return;
    }
    this.setState("reconnecting");
    const delay = Math.min(10000, 1000 * 2 ** this.retry++);
    this.retryTimer = setTimeout(() => {
      this.open().catch(() => this.scheduleReconnect());
    }, delay);
  }

  private need(): Client {
    if (!this.client || this.state !== "connected") throw new Error(DISCONNECTED);
    return this.client;
  }

  exec(cmd: string, timeoutMs = 8000): Promise<ExecResult> {
    let c: Client;
    try {
      c = this.need();
    } catch (e) {
      return Promise.reject(e);
    }
    const t0 = Date.now();
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error("명령 시간 초과")), timeoutMs);
      c.exec(cmd, (err, ch) => {
        if (err) {
          clearTimeout(timer);
          reject(new Error(DISCONNECTED));
          return;
        }
        let stdout = "";
        let stderr = "";
        ch.on("data", (d: Buffer) => (stdout += d.toString("utf8")));
        ch.stderr.on("data", (d: Buffer) => (stderr += d.toString("utf8")));
        ch.on("close", (code: number | null) => {
          clearTimeout(timer);
          this.emit("rtt", Date.now() - t0);
          resolve({ code: code ?? 0, stdout, stderr });
        });
      });
    });
  }

  /** PTY 채널. command가 있으면 그 명령을 PTY로 실행, 없으면 로그인 셸 */
  openPty(cols: number, rows: number, command?: string): Promise<ClientChannel> {
    let c: Client;
    try {
      c = this.need();
    } catch (e) {
      return Promise.reject(e);
    }
    const pty = { term: "xterm-256color", cols, rows };
    return new Promise((resolve, reject) => {
      const cb = (err: Error | undefined, ch: ClientChannel) => (err ? reject(new Error(DISCONNECTED)) : resolve(ch));
      if (command) c.exec(command, { pty }, cb);
      else c.shell(pty, cb);
    });
  }

  /** 로컬 127.0.0.1 임의 포트 → 원격 127.0.0.1:remotePort. 재연결돼도 같은 로컬 포트를 유지한다. */
  forward(remotePort: number): Promise<number> {
    const server = net.createServer((sock) => {
      const c = this.client;
      if (!c || this.state !== "connected") {
        sock.destroy();
        return;
      }
      c.forwardOut("127.0.0.1", 0, "127.0.0.1", remotePort, (err, stream) => {
        if (err) {
          sock.destroy();
          return;
        }
        sock.pipe(stream).pipe(sock);
        sock.on("error", () => stream.destroy());
        stream.on("error", () => sock.destroy());
        sock.on("close", () => stream.destroy());
        stream.on("close", () => sock.destroy());
      });
    });
    this.servers.add(server);
    return new Promise((resolve, reject) => {
      server.once("error", reject);
      server.listen(0, "127.0.0.1", () => resolve((server.address() as net.AddressInfo).port));
    });
  }

  close() {
    this.closing = true;
    this.opts = null;
    if (this.retryTimer) clearTimeout(this.retryTimer);
    for (const s of this.servers) s.close();
    this.servers.clear();
    this.client?.end();
    this.client = null;
    this.setState("disconnected");
  }
}

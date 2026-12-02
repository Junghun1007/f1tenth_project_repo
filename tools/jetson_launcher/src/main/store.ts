import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { dirname } from "node:path";
import { defaultPresets, PRESETS_VERSION } from "../core/presets";
import type { Profile } from "../core/types";

function readJson<T>(file: string, fallback: T): T {
  try {
    return JSON.parse(readFileSync(file, "utf8")) as T;
  } catch {
    return fallback;
  }
}

function writeJson(file: string, data: unknown) {
  mkdirSync(dirname(file), { recursive: true });
  writeFileSync(file, JSON.stringify(data, null, 2), { mode: 0o600 });
}

export function defaultProfile(): Profile {
  return {
    id: "autopilot03", name: "autopilot03 (Tailscale)", host: "100.82.192.11", lanHost: "autopilot03-desktop.local", route: "auto", port: 22, user: "autopilot03", keyPath: "~/.ssh/id_ed25519",
    workdir: "/home/autopilot03/Desktop/1113ML/f1tenth_project_repo", webPort: 8765, extraEnv: "", presets: defaultPresets(), presetsVersion: PRESETS_VERSION,
  };
}

/** 기본 프리셋 버전이 올라가면 저장된 프리셋을 새 기본값으로 바꾼다 */
export function migrate(p: Profile): Profile {
  // 연결 방식이 생기기 전 프로필: 기본 젯슨이면 와이파이 주소를 채워 준다
  if (p.route === undefined) p = { ...p, route: "auto", lanHost: p.lanHost ?? (p.id === "autopilot03" ? "autopilot03-desktop.local" : "") };
  if ((p.presetsVersion ?? 1) >= PRESETS_VERSION) return p;
  return { ...p, presets: defaultPresets(), presetsVersion: PRESETS_VERSION };
}

/** 프로필은 키 경로만 저장한다 (키 내용·passphrase 없음). */
export class ProfileStore {
  constructor(private file: string) {}

  list(): Profile[] {
    if (!existsSync(this.file)) return [defaultProfile()];
    const ps = readJson<Profile[]>(this.file, []).map(migrate);
    return ps.length ? ps : [defaultProfile()];
  }

  save(p: Profile): Profile[] {
    const ps = this.list().filter((x) => x.id !== p.id);
    ps.push(p);
    writeJson(this.file, ps);
    return ps;
  }

  remove(id: string): Profile[] {
    const ps = this.list().filter((x) => x.id !== id);
    writeJson(this.file, ps);
    return this.list();
  }

  get(id: string): Profile | undefined {
    return this.list().find((p) => p.id === id);
  }
}

/** host:port → SHA256 지문 */
export class KnownHosts {
  constructor(private file: string) {}

  get(key: string): string | undefined {
    return readJson<Record<string, string>>(this.file, {})[key];
  }

  set(key: string, fp: string) {
    const all = readJson<Record<string, string>>(this.file, {});
    all[key] = fp;
    writeJson(this.file, all);
  }
}

import { execFile } from "node:child_process";
import { existsSync } from "node:fs";

/** Finder/탐색기에서 켠 앱은 PATH가 짧으므로 OS별 기본 설치 경로도 찾는다. */
const CANDIDATES: Record<string, string[]> = {
  darwin: ["/usr/local/bin/tailscale", "/opt/homebrew/bin/tailscale", "/Applications/Tailscale.app/Contents/MacOS/Tailscale"],
  win32: ["C:\\Program Files\\Tailscale\\tailscale.exe"],
  linux: ["/usr/bin/tailscale", "/usr/local/bin/tailscale"],
};

let cached: string | null | undefined;

function findCli(): string | null {
  if (cached !== undefined) return cached;
  cached = (CANDIDATES[process.platform] ?? []).find((p) => existsSync(p)) ?? "tailscale";
  return cached;
}

/** `tailscale status --json` 출력. CLI가 없으면 null */
export function tailscaleStatusJson(): Promise<string | null> {
  const cli = findCli();
  if (!cli) return Promise.resolve(null);
  return new Promise((resolve) => {
    execFile(cli, ["status", "--json"], { timeout: 3000, windowsHide: true }, (err, stdout) => {
      if (err && (err as NodeJS.ErrnoException).code === "ENOENT") resolve(null);
      else resolve(stdout || (err ? "{}" : null));
    });
  });
}

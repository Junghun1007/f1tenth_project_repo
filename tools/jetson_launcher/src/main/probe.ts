import net from "node:net";
import type { Reach } from "../core/types";

/** 젯슨에 직접 TCP 연결을 시도한다 (기본 SSH 포트). Tailscale 중앙 서버의 Online 표시보다 빠르게 바뀐다. */
export function probe(host: string, port: number, timeoutMs = 1500): Promise<Reach> {
  if (!host) return Promise.resolve({ ok: false });
  const t0 = Date.now();
  return new Promise((resolve) => {
    const sock = net.connect({ host, port });
    const done = (ok: boolean) => {
      sock.destroy();
      resolve(ok ? { ok, ms: Date.now() - t0 } : { ok });
    };
    sock.setTimeout(timeoutMs, () => done(false));
    sock.once("connect", () => done(true));
    sock.once("error", () => done(false));
  });
}

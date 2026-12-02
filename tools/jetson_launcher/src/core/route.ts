import type { Profile, Route, Via } from "./types";

export interface Target { via: Via; host: string }

/** 연결 방식에 따라 시도할 주소 순서. auto = 같은 와이파이 먼저, 안 되면 Tailscale */
export function targets(p: Pick<Profile, "host" | "lanHost" | "route">): Target[] {
  const ts: Target = { via: "tailscale", host: p.host.trim() };
  const lan: Target = { via: "lan", host: (p.lanHost ?? "").trim() };
  const route: Route = p.route ?? "auto";
  const list = route === "tailscale" ? [ts] : route === "lan" ? [lan] : [lan, ts];
  return list.filter((t) => t.host);
}

export const VIA_LABEL: Record<Via, string> = { tailscale: "Tailscale", lan: "와이파이" };

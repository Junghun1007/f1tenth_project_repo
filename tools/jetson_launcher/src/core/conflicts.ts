import { sessionName } from "./commands";
import type { Preset, SessionInfo } from "./types";

export function canStart(p: Preset, sessions: SessionInfo[]): { ok: boolean; reason?: string } {
  const name = sessionName(p);
  if (sessions.some((s) => s.name === name)) return { ok: false, reason: `이미 실행 중: ${name} (다른 사람일 수 있음)` };
  for (const hw of p.hardware) {
    const holder = sessions.find((s) => s.hardware.includes(hw));
    if (holder) return { ok: false, reason: `${hw}를 쓰는 ${holder.name} 실행 중` };
  }
  return { ok: true };
}

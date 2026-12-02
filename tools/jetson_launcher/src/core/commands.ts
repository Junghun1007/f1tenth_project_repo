import { autoDriveArgs } from "./autoDriveForm";
import { remotePath, shQuote } from "./shell";
import type { Preset, Profile } from "./types";

export const LOG_DIR = "~/.jetson_launcher/logs";

export function sessionName(p: Preset): string {
  if (p.session && p.session.trim()) return p.session.trim();
  const slug = p.id.toLowerCase().replace(/[^a-z0-9]+/g, "_").replace(/^_+|_+$/g, "");
  return `jl_${slug || "run"}`;
}

/**
 * 실행 인자 (셸에 그대로 붙일 수 있는 형태).
 * auto_drive 폼 값은 하나씩 인용하고, 사용자가 직접 쓴 인자(generic args, extra)는 터미널에 친 것처럼 그대로 붙인다.
 */
export function presetArgs(p: Preset): string[] {
  if (p.useDefaults) return [];
  if (p.form === "auto_drive") {
    const v = p.formValues ?? {};
    const args = autoDriveArgs(v).map(shQuote);
    const extra = typeof v.extra === "string" ? v.extra.trim() : "";
    if (extra) args.push(extra);
    return args;
  }
  return p.args.trim() ? [p.args.trim()] : [];
}

export function rosCommand(p: Preset): string {
  const verb = p.kind === "launch" ? "launch" : "run";
  return [`ros2 ${verb}`, shQuote(p.pkg), shQuote(p.target), ...presetArgs(p)].join(" ");
}

/** 젯슨에서 실행할 시작 명령 (ssh exec 한 번). stamp: YYYYmmdd-HHMMSS */
export function startCommand(profile: Profile, p: Preset, stamp: string): string {
  const name = sessionName(p);
  const log = `${LOG_DIR}/${name}-${stamp}.log`;
  const steps = ["source /opt/ros/humble/setup.bash", "source install/setup.bash"];
  if (profile.extraEnv.trim()) steps.push(profile.extraEnv.trim());
  const inner = `${steps.join(" && ")} && ${rosCommand(p)} 2>&1 | tee -i ${log}`;
  const tmuxCmd = `bash -ic ${shQuote(inner)}`;
  return [
    `mkdir -p ${LOG_DIR}`,
    `tmux new-session -d -s ${shQuote(name)} -c ${remotePath(profile.workdir)} ${shQuote(tmuxCmd)}`,
    `tmux set-environment -t ${shQuote(name)} JL_HW ${p.hardware.join(",") || "-"}`,
  ].join(" && ");
}

export function stopCommand(session: string): string {
  return `tmux send-keys -t ${shQuote(session)} C-c`;
}

export function killCommand(session: string): string {
  return `tmux kill-session -t ${shQuote(session)}`;
}

export function attachCommand(session: string): string {
  return `tmux attach -t ${shQuote(session)}`;
}

/** 가장 최근 로그 마지막 n줄 */
export function lastLogCommand(session: string, n = 50): string {
  return `f=$(ls -t ${LOG_DIR}/${shQuote(session)}-*.log 2>/dev/null | head -1); [ -n "$f" ] && tail -n ${n} "$f"`;
}

export function nomachineCommand(on: boolean): string {
  return `sudo -n /usr/NX/bin/nxserver ${on ? "--startup" : "--shutdown"}`;
}

export function timestamp(d = new Date()): string {
  const z = (n: number) => String(n).padStart(2, "0");
  return `${d.getFullYear()}${z(d.getMonth() + 1)}${z(d.getDate())}-${z(d.getHours())}${z(d.getMinutes())}${z(d.getSeconds())}`;
}

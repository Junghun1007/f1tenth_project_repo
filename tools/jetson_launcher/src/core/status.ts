import type { Hardware, RemoteStatus, SessionInfo, TailscaleState } from "./types";

/**
 * 젯슨에서 한 번에 실행하는 상태 스크립트. 출력은 KEY=value 줄들.
 * ros2 패턴의 [h]/[n]은 이 스크립트 자신의 명령줄이 pgrep에 걸리지 않게 하는 장치.
 */
export const REMOTE_STATUS_SCRIPT = String.raw`
if [ -x /usr/NX/bin/nxserver ]; then echo "NX=$(systemctl is-active nxserver 2>/dev/null)"; else echo "NX=missing"; fi
echo "VIEWERS=$(ss -Htn state established '( sport = :4000 )' 2>/dev/null | wc -l)"
if command -v tmux >/dev/null 2>&1; then
  echo "TMUX=1"
  tmux ls -F '#{session_name}|#{session_created}' 2>/dev/null | while IFS='|' read -r n c; do
    case "$n" in jl_*) hw=$(tmux show-environment -t "$n" JL_HW 2>/dev/null | sed -n 's/^JL_HW=//p'); echo "S=$n|$c|$hw";; esac
  done
  jp=" $(tmux list-panes -a -F '#{session_name} #{pane_pid}' 2>/dev/null | awk '$1 ~ /^jl_/ {print $2}' | tr '\n' ' ') "
else
  echo "TMUX=0"; jp=" "
fi
pgrep -af 'ros2 (launc[h]|ru[n]) ' 2>/dev/null | while read -r pid rest; do
  case "$rest" in tmux*) continue;; esac
  p=$pid; own=0
  while [ -n "$p" ] && [ "$p" -gt 1 ] 2>/dev/null; do
    case "$jp" in *" $p "*) own=1; break;; esac
    p=$(ps -o ppid= -p "$p" 2>/dev/null | tr -d ' ')
  done
  [ "$own" = 0 ] && echo "P=$pid $rest"
done
true
`;

const HW: Hardware[] = ["OAK", "VESC"];

export function parseRemoteStatus(stdout: string): RemoteStatus {
  const st: RemoteStatus = { nxActive: "missing", nxViewers: 0, tmux: false, sessions: [], foreign: [] };
  for (const raw of stdout.split("\n")) {
    const line = raw.trim();
    const eq = line.indexOf("=");
    if (eq < 1) continue;
    const key = line.slice(0, eq);
    const val = line.slice(eq + 1);
    if (key === "NX") st.nxActive = val === "active" ? "active" : val === "missing" ? "missing" : "inactive";
    else if (key === "VIEWERS") st.nxViewers = Number.parseInt(val, 10) || 0;
    else if (key === "TMUX") st.tmux = val === "1";
    else if (key === "S") {
      const [name, created, hw = ""] = val.split("|");
      if (!name?.startsWith("jl_")) continue;
      const hardware = hw.split(",").map((h) => h.trim()).filter((h): h is Hardware => (HW as string[]).includes(h));
      st.sessions.push({ name, created: Number.parseInt(created ?? "", 10) || 0, hardware } satisfies SessionInfo);
    } else if (key === "P" && val) st.foreign.push(val);
  }
  return st;
}

interface TsPeer { HostName?: string; DNSName?: string; TailscaleIPs?: string[]; Online?: boolean }

/** `tailscale status --json` 결과에서 프로필 호스트에 해당하는 젯슨을 찾는다. json=null이면 CLI 없음. */
export function parseTailscale(json: string | null, host: string): TailscaleState {
  if (json === null) return { state: "missing" };
  let data: { BackendState?: string; Peer?: Record<string, TsPeer> };
  try {
    data = JSON.parse(json);
  } catch {
    return { state: "unknown" };
  }
  if (data.BackendState !== "Running") return { state: "local-down" };
  const h = host.trim().toLowerCase().replace(/\.$/, "");
  for (const peer of Object.values(data.Peer ?? {})) {
    const dns = (peer.DNSName ?? "").toLowerCase().replace(/\.$/, "");
    const names = [dns, dns.split(".")[0], (peer.HostName ?? "").toLowerCase()].filter(Boolean);
    const ips = peer.TailscaleIPs ?? [];
    if (ips.includes(h) || names.includes(h)) {
      const peerIp = ips.find((ip) => ip.includes(".")) ?? ips[0];
      return { state: peer.Online ? "connected" : "peer-offline", peerIp };
    }
  }
  return { state: "unknown" };
}

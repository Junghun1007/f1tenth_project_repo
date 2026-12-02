export type Hardware = "OAK" | "VESC";

export type FormValues = Record<string, string | boolean>;

export interface Preset {
  id: string;
  name: string;
  kind: "launch" | "run";
  pkg: string;
  target: string;
  /** generic 폼의 인자 문자열 (launch: key:=value ..., run: --ros-args ...) */
  args: string;
  /** tmux 세션 이름. 비우면 이름에서 자동 생성 */
  session?: string;
  hardware: Hardware[];
  form: "auto_drive" | "generic";
  formValues?: FormValues;
  /** 켜면 인자 없이 실행 (launch 파일 기본값) */
  useDefaults?: boolean;
}

/** 연결 방식: auto = 같은 와이파이 주소가 응답하면 그쪽, 아니면 Tailscale */
export type Route = "auto" | "tailscale" | "lan";
export type Via = "tailscale" | "lan";

export interface Profile {
  id: string;
  name: string;
  /** Tailscale 주소 */
  host: string;
  /** 같은 와이파이에서 쓸 주소 (예: autopilot03-desktop.local 또는 192.168.x.x) */
  lanHost?: string;
  route?: Route;
  port: number;
  user: string;
  keyPath: string;
  workdir: string;
  webPort: number;
  /** source 뒤에 붙는 추가 환경 명령 (선택) */
  extraEnv: string;
  presets: Preset[];
  /** 저장 당시 기본 프리셋 버전 (PRESETS_VERSION) */
  presetsVersion?: number;
}

export interface SessionInfo {
  name: string;
  hardware: Hardware[];
  created: number;
}

export interface RemoteStatus {
  nxActive: "active" | "inactive" | "missing";
  nxViewers: number;
  tmux: boolean;
  sessions: SessionInfo[];
  /** jl_ 세션 밖에서 도는 ROS 프로세스 (명령줄) */
  foreign: string[];
}

export interface TailscaleState {
  state: "connected" | "peer-offline" | "local-down" | "missing" | "unknown";
  peerIp?: string;
}

/** 젯슨 SSH 포트에 직접 연결 시도한 결과 */
export interface Reach {
  ok: boolean;
  ms?: number;
}

export type SshState = "disconnected" | "connecting" | "connected" | "reconnecting";

export interface StatusSnapshot {
  ssh: SshState;
  rttMs?: number;
  /** 지금 연결에 쓴 경로와 주소 */
  via?: Via;
  activeHost?: string;
  tailscale: TailscaleState;
  reach?: Reach;
  remote?: RemoteStatus;
  /** 자동 주행 웹 GUI가 응답하는지 */
  webReady: boolean;
  webUrl?: string;
  error?: string;
}

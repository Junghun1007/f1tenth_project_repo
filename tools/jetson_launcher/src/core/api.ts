import type { Profile, Reach, StatusSnapshot, TailscaleState } from "./types";

export interface Result<T = void> { ok: boolean; value?: T; error?: string }

export interface SessionEnded { name: string; log: string }

export interface Bounds { x: number; y: number; width: number; height: number }

/** preload가 window.jl 로 노출하는 API */
export interface JlApi {
  platform: string;
  profiles: {
    list(): Promise<Profile[]>;
    save(p: Profile): Promise<Profile[]>;
    remove(id: string): Promise<Profile[]>;
    pickKey(): Promise<string | null>;
  };
  connect(profileId: string, passphrase?: string): Promise<Result & { needPassphrase?: boolean }>;
  disconnect(): Promise<void>;
  /** 앱 종료 */
  quit(): void;
  /** 로그인 화면용: 로컬 Tailscale 상태 + 젯슨 SSH 포트 직접 확인 */
  check(host: string, port: number, lanHost?: string): Promise<{ tailscale: TailscaleState; reach?: Reach; lanReach?: Reach }>;
  onWebUrl(cb: (url: string | null) => void): void;
  onStatus(cb: (s: StatusSnapshot) => void): void;
  onSessionEnded(cb: (e: SessionEnded) => void): void;
  onHostKey(cb: (q: { id: number; host: string; fingerprint: string; changed: boolean }) => void): void;
  answerHostKey(id: number, ok: boolean): void;
  session: {
    start(profileId: string, presetId: string, opts?: { useDefaults?: boolean }): Promise<Result>;
    stop(name: string): Promise<Result<{ stopped: boolean }>>;
    kill(name: string): Promise<Result>;
  };
  nomachine(on: boolean): Promise<Result>;
  term: {
    open(opts: { attach?: string; cols: number; rows: number }): Promise<Result<number>>;
    write(id: number, data: string): void;
    resize(id: number, cols: number, rows: number): void;
    close(id: number): void;
    onData(cb: (id: number, data: string) => void): void;
    onExit(cb: (id: number) => void): void;
  };
  web: {
    show(b: Bounds): void;
    hide(): void;
    reload(): void;
    /** 웹 서버 루트 기준으로 열 경로 ("" 기존 웹 GUI, "tesla/" 테슬라 프리뷰) */
    setPath(path: string): void;
  };
}

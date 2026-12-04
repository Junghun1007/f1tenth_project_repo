import type { FormValues } from "./types";

export interface FormField {
  key: string;
  label: string;
  type: "select" | "bool" | "number" | "text";
  options?: string[];
  placeholder?: string;
  /** launch 인자가 아니라 런처가 쓰는 옵션 (명령에 넣지 않는다) */
  launcherOnly?: boolean;
}

/** auto_drive.launch.py 전용 폼. 빈 값은 인자를 넘기지 않아 launch 파일 기본값을 쓴다. */
export const AUTO_DRIVE_FIELDS: FormField[] = [
  { key: "mode", label: "mode", type: "select", options: ["", "drive", "detect"] },
  { key: "tunnel_enabled", label: "tunnel_enabled", type: "bool" },
  { key: "tunnel_valid_handover", label: "tunnel_valid_handover", type: "bool" },
  { key: "tunnel_inside_rgb_fps", label: "tunnel_inside_rgb_fps", type: "number", placeholder: "15" },
  { key: "boundary_return", label: "boundary_return", type: "bool" },
  { key: "traffic_light_enabled", label: "traffic_light_enabled", type: "bool" },
  { key: "speed_mps", label: "speed_mps", type: "number", placeholder: "inherit" },
  { key: "min_speed_mps", label: "min_speed_mps", type: "number", placeholder: "inherit" },
  { key: "erpm_source", label: "erpm_source", type: "select", options: ["", "uart", "can"] },
  // 웹 GUI 탭에 열 화면: 비우면 기존 웹 GUI, tesla면 테슬라 프리뷰 (3D 주행 화면, 필요한 정보만 받음)
  { key: "web_view", label: "web_view (웹 화면)", type: "select", options: ["", "tesla"], launcherOnly: true },
];

/** 웹 GUI 탭에서 열 경로 (웹 서버 루트 기준). */
export function webViewPath(values: FormValues): string {
  return values.web_view === "tesla" ? "tesla/" : "";
}

/** 폼 값 → `key:=value` 목록 (인용 전). extra는 포함하지 않는다. */
export function autoDriveArgs(values: FormValues): string[] {
  const out: string[] = [];
  for (const f of AUTO_DRIVE_FIELDS) {
    const v = values[f.key];
    if (f.launcherOnly) continue;
    if (v === undefined || v === "") continue;
    out.push(`${f.key}:=${typeof v === "boolean" ? String(v) : v.trim()}`);
  }
  return out;
}

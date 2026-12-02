import type { FormValues } from "./types";

export interface FormField {
  key: string;
  label: string;
  type: "select" | "bool" | "number" | "text";
  options?: string[];
  placeholder?: string;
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
  { key: "adaptive_avoidance", label: "adaptive_avoidance", type: "bool" },
  { key: "erpm_source", label: "erpm_source", type: "select", options: ["", "uart", "can"] },
];

/** 폼 값 → `key:=value` 목록 (인용 전). extra는 포함하지 않는다. */
export function autoDriveArgs(values: FormValues): string[] {
  const out: string[] = [];
  for (const f of AUTO_DRIVE_FIELDS) {
    const v = values[f.key];
    if (v === undefined || v === "") continue;
    out.push(`${f.key}:=${typeof v === "boolean" ? String(v) : v.trim()}`);
  }
  return out;
}

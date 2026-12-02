import type { Preset } from "./types";

/** 기본 프리셋이 바뀌면 올린다. 저장된 프로필의 프리셋을 새 기본값으로 바꾼다. */
export const PRESETS_VERSION = 3;

/** 기본 프리셋: 자율 주행, 수동 주행 */
export function defaultPresets(): Preset[] {
  return [
    { id: "auto_drive", name: "자율 주행", kind: "launch", pkg: "vehicle_bringup", target: "auto_drive.launch.py", args: "",
      session: "jl_auto_drive", hardware: ["OAK", "VESC"], form: "auto_drive",
      formValues: { mode: "drive", tunnel_enabled: true, tunnel_valid_handover: true, tunnel_inside_rgb_fps: "15", boundary_return: true, traffic_light_enabled: true,
        speed_mps: "", min_speed_mps: "", adaptive_avoidance: false, erpm_source: "", extra: "" } },
    { id: "manual_drive", name: "수동 주행", kind: "launch", pkg: "vehicle_bringup", target: "manual_drive_with_dynamics.launch.py",
      args: "vesc_port:=/dev/ttyTHS1 controller_name_contains:=8BitDo input_mode:=slcan slcan_channel:=/dev/ttyACM0 slcan_bitrate:=500000 can_controller_id:=112",
      session: "jl_manual_drive", hardware: ["VESC"], form: "generic" },
  ];
}

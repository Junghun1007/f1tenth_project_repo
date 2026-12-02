import { describe, expect, it } from "vitest";
import { parseRemoteStatus, parseTailscale, REMOTE_STATUS_SCRIPT } from "../src/core/status";
import { canStart } from "../src/core/conflicts";
import { defaultPresets } from "../src/core/presets";
import { rosCommand } from "../src/core/commands";
import type { Preset } from "../src/core/types";

describe("parseRemoteStatus", () => {
  it("parses the script's output", () => {
    const out = [
      "NX=active",
      "VIEWERS=2",
      "TMUX=1",
      "S=jl_auto_drive|1764640000|OAK,VESC",
      "S=jl_joy_echo|1764640100|",
      "P=12345 ros2 launch camera_driver camera_driver.launch.py",
    ].join("\n");
    expect(parseRemoteStatus(out)).toEqual({
      nxActive: "active", nxViewers: 2, tmux: true,
      sessions: [
        { name: "jl_auto_drive", created: 1764640000, hardware: ["OAK", "VESC"] },
        { name: "jl_joy_echo", created: 1764640100, hardware: [] },
      ],
      foreign: ["12345 ros2 launch camera_driver camera_driver.launch.py"],
    });
  });
  it("treats no tmux and no sessions as empty, not an error", () => {
    expect(parseRemoteStatus("NX=missing\nVIEWERS=0\nTMUX=0\n")).toEqual({ nxActive: "missing", nxViewers: 0, tmux: false, sessions: [], foreign: [] });
  });
  it("survives garbage", () => {
    const s = parseRemoteStatus("bash: something\n\x00");
    expect(s.sessions).toEqual([]);
    expect(s.nxViewers).toBe(0);
    expect(s.nxActive).toBe("missing");
  });
  it("ignores unknown hardware tokens and non-jl sessions", () => {
    const s = parseRemoteStatus("S=jl_x|1|OAK,LIDAR\nS=other|1|OAK");
    expect(s.sessions).toEqual([{ name: "jl_x", created: 1, hardware: ["OAK"] }]);
  });
});

describe("REMOTE_STATUS_SCRIPT", () => {
  it("checks nxserver, port 4000 viewers, jl_ sessions and stray ROS processes", () => {
    expect(REMOTE_STATUS_SCRIPT).toContain("systemctl is-active nxserver");
    expect(REMOTE_STATUS_SCRIPT).toContain("sport = :4000");
    expect(REMOTE_STATUS_SCRIPT).toContain("JL_HW");
    expect(REMOTE_STATUS_SCRIPT).toContain("pgrep");
  });
});

const ts = (peerOnline: boolean, backend = "Running") => JSON.stringify({
  BackendState: backend,
  Self: { HostName: "mac", TailscaleIPs: ["100.64.0.1"], Online: true },
  Peer: { k1: { HostName: "autopilot03", DNSName: "autopilot03.tail1234.ts.net.", TailscaleIPs: ["100.64.1.7", "fd7a::1"], Online: peerOnline } },
});

describe("parseTailscale", () => {
  it("matches the profile host by IP", () => {
    expect(parseTailscale(ts(true), "100.64.1.7")).toEqual({ state: "connected", peerIp: "100.64.1.7" });
  });
  it("matches by MagicDNS name or host name", () => {
    expect(parseTailscale(ts(true), "autopilot03.tail1234.ts.net").state).toBe("connected");
    expect(parseTailscale(ts(true), "autopilot03").state).toBe("connected");
  });
  it("reports an offline peer", () => {
    expect(parseTailscale(ts(false), "autopilot03").state).toBe("peer-offline");
  });
  it("reports local tailscale not running", () => {
    expect(parseTailscale(ts(true, "Stopped"), "autopilot03").state).toBe("local-down");
  });
  it("reports missing when the CLI is not available", () => {
    expect(parseTailscale(null, "x").state).toBe("missing");
  });
  it("reports unknown for a host not in the tailnet or broken JSON", () => {
    expect(parseTailscale(ts(true), "192.168.0.5").state).toBe("unknown");
    expect(parseTailscale("{oops", "x").state).toBe("unknown");
  });
});

describe("canStart", () => {
  const auto = defaultPresets().find((p) => p.id === "auto_drive")!;
  const echo: Preset = { id: "joy_echo", name: "/joy", kind: "run", pkg: "x", target: "y", args: "", hardware: [], form: "generic" };
  it("allows when nothing runs", () => expect(canStart(auto, [])).toEqual({ ok: true }));
  it("blocks the same session name", () => {
    const r = canStart(auto, [{ name: "jl_auto_drive", hardware: [], created: 0 }]);
    expect(r.ok).toBe(false);
    expect(r.reason).toContain("jl_auto_drive");
  });
  it("blocks shared hardware and names the holder", () => {
    const r = canStart(auto, [{ name: "jl_camera_driver", hardware: ["OAK"], created: 0 }]);
    expect(r).toEqual({ ok: false, reason: "OAK를 쓰는 jl_camera_driver 실행 중" });
  });
  it("allows hardware-free presets alongside", () => {
    expect(canStart(echo, [{ name: "jl_auto_drive", hardware: ["OAK", "VESC"], created: 0 }])).toEqual({ ok: true });
  });
});

describe("defaultPresets", () => {
  const ps = defaultPresets();
  it("includes auto drive with the dedicated form on OAK+VESC", () => {
    const a = ps.find((p) => p.id === "auto_drive")!;
    expect(a.form).toBe("auto_drive");
    expect(a.hardware).toEqual(["OAK", "VESC"]);
    expect(a.target).toBe("auto_drive.launch.py");
  });
  it("has unique ids", () => {
    expect(new Set(ps.map((p) => p.id)).size).toBe(ps.length);
  });
  it("has exactly 자율 주행 and 수동 주행", () => {
    expect(ps.map((p) => p.name)).toEqual(["자율 주행", "수동 주행"]);
  });
  it("runs manual drive with dynamics on VESC with the CAN odometry args", () => {
    const m = ps.find((p) => p.id === "manual_drive")!;
    expect(m.target).toBe("manual_drive_with_dynamics.launch.py");
    expect(m.hardware).toEqual(["VESC"]);
    expect(rosCommand(m)).toBe("ros2 launch vehicle_bringup manual_drive_with_dynamics.launch.py vesc_port:=/dev/ttyTHS1 controller_name_contains:=8BitDo input_mode:=slcan slcan_channel:=/dev/ttyACM0 slcan_bitrate:=500000 can_controller_id:=112");
  });
});

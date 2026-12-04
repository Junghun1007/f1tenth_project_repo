import { describe, expect, it } from "vitest";
import { shQuote, remotePath } from "../src/core/shell";
import { attachCommand, killCommand, presetArgs, rosCommand, sessionName, startCommand, stopCommand } from "../src/core/commands";
import { autoDriveArgs, webViewPath } from "../src/core/autoDriveForm";
import type { Preset, Profile } from "../src/core/types";

const auto: Preset = {
  id: "auto", name: "자동 주행", kind: "launch", pkg: "vehicle_bringup", target: "auto_drive.launch.py",
  args: "", session: "jl_auto_drive", hardware: ["OAK", "VESC"], form: "auto_drive",
  formValues: { mode: "drive", tunnel_enabled: true, speed_mps: "1.5", min_speed_mps: "", erpm_source: "", extra: "" },
};
const profile: Profile = {
  id: "p", name: "car", host: "h", port: 22, user: "jetson", keyPath: "~/.ssh/id_ed25519",
  workdir: "~/Desktop/f1tenth_test0724/f1tenth_project_repo", webPort: 8765, extraEnv: "", presets: [],
};

describe("shQuote", () => {
  it("wraps in single quotes and escapes embedded quotes", () => {
    expect(shQuote("a'b; rm")).toBe(`'a'\\''b; rm'`);
  });
  it("keeps simple words readable", () => {
    expect(shQuote("speed_mps:=1.5")).toBe("speed_mps:=1.5");
  });
  it("quotes empty string", () => {
    expect(shQuote("")).toBe("''");
  });
});

describe("remotePath", () => {
  it("expands ~ via $HOME and quotes the rest", () => {
    expect(remotePath("~/a b/c")).toBe(`"$HOME"/'a b/c'`);
  });
  it("quotes absolute paths", () => {
    expect(remotePath("/opt/x")).toBe("/opt/x");
  });
});

describe("autoDriveArgs", () => {
  it("emits filled fields in form order and drops empty ones", () => {
    expect(autoDriveArgs(auto.formValues!)).toEqual(["mode:=drive", "tunnel_enabled:=true", "speed_mps:=1.5"]);
  });
});

describe("rosCommand", () => {
  it("runs bare launch when useDefaults is on", () => {
    expect(rosCommand({ ...auto, useDefaults: true })).toBe("ros2 launch vehicle_bringup auto_drive.launch.py");
  });
  it("adds quoted form args", () => {
    expect(rosCommand(auto)).toBe("ros2 launch vehicle_bringup auto_drive.launch.py mode:=drive tunnel_enabled:=true speed_mps:=1.5");
  });
  it("keeps a value with spaces and metacharacters as one argument", () => {
    const p = { ...auto, formValues: { ...auto.formValues!, speed_mps: "1 ; reboot" } };
    expect(presetArgs(p)).toContain(`'speed_mps:=1 ; reboot'`);
  });
  it("appends the free-form extra args raw", () => {
    const p = { ...auto, formValues: { mode: "detect", extra: "corner_plan:=true" } };
    expect(rosCommand(p)).toBe("ros2 launch vehicle_bringup auto_drive.launch.py mode:=detect corner_plan:=true");
  });
  it("uses ros2 run and raw args for generic run presets", () => {
    const p: Preset = { id: "v", name: "VESC", kind: "run", pkg: "vesc_bridge", target: "vesc_bridge_node", args: "--ros-args -p port:=/dev/ttyUSB1", hardware: ["VESC"], form: "generic" };
    expect(rosCommand(p)).toBe("ros2 run vesc_bridge vesc_bridge_node --ros-args -p port:=/dev/ttyUSB1");
    expect(rosCommand({ ...p, useDefaults: true })).toBe("ros2 run vesc_bridge vesc_bridge_node");
  });
});

describe("sessionName", () => {
  it("uses the explicit session when set", () => {
    expect(sessionName(auto)).toBe("jl_auto_drive");
  });
  it("derives a jl_ slug from the id otherwise", () => {
    expect(sessionName({ ...auto, session: undefined, id: "Camera Driver!" })).toBe("jl_camera_driver");
  });
});

describe("startCommand", () => {
  const cmd = startCommand(profile, auto, "20261202-101500");
  it("creates a detached jl_ tmux session in the workdir", () => {
    expect(cmd).toContain(`tmux new-session -d -s jl_auto_drive -c "$HOME"/Desktop/f1tenth_test0724/f1tenth_project_repo `);
  });
  it("runs through an interactive bash, sources ROS and tees a log", () => {
    expect(cmd).toContain("bash -ic");
    expect(cmd).toContain("source /opt/ros/humble/setup.bash");
    expect(cmd).toContain("source install/setup.bash");
    expect(cmd).toContain("tee -i ~/.jetson_launcher/logs/jl_auto_drive-20261202-101500.log");
    expect(cmd).toContain("mkdir -p ~/.jetson_launcher/logs");
  });
  it("records hardware on the session", () => {
    expect(cmd).toContain("tmux set-environment -t jl_auto_drive JL_HW OAK,VESC");
  });
  it("adds the profile's extra env command", () => {
    expect(startCommand({ ...profile, extraEnv: "export ROS_DOMAIN_ID=3" }, auto, "x")).toContain("export ROS_DOMAIN_ID=3");
  });
});

describe("session control commands", () => {
  it("stop sends Ctrl+C", () => expect(stopCommand("jl_a")).toBe("tmux send-keys -t jl_a C-c"));
  it("kill kills the session", () => expect(killCommand("jl_a")).toBe("tmux kill-session -t jl_a"));
  it("attach attaches", () => expect(attachCommand("jl_a")).toBe("tmux attach -t jl_a"));
});

describe("auto_drive default preset", () => {
  it("passes tunnel, boundary_return and traffic light options", async () => {
    const { defaultPresets } = await import("../src/core/presets");
    const p = defaultPresets().find((x) => x.id === "auto_drive")!;
    expect(rosCommand(p)).toBe(
      "ros2 launch vehicle_bringup auto_drive.launch.py mode:=drive tunnel_enabled:=true tunnel_valid_handover:=true tunnel_inside_rgb_fps:=15 boundary_return:=true traffic_light_enabled:=true",
    );
  });
});

describe("web_view start option", () => {
  it("is not a launch argument and picks the web page", () => {
    expect(autoDriveArgs({ mode: "drive", web_view: "tesla" })).toEqual(["mode:=drive"]);
    expect(webViewPath({ web_view: "tesla" })).toBe("tesla/");
    expect(webViewPath({})).toBe("");
  });
});

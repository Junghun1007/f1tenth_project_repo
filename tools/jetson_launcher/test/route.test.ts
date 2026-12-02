import { describe, expect, it } from "vitest";
import { targets } from "../src/core/route";

const p = { host: "100.82.192.11", lanHost: "autopilot03-desktop.local" };

describe("targets", () => {
  it("auto tries same Wi-Fi first, then Tailscale", () => {
    expect(targets({ ...p, route: "auto" })).toEqual([{ via: "lan", host: "autopilot03-desktop.local" }, { via: "tailscale", host: "100.82.192.11" }]);
    expect(targets({ ...p, route: undefined }).map((t) => t.via)).toEqual(["lan", "tailscale"]);
  });
  it("single route uses only that address", () => {
    expect(targets({ ...p, route: "lan" })).toEqual([{ via: "lan", host: "autopilot03-desktop.local" }]);
    expect(targets({ ...p, route: "tailscale" })).toEqual([{ via: "tailscale", host: "100.82.192.11" }]);
  });
  it("skips empty addresses", () => {
    expect(targets({ host: "100.82.192.11", lanHost: " ", route: "auto" })).toEqual([{ via: "tailscale", host: "100.82.192.11" }]);
    expect(targets({ host: "", lanHost: "", route: "lan" })).toEqual([]);
  });
});

import { describe, expect, it } from "vitest";
import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { ProfileStore } from "../src/main/store";
import { PRESETS_VERSION } from "../src/core/presets";

describe("ProfileStore migration", () => {
  it("replaces presets saved by an older version and keeps connection fields", () => {
    const file = join(mkdtempSync(join(tmpdir(), "jl-")), "profiles.json");
    writeFileSync(file, JSON.stringify([{ id: "a", name: "car", host: "h", port: 22, user: "u", keyPath: "k", workdir: "w", webPort: 8765, extraEnv: "",
      presets: [{ id: "camera_driver", name: "카메라 드라이버" }] }]));
    const [p] = new ProfileStore(file).list();
    expect(p.host).toBe("h");
    expect(p.presets.map((x) => x.name)).toEqual(["자율 주행", "수동 주행"]);
    expect(p.presetsVersion).toBe(PRESETS_VERSION);
  });
  it("keeps presets saved by the current version", () => {
    const file = join(mkdtempSync(join(tmpdir(), "jl-")), "profiles.json");
    writeFileSync(file, JSON.stringify([{ id: "a", name: "car", host: "h", port: 22, user: "u", keyPath: "k", workdir: "w", webPort: 8765, extraEnv: "",
      presets: [{ id: "mine", name: "내 프리셋" }], presetsVersion: PRESETS_VERSION }]));
    expect(new ProfileStore(file).list()[0].presets.map((x) => x.name)).toEqual(["내 프리셋"]);
  });
});

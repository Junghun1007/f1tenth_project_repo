import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import http from "node:http";
// @ts-expect-error plain JS helper
import { makeKeys, startDevSshServer } from "../scripts/dev-ssh-server.mjs";
import { DISCONNECTED, SshManager } from "../src/main/ssh";

const keys = makeKeys();
const dir = mkdtempSync(join(tmpdir(), "jl-"));
const keyPath = join(dir, "id");
writeFileSync(keyPath, keys.clientPrivate, { mode: 0o600 });

let srv: { port: number; close: () => Promise<void> };
let web: http.Server;
let webPort: number;

beforeAll(async () => {
  srv = await startDevSshServer({ ...keys });
  web = http.createServer((_q, r) => r.end("gui")).listen(0, "127.0.0.1");
  await new Promise((r) => web.once("listening", r));
  webPort = (web.address() as { port: number }).port;
});
afterAll(async () => {
  web.close();
  await srv.close();
});

const opts = () => ({ host: "127.0.0.1", port: srv.port, user: "jetson", keyPath, verifyHost: async () => true });

describe("SshManager", () => {
  it("connects with a key and runs a command", async () => {
    const m = new SshManager();
    await m.connect(opts());
    expect(m.state).toBe("connected");
    const r = await m.exec("echo hi");
    expect(r).toEqual({ code: 0, stdout: "hi\n", stderr: "" });
    m.close();
  });

  it("passes the host key fingerprint to verifyHost and aborts on refusal", async () => {
    const m = new SshManager();
    let seen = "";
    await expect(m.connect({ ...opts(), verifyHost: async (fp) => ((seen = fp), false) })).rejects.toThrow();
    expect(seen).toMatch(/^SHA256:/);
    expect(m.state).toBe("disconnected");
  });

  it("forwards a local port to the remote web port", async () => {
    const m = new SshManager();
    await m.connect(opts());
    const local = await m.forward(webPort);
    const body = await new Promise<string>((res, rej) => {
      http.get(`http://127.0.0.1:${local}/`, (r) => {
        let b = "";
        r.on("data", (d) => (b += d));
        r.on("end", () => res(b));
      }).on("error", rej);
    });
    expect(body).toBe("gui");
    m.close();
  });

  it("rejects commands with a clear message when not connected", async () => {
    const m = new SshManager();
    await expect(m.exec("true")).rejects.toThrow(DISCONNECTED);
    await expect(m.openPty(80, 24)).rejects.toThrow(DISCONNECTED);
  });

  it("reports a missing key file", async () => {
    const m = new SshManager();
    const prev = process.env.SSH_AUTH_SOCK;
    delete process.env.SSH_AUTH_SOCK;
    await expect(m.connect({ ...opts(), keyPath: join(dir, "nope") })).rejects.toThrow("SSH 키 파일이 없습니다");
    if (prev) process.env.SSH_AUTH_SOCK = prev;
  });
});

import { describe, expect, it } from "vitest";
import net from "node:net";
import { probe } from "../src/main/probe";

describe("probe", () => {
  it("reports reachable with a latency when the port accepts", async () => {
    const srv = net.createServer((s) => s.end()).listen(0, "127.0.0.1");
    await new Promise((r) => srv.once("listening", r));
    const r = await probe("127.0.0.1", (srv.address() as net.AddressInfo).port);
    srv.close();
    expect(r.ok).toBe(true);
    expect(typeof r.ms).toBe("number");
  });
  it("reports unreachable on a closed port", async () => {
    const srv = net.createServer().listen(0, "127.0.0.1");
    await new Promise((r) => srv.once("listening", r));
    const port = (srv.address() as net.AddressInfo).port;
    await new Promise((r) => srv.close(r));
    expect(await probe("127.0.0.1", port)).toEqual({ ok: false });
  });
  it("gives up within the timeout on a silent host", async () => {
    const t0 = Date.now();
    // 10.255.255.1: 라우팅되지만 응답 없는 주소 → 타임아웃 경로
    const r = await probe("10.255.255.1", 22, 300);
    expect(r.ok).toBe(false);
    expect(Date.now() - t0).toBeLessThan(1500);
  });
  it("treats an empty host as unreachable", async () => {
    expect(await probe("", 22)).toEqual({ ok: false });
  });
});

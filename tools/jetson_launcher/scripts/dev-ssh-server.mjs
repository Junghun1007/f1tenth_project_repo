// 개발·테스트용 로컬 SSH 서버. 공개키 인증만 받고, exec는 로컬 sh로 실행한다.
// 직접 실행: node scripts/dev-ssh-server.mjs  → .dev-ssh/ 에 클라이언트 키를 만들고 127.0.0.1:2222 로 대기
// 테스트에서는 startDevSshServer()를 import해 쓴다.
import { spawn } from "node:child_process";
import { mkdirSync, writeFileSync } from "node:fs";
import { createServer } from "node:http";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { timingSafeEqual } from "node:crypto";
import ssh2 from "ssh2";

const { Server, utils } = ssh2;

export function makeKeys() {
  const host = utils.generateKeyPairSync("ed25519");
  const client = utils.generateKeyPairSync("ed25519");
  return { hostPrivate: host.private, clientPrivate: client.private, clientPublic: client.public };
}

/** @returns {Promise<{port:number, close:()=>Promise<void>, server:any}>} */
export function startDevSshServer({ port = 0, hostPrivate, clientPublic, user = "jetson" }) {
  const allowed = utils.parseKey(clientPublic);
  const server = new Server({ hostKeys: [hostPrivate] }, (conn) => {
    conn.on("authentication", (ctx) => {
      if (ctx.method === "publickey" && ctx.username === user && ctx.key.algo === allowed.type &&
          timingSafeEqual(ctx.key.data, allowed.getPublicSSH())) {
        if (!ctx.signature) return ctx.accept();
        if (allowed.verify(ctx.blob, ctx.signature, ctx.hashAlgo) === true) return ctx.accept();
      }
      ctx.reject(["publickey"]);
    });
    conn.on("ready", () => {
      conn.on("session", (accept) => {
        const session = accept();
        session.on("pty", (acc) => acc && acc());
        session.on("window-change", (acc) => acc && acc());
        const run = (stream, args) => {
          const child = spawn("sh", args, { env: { ...process.env, TERM: "xterm-256color" } });
          stream.pipe(child.stdin);
          child.stdout.pipe(stream, { end: false });
          child.stderr.pipe(stream.stderr, { end: false });
          child.on("close", (code) => { stream.exit(code ?? 0); stream.end(); });
          stream.on("close", () => child.kill());
        };
        session.on("exec", (acc, _rej, info) => run(acc(), ["-c", info.command]));
        session.on("shell", (acc) => run(acc(), ["-i"]));
      });
      conn.on("tcpip", (accept, reject, info) => {
        // 개발용: 원격 포트 forwarding을 로컬 같은 포트로 이어 준다
        import("node:net").then(({ default: net }) => {
          const sock = net.connect(info.destPort, "127.0.0.1", () => {
            const ch = accept();
            sock.pipe(ch).pipe(sock);
            ch.on("close", () => sock.destroy());
          });
          sock.on("error", () => reject());
        });
      });
    });
    conn.on("error", () => {});
  });
  return new Promise((resolve) => {
    server.listen(port, "127.0.0.1", () => {
      resolve({ port: server.address().port, server, close: () => new Promise((r) => server.close(() => r())) });
    });
  });
}

if (process.argv[1] && fileURLToPath(import.meta.url) === resolve(process.argv[1])) {
  const WEB_PORT = Number(process.env.DEV_WEB_PORT ?? 18765);
  const dir = ".dev-ssh";
  mkdirSync(dir, { recursive: true });
  const keys = makeKeys();
  const keyPath = join(process.cwd(), dir, "id_ed25519");
  writeFileSync(keyPath, keys.clientPrivate, { mode: 0o600 });
  const { port } = await startDevSshServer({ port: 2222, ...keys });
  // 웹 GUI 흉내: DEV_WEB_PORT(기본 18765)에서 간단한 페이지
  createServer((req, res) => {
    if (req.url?.startsWith("/api/params")) { res.setHeader("content-type", "application/json"); res.end('{"params":[]}'); return; }
    res.setHeader("content-type", "text/html; charset=utf-8");
    res.end("<h1 style='font-family:sans-serif'>auto_control 웹 GUI (개발용 가짜 페이지)</h1>");
  }).listen(WEB_PORT, "127.0.0.1");
  console.log(`dev SSH server: 127.0.0.1:${port} user=jetson key=${keyPath}`);
  console.log(`fake web GUI: 127.0.0.1:${WEB_PORT}`);
}

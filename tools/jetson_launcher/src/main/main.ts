import { app, BrowserWindow, dialog, ipcMain, WebContentsView, shell } from "electron";
import { join } from "node:path";
import type { Bounds } from "../core/api";
import type { Profile } from "../core/types";
import { LauncherService } from "./service";
import { KnownHosts, ProfileStore } from "./store";
import { runSmoke } from "./smoke";
import { tailscaleStatusJson } from "./tailscale";
import { probe } from "./probe";
import { parseTailscale } from "../core/status";
import { targets } from "../core/route";

const SMOKE_DIR = process.env.JL_SMOKE_DIR;
if (SMOKE_DIR) app.setPath("userData", join(SMOKE_DIR, "userData"));

let win: BrowserWindow | null = null;
let webView: WebContentsView | null = null;
let webUrl: string | null = null;
let webBounds: Bounds | null = null;
// 웹 GUI 탭에서 열 경로 (시작 옵션 web_view): "" 기존 웹 GUI, "tesla/" 테슬라 프리뷰
let webPath = "";
let htmlFullscreen = false;
function applyWebBounds() {
  if (!win || !webView || !webBounds) return;
  if (htmlFullscreen) {
    const { width, height } = win.getContentBounds();
    webView.setBounds({ x: 0, y: 0, width, height });
    return;
  }
  const b = webBounds;
  webView.setBounds({ x: Math.round(b.x), y: Math.round(b.y), width: Math.round(b.width), height: Math.round(b.height) });
}
const pageUrl = () => (webUrl ? new URL(webPath, webUrl).toString() : null);

const store = new ProfileStore(join(app.getPath("userData"), "profiles.json"));
const knownHosts = new KnownHosts(join(app.getPath("userData"), "known_hosts.json"));

const send = (ch: string, ...args: unknown[]) => {
  if (win && !win.isDestroyed()) win.webContents.send(ch, ...args);
};

const service = new LauncherService({
  status: (s) => send("status", s),
  sessionEnded: (e) => send("session-ended", e),
  termData: (id, d) => send("term-data", id, d),
  termExit: (id) => send("term-exit", id),
  webUrl: (url) => {
    webUrl = url;
    send("web-url", url);
    if (webView && url && webBounds) webView.webContents.loadURL(pageUrl()!).catch(() => {});
  },
});

// 호스트 키 확인: 렌더러에 묻고 답을 기다린다
let hostKeySeq = 0;
const hostKeyWaiters = new Map<number, (ok: boolean) => void>();
ipcMain.on("hostkey-answer", (_e, id: number, ok: boolean) => {
  hostKeyWaiters.get(id)?.(ok);
  hostKeyWaiters.delete(id);
});

function verifierFor(p: Profile) {
  return (host: string) => async (fp: string) => {
    const key = `${host}:${p.port}`;
    const saved = knownHosts.get(key);
    if (saved === fp) return true;
    // 같은 젯슨을 다른 경로(Tailscale ↔ 와이파이)로 처음 붙는 경우: 다른 주소에 저장된 지문과 같으면 그대로 믿는다
    if (saved === undefined && targets(p).some((t) => t.host !== host && knownHosts.get(`${t.host}:${p.port}`) === fp)) {
      knownHosts.set(key, fp);
      return true;
    }
    const id = ++hostKeySeq;
    const ok = await new Promise<boolean>((resolve) => {
      hostKeyWaiters.set(id, resolve);
      send("hostkey-ask", { id, host: key, fingerprint: fp, changed: saved !== undefined });
    });
    if (ok && saved === undefined) knownHosts.set(key, fp);
    // 지문이 바뀐 경우는 이번 접속만 허용하지 않는다: 렌더러가 거부만 제공
    return ok && saved === undefined;
  };
}

function ensureWebView(): WebContentsView {
  if (webView) return webView;
  webView = new WebContentsView({ webPreferences: { nodeIntegration: false, contextIsolation: true, sandbox: true } });
  webView.webContents.setWindowOpenHandler(({ url }) => {
    shell.openExternal(url);
    return { action: "deny" };
  });
  // 웹 페이지 전체화면 (테슬라 프리뷰의 전체화면 버튼): 창이 전체화면이 되고, 웹 보기를 탭 영역이 아니라 창 전체로 키운다
  webView.webContents.on("enter-html-full-screen", () => {
    htmlFullscreen = true;
    applyWebBounds();
  });
  webView.webContents.on("leave-html-full-screen", () => {
    htmlFullscreen = false;
    applyWebBounds();
  });
  return webView;
}

ipcMain.handle("profiles:list", () => store.list());
ipcMain.handle("profiles:save", (_e, p: Profile) => store.save(p));
ipcMain.handle("profiles:remove", (_e, id: string) => store.remove(id));
ipcMain.handle("profiles:pickKey", async () => {
  const r = await dialog.showOpenDialog(win!, { title: "SSH 개인키 선택", properties: ["openFile", "showHiddenFiles"] });
  return r.canceled ? null : r.filePaths[0];
});
ipcMain.handle("connect", (_e, id: string, passphrase?: string) => {
  const p = store.get(id);
  if (!p) return { ok: false, error: "프로필이 없습니다" };
  return service.connect(p, verifierFor(p), passphrase);
});
ipcMain.handle("disconnect", () => service.disconnect());
ipcMain.on("app:quit", () => win?.close());
ipcMain.handle("check", async (_e, host: string, port: number, lanHost?: string) => {
  const [ts, reach, lanReach] = await Promise.all([
    tailscaleStatusJson(), host ? probe(host, port || 22) : undefined, lanHost ? probe(lanHost, port || 22) : undefined,
  ]);
  return { tailscale: parseTailscale(ts, host), reach, lanReach };
});
ipcMain.handle("session:start", (_e, profileId: string, presetId: string, opts?: { useDefaults?: boolean }) => {
  const p = store.get(profileId);
  return p ? service.start(p, presetId, opts) : { ok: false, error: "프로필이 없습니다" };
});
ipcMain.handle("session:stop", (_e, name: string) => service.stop(name));
ipcMain.handle("session:kill", (_e, name: string) => service.kill(name));
ipcMain.handle("nomachine", (_e, on: boolean) => service.nomachine(on));
ipcMain.handle("term:open", (_e, opts) => service.openTerm(opts));
ipcMain.on("term:write", (_e, id: number, data: string) => service.termWrite(id, data));
ipcMain.on("term:resize", (_e, id: number, c: number, r: number) => service.termResize(id, c, r));
ipcMain.on("term:close", (_e, id: number) => service.termClose(id));
ipcMain.on("web:show", (_e, b: Bounds) => {
  if (!win) return;
  const v = ensureWebView();
  webBounds = b;
  if (!win.contentView.children.includes(v)) {
    win.contentView.addChildView(v);
    // 탭을 오갈 때마다 새로 고치지 않도록, 주소가 바뀐 경우에만 불러온다
    if (webUrl && v.webContents.getURL() !== pageUrl()) v.webContents.loadURL(pageUrl()!).catch(() => {});
  }
  applyWebBounds();
});
ipcMain.on("web:hide", () => {
  webBounds = null;
  if (win && webView && win.contentView.children.includes(webView)) win.contentView.removeChildView(webView);
});
ipcMain.on("web:reload", () => {
  if (webView && webUrl) webView.webContents.loadURL(pageUrl()!).catch(() => {});
});
ipcMain.on("web:path", (_e, path: string) => {
  const next = path === "tesla/" ? path : "";
  if (next === webPath) return;
  webPath = next;
  if (webView && webUrl) webView.webContents.loadURL(pageUrl()!).catch(() => {});
});

function createWindow() {
  win = new BrowserWindow({
    width: 1280, height: 820, minWidth: 900, minHeight: 600, title: "Jetson Launcher",
    webPreferences: { preload: join(__dirname, "preload.js"), contextIsolation: true, nodeIntegration: false, sandbox: false },
  });
  win.loadFile(join(__dirname, "renderer", "index.html"));
  win.on("resize", () => { if (htmlFullscreen) applyWebBounds(); });   // 전체화면 전환 애니메이션 뒤 크기 맞춤
  if (SMOKE_DIR) win.webContents.once("did-finish-load", () => runSmoke(win!, SMOKE_DIR, () => webView));
  win.on("minimize", () => service.setSlow(true));
  win.on("restore", () => service.setSlow(false));
  win.on("blur", () => service.setSlow(false));
  win.on("close", (e) => {
    const running = service.runningCount();
    if (running > 0 && win) {
      const choice = dialog.showMessageBoxSync(win, {
        type: "info", buttons: ["닫기", "취소"], defaultId: 0, cancelId: 1,
        message: "실행 중인 세션은 젯슨에서 계속 실행됩니다.", detail: "다시 접속하면 이어서 보고 종료할 수 있습니다.",
      });
      if (choice === 1) e.preventDefault();
    }
  });
  win.on("closed", () => {
    win = null;
    webView = null;
  });
}

app.whenReady().then(createWindow);
app.on("window-all-closed", () => {
  service.disconnect();
  app.quit();
});

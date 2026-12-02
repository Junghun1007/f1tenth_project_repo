// 개발용 스모크 실행: JL_SMOKE_DIR=<폴더> 일 때만 동작.
// scripts/dev-ssh-server.mjs(127.0.0.1:2222)에 접속해 화면을 차례로 캡처하고 종료한다.
import { app, type BrowserWindow, type WebContentsView } from "electron";
import { writeFileSync } from "node:fs";
import { join } from "node:path";

const wait = (ms: number) => new Promise((r) => setTimeout(r, ms));

/** 기본은 dev-ssh-server. JL_SMOKE_HOST 등으로 다른 호스트(실제 젯슨)에 붙을 수 있다 */
function target() {
  const e = process.env;
  return {
    name: e.JL_SMOKE_HOST ? "smoke" : "dev-local", host: e.JL_SMOKE_HOST ?? "127.0.0.1", port: e.JL_SMOKE_PORT ?? (e.JL_SMOKE_HOST ? "22" : "2222"),
    user: e.JL_SMOKE_USER ?? "jetson", key: e.JL_SMOKE_KEY ?? join(process.cwd(), ".dev-ssh", "id_ed25519"),
    workdir: e.JL_SMOKE_WORKDIR ?? "~", webPort: e.JL_SMOKE_WEBPORT ?? "18765",
  };
}

export async function runSmoke(win: BrowserWindow, dir: string, web: () => WebContentsView | null) {
  const js = (code: string) => win.webContents.executeJavaScript(code);
  const shot = async (name: string) => writeFileSync(join(dir, `${name}.png`), (await win.webContents.capturePage()).toPNG());
  await wait(800);
  await js(`(() => {
    const set = (id, v) => { const el = document.getElementById(id); el.value = v; el.dispatchEvent(new Event('input')); };
    const c = ${JSON.stringify(target())};
    set('lgName', c.name); set('lgRoute', 'auto'); set('lgLanHost', c.host); set('lgHost', '100.64.0.250'); set('lgPort', c.port); set('lgUser', c.user);
    set('lgKey', c.key); set('lgWorkdir', c.workdir); set('lgWebPort', c.webPort);
  })()`);
  await wait(2500);
  await shot("1-login");
  if (process.env.JL_SMOKE_QUIT) {
    // 로그인 화면 [종료] 버튼이 앱을 끝내는지 확인
    await js(`document.getElementById('lgQuit').click()`);
    return;
  }
  await js(`document.getElementById('lgConnect').click()`);
  for (let i = 0; i < 20; i++) {
    await wait(300);
    // 처음 보는 호스트 키 확인 창이 뜨면 접속
    const fp = await js(`(() => { const b = [...document.querySelectorAll('#modal button')].find(x => x.textContent === '접속'); if (!b) return ''; const t = document.getElementById('modal').innerText; b.click(); return t; })()`);
    if (fp) writeFileSync(join(dir, "hostkey.txt"), String(fp));
    if (await js(`!document.getElementById('main').classList.contains('hidden')`)) break;
  }
  await wait(3000);
  await shot("2-main");
  const v = web();
  if (v) writeFileSync(join(dir, "2b-webview.png"), (await v.webContents.capturePage()).toPNG());
  writeFileSync(join(dir, "webview-url.txt"), v ? v.webContents.getURL() : "no web view");
  await js(`[...document.querySelectorAll('#tabs .tab')].find(x => x.textContent === '+').click()`);
  await wait(1500);
  await shot("3-terminal");
  await js(`(() => { const t = [...document.querySelectorAll('.toggle input')][0]; t.click(); })()`);
  await wait(300);
  await shot("4-defaults");
  const preview = await js(`document.getElementById('sfPreview').textContent`);
  writeFileSync(join(dir, "preview.txt"), String(preview));
  app.quit();
}

import { Terminal } from "@xterm/xterm";
import { FitAddon } from "@xterm/addon-fit";
import { $, alertBox, h, jl } from "./dom";

interface Tab {
  key: string;
  title: string;
  kind: "web" | "term";
  pane: HTMLElement;
  term?: Terminal;
  fit?: FitAddon;
  termId?: number;
  attach?: string;
  dead?: boolean;
}

/** 탭: 웹 GUI(준비되면 맨 앞에 생김) + 터미널들 */
const tabs: Tab[] = [];
let active = "";
let webUrl: string | null = null;
let webHidden = false;
let seq = 0;
const WEB = "web";
const empty = h("div", { class: "pane web" }, "터미널이 없습니다. + 를 눌러 새 셸을 여세요.");

function termTheme() {
  const dark = matchMedia("(prefers-color-scheme: dark)").matches;
  return dark ? { background: "#121211", foreground: "#ecebe7" } : { background: "#1e1e1c", foreground: "#ecebe7" };
}

export function initTabs() {
  $("panes").append(empty);
  new ResizeObserver(() => layout()).observe($("panes"));
  window.addEventListener("resize", () => layout());
  jl().term.onData((id, d) => tabs.find((t) => t.termId === id)?.term?.write(d));
  jl().term.onExit((id) => {
    const t = tabs.find((x) => x.termId === id);
    if (!t) return;
    t.dead = true;
    t.term?.write("\r\n\x1b[33m[연결이 닫혔습니다. 다시 열려면 탭을 닫고 새로 여세요]\x1b[0m\r\n");
  });
  jl().onWebUrl((url) => {
    webUrl = url;
    // 준비되면 웹 GUI 탭을 열고, 실행이 끝나면 탭을 없앤다
    if (url) openWebTab();
    else closeTab(WEB);
  });
  render();
}

export function setWebHidden(hidden: boolean) {
  webHidden = hidden;
  layout();
}

export function select(key: string) {
  active = key;
  render();
}

/** 웹 GUI 탭을 열거나(닫았던 경우 다시) 앞으로 가져온다 */
export function openWebTab() {
  if (!webUrl) return;
  if (!tabs.some((t) => t.key === WEB)) {
    const pane = h("div", { class: "pane web" });
    $("panes").append(pane);
    tabs.unshift({ key: WEB, title: "웹 GUI", kind: "web", pane });
  }
  select(WEB);
}

/** 접속하면 기본 셸 하나를 연다 (이미 있으면 그대로) */
export function ensureDefaultTerminal() {
  if (!tabs.some((t) => t.kind === "term")) openTerminal().catch((e) => alertBox("터미널", String(e)));
}

export async function openTerminal(attach?: string) {
  const term = new Terminal({ fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace", fontSize: 13, cursorBlink: true, theme: termTheme(), scrollback: 5000 });
  const fit = new FitAddon();
  term.loadAddon(fit);
  const pane = h("div", { class: "pane term" });
  $("panes").append(pane);
  const key = `t${++seq}`;
  const t: Tab = { key, title: attach ?? `셸 ${seq}`, kind: "term", pane, term, fit, attach };
  tabs.push(t);
  active = key;
  render();
  term.open(pane);
  fit.fit();
  const r = await jl().term.open({ attach, cols: term.cols, rows: term.rows });
  if (!r.ok || r.value === undefined) {
    term.write(`\x1b[31m${r.error ?? "터미널을 열 수 없습니다"}\x1b[0m\r\n`);
    t.dead = true;
    return;
  }
  t.termId = r.value;
  term.onData((d) => t.termId && !t.dead && jl().term.write(t.termId, d));
  term.onResize(({ cols, rows }) => t.termId && jl().term.resize(t.termId, cols, rows));
  // OS별 복사·붙여넣기: 선택이 있으면 Ctrl/Cmd+C는 복사
  term.attachCustomKeyEventHandler((e) => {
    const mod = jl().platform === "darwin" ? e.metaKey : e.ctrlKey && e.shiftKey;
    if (e.type === "keydown" && mod && e.key.toLowerCase() === "c" && term.hasSelection()) {
      navigator.clipboard.writeText(term.getSelection());
      return false;
    }
    if (e.type === "keydown" && mod && e.key.toLowerCase() === "v") {
      navigator.clipboard.readText().then((s) => t.termId && jl().term.write(t.termId, s));
      return false;
    }
    return true;
  });
  term.focus();
}

/** 재접속 후: 끊긴 tmux 붙기 탭은 다시 붙는다 */
export function reattachDead() {
  for (const t of [...tabs]) {
    if (t.kind === "term" && t.dead && t.attach) {
      closeTab(t.key);
      openTerminal(t.attach);
    }
  }
}

export function closeAllTerminals() {
  for (const t of [...tabs]) if (t.kind === "term") closeTab(t.key);
}

function closeTab(key: string) {
  const i = tabs.findIndex((t) => t.key === key);
  if (i < 0) return;
  const t = tabs[i];
  if (t.termId && !t.dead) jl().term.close(t.termId);
  t.term?.dispose();
  t.pane.remove();
  tabs.splice(i, 1);
  if (active === key) active = tabs[Math.max(0, i - 1)]?.key ?? "";
  render();
}

function render() {
  const nav = $("tabs");
  nav.replaceChildren(
    ...tabs.map((t) =>
      h("span", { class: `tab${t.key === active ? " on" : ""}`, role: "tab", onclick: () => select(t.key) },
        t.kind === "term" ? "▸ " + t.title : t.title,
        h("button", { class: "x ghost", title: "탭 닫기", "aria-label": "탭 닫기", onclick: (e: Event) => { e.stopPropagation(); closeTab(t.key); } }, "×")),
    ),
    h("button", { class: "tab", title: "새 셸", onclick: () => openTerminal().catch((e) => alertBox("터미널", String(e))) }, "+"),
  );
  for (const t of tabs) t.pane.classList.toggle("hidden", t.key !== active);
  empty.classList.toggle("hidden", tabs.length > 0);
  // 웹 GUI 탭을 보는 동안은 실행 폼을 접어 화면을 넓게 쓴다
  $("content").classList.toggle("web-active", active === WEB);
  layout();
}

function layout() {
  const t = tabs.find((x) => x.key === active);
  if (t?.kind === "term") {
    try {
      t.fit?.fit();
    } catch {
      /* 숨겨진 동안은 무시 */
    }
  }
  const show = t?.kind === "web" && webUrl && !webHidden && !$("main").classList.contains("hidden");
  if (show) {
    const r = $("panes").getBoundingClientRect();
    jl().web.show({ x: r.x + 1, y: r.y + 1, width: r.width - 2, height: r.height - 2 });
  } else jl().web.hide();
}

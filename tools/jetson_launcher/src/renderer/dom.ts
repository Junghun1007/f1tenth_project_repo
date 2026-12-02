import type { JlApi } from "../core/api";

declare global {
  interface Window { jl: JlApi }
}

export const jl = (): JlApi => window.jl;

export const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;

type Attrs = Record<string, string | number | boolean | EventListener | undefined>;

/** 작은 DOM 헬퍼: on* 속성은 이벤트, false/undefined는 생략 */
export function h(tag: string, attrs: Attrs = {}, ...children: (Node | string | null | undefined | false)[]): HTMLElement {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === false) continue;
    if (k.startsWith("on") && typeof v === "function") el.addEventListener(k.slice(2), v);
    else if (k === "class") el.className = String(v);
    else if (v === true) el.setAttribute(k, "");
    else el.setAttribute(k, String(v));
  }
  for (const c of children) if (c !== null && c !== undefined && c !== false) el.append(c);
  return el;
}

let modalHooks: { open(): void; close(): void } = { open() {}, close() {} };
export function setModalHooks(hooks: typeof modalHooks) {
  modalHooks = hooks;
}

/** 모달. 웹 GUI 뷰는 DOM 위에 그려지므로 열려 있는 동안 숨긴다. 결과는 누른 버튼의 value. */
export function modal(title: string, body: (Node | string)[], buttons: { label: string; value: string; cls?: string }[]): Promise<string> {
  const back = $("modalBack");
  const box = $("modal");
  modalHooks.open();
  return new Promise((resolve) => {
    const done = (v: string) => {
      back.classList.add("hidden");
      box.replaceChildren();
      modalHooks.close();
      resolve(v);
    };
    box.replaceChildren(
      h("h1", { style: "font-size:16px" }, title),
      h("div", { style: "margin-top:8px" }, ...body),
      h("div", { class: "actions", style: "justify-content:flex-end" },
        ...buttons.map((b) => h("button", { class: b.cls ?? "", onclick: () => done(b.value) }, b.label))),
    );
    back.classList.remove("hidden");
    (box.querySelector("input") as HTMLInputElement | null)?.focus();
  });
}

export function alertBox(title: string, text: string, pre = false) {
  return modal(title, [pre ? h("pre", { class: "mono" }, text) : h("p", { style: "white-space:pre-wrap" }, text)], [{ label: "확인", value: "ok", cls: "primary" }]);
}

export function confirmBox(title: string, text: string, ok = "확인", danger = false) {
  return modal(title, [h("p", { style: "white-space:pre-wrap" }, text)], [
    { label: "취소", value: "no" },
    { label: ok, value: "yes", cls: danger ? "primary danger" : "primary" },
  ]).then((v) => v === "yes");
}

export function elapsed(createdSec: number): string {
  if (!createdSec) return "";
  const s = Math.max(0, Math.floor(Date.now() / 1000 - createdSec));
  const hh = Math.floor(s / 3600);
  const mm = Math.floor((s % 3600) / 60);
  const ss = s % 60;
  const z = (n: number) => String(n).padStart(2, "0");
  return hh ? `${hh}:${z(mm)}:${z(ss)}` : `${z(mm)}:${z(ss)}`;
}

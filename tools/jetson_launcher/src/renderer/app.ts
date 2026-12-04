import { AUTO_DRIVE_FIELDS, webViewPath } from "../core/autoDriveForm";
import { rosCommand, sessionName } from "../core/commands";
import { canStart } from "../core/conflicts";
import type { Hardware, Preset, Profile, Reach, StatusSnapshot } from "../core/types";
import { targets, VIA_LABEL } from "../core/route";
import { $, alertBox, confirmBox, elapsed, h, jl, modal, setModalHooks } from "./dom";
import { closeAllTerminals, ensureDefaultTerminal, initTabs, openTerminal, openWebTab, reattachDead, setWebHidden } from "./tabs";

let profiles: Profile[] = [];
let profile: Profile | null = null;
let status: StatusSnapshot | null = null;
let selectedPreset = "";
let lastSsh = "disconnected";

const field = (id: string) => $<HTMLInputElement>(id);
const LOGIN_FIELDS: [keyof Profile, string][] = [
  ["name", "lgName"], ["route", "lgRoute"], ["lanHost", "lgLanHost"], ["host", "lgHost"], ["user", "lgUser"], ["port", "lgPort"],
  ["keyPath", "lgKey"], ["workdir", "lgWorkdir"], ["webPort", "lgWebPort"], ["extraEnv", "lgExtraEnv"],
];

/* ---------------- 로그인 ---------------- */

function fillLogin(p: Profile) {
  const sel = $<HTMLSelectElement>("lgProfile");
  sel.replaceChildren(...profiles.map((x) => h("option", { value: x.id, selected: x.id === p.id }, x.name || x.id)));
  for (const [k, id] of LOGIN_FIELDS) field(id).value = String(p[k] ?? (k === "route" ? "auto" : ""));
  checkTailscale();
}

function readLogin(base: Profile): Profile {
  const p = { ...base };
  for (const [k, id] of LOGIN_FIELDS) {
    const v = field(id).value.trim();
    (p as Record<string, unknown>)[k] = k === "port" || k === "webPort" ? Number(v) : v;
  }
  return p;
}

/** 로그인 화면: 입력이 바뀌면 바로, 그 뒤로는 2초마다 젯슨 SSH 포트를 직접 확인 */
let checkTimer = 0;
let checkSeq = 0;
function checkTailscale(delay = 300) {
  clearTimeout(checkTimer);
  checkTimer = window.setTimeout(async () => {
    if ($("login").classList.contains("hidden")) return;
    const route = field("lgRoute").value as Profile["route"];
    const host = route === "lan" ? "" : field("lgHost").value.trim();
    const lanHost = route === "tailscale" ? "" : field("lgLanHost").value.trim();
    const box = $("lgTailscale");
    const seq = ++checkSeq;
    if (!host && !lanHost) box.replaceChildren();
    else {
      const r = await jl().check(host, Number(field("lgPort").value) || 22, lanHost || undefined);
      // 확인 중에 입력이 바뀌었으면 옛 결과는 버린다
      if (seq === checkSeq) {
        box.replaceChildren(
          ...(lanHost ? [reachBadge(r.lanReach, "와이파이")] : []),
          ...(host ? [tailscaleBadge(r.tailscale.state), reachBadge(r.reach, "Tailscale")] : []),
        );
      }
    }
    checkTailscale(2000);
  }, delay);
}

/** 로컬 Tailscale이 켜져 있는지만 표시 (젯슨 온라인 여부는 reach로 직접 확인) */
function tailscaleLocal(state: string): [string, string] {
  if (state === "local-down") return ["bad", "꺼짐"];
  if (state === "missing") return ["", "미설치"];
  return ["ok", "켜짐"];
}

function tailscaleBadge(state: string): HTMLElement {
  const [cls, label] = tailscaleLocal(state);
  return h("span", {}, h("span", { class: `dot ${cls}` }), `Tailscale ${label}`);
}

function reachLabel(r?: Reach): [string, string] {
  if (!r) return ["", "확인 중"];
  return r.ok ? ["ok", `응답 · ${r.ms} ms`] : ["bad", "응답 없음"];
}

function reachBadge(r: Reach | undefined, via: string): HTMLElement {
  const [cls, label] = reachLabel(r);
  return h("span", {}, h("span", { class: `dot ${cls}` }), `젯슨(${via}) ${label}`);
}

async function onConnect(e: Event) {
  e.preventDefault();
  const sel = $<HTMLSelectElement>("lgProfile");
  const base = profiles.find((p) => p.id === sel.value)!;
  const p = readLogin(base);
  if (!targets(p).length) {
    $("lgError").textContent = p.route === "lan" ? "와이파이 주소를 입력하세요" : p.route === "tailscale" ? "Tailscale 주소를 입력하세요" : "와이파이 또는 Tailscale 주소를 입력하세요";
    return;
  }
  profiles = await jl().profiles.save(p);
  profile = p;
  $("lgError").textContent = "";
  const btn = $<HTMLButtonElement>("lgConnect");
  btn.disabled = true;
  btn.textContent = "접속 중…";
  try {
    let r = await jl().connect(p.id);
    if (r.needPassphrase) {
      const pass = await askPassphrase();
      if (pass === null) return;
      r = await jl().connect(p.id, pass);
    }
    if (!r.ok) {
      $("lgError").textContent = r.error ?? "접속하지 못했습니다";
      return;
    }
    showMain();
  } finally {
    btn.disabled = false;
    btn.textContent = "접속";
  }
}

async function askPassphrase(): Promise<string | null> {
  const input = h("input", { type: "password", "aria-label": "키 암호" }) as HTMLInputElement;
  const v = await modal("SSH 키 암호", [h("p", {}, "키에 암호가 걸려 있습니다. 이번 실행에만 메모리에 둡니다."), input], [
    { label: "취소", value: "no" }, { label: "확인", value: "yes", cls: "primary" },
  ]);
  return v === "yes" ? input.value : null;
}

/* ---------------- 메인 ---------------- */

function showMain() {
  $("login").classList.add("hidden");
  $("main").classList.remove("hidden");
  renderTitle();
  selectedPreset ||= profile!.presets[0]?.id ?? "";
  renderPresets();
  renderStartForm();
  ensureDefaultTerminal();
  setWebHidden(false);
}

async function disconnect() {
  closeAllTerminals();
  await jl().disconnect();
  $("main").classList.add("hidden");
  $("login").classList.remove("hidden");
  setWebHidden(true);
  checkTailscale(0);
}

function renderTitle() {
  if (!profile) return;
  const host = status?.activeHost ?? profile.host;
  const via = status?.via ? ` (${VIA_LABEL[status.via]})` : "";
  $("tbTitle").textContent = `${profile.name} · ${profile.user}@${host}${via}`;
}

function sshLabel(s: StatusSnapshot): [string, string] {
  switch (s.ssh) {
    case "connected": return ["ok", `연결됨${s.rttMs !== undefined ? ` · ${s.rttMs} ms` : ""}`];
    case "reconnecting": return ["bad", "끊김 · 재연결 중"];
    case "connecting": return ["warn", "접속 중"];
    default: return ["bad", "끊김"];
  }
}

function renderStatus() {
  const s = status;
  if (!s) return;
  const [sc, st] = sshLabel(s);
  renderTitle();
  $("tbSsh").replaceChildren(h("span", { class: `dot ${sc}` }), `SSH ${st}`);
  const tbWeb = $<HTMLButtonElement>("tbWeb");
  tbWeb.disabled = !s.webReady;
  tbWeb.title = s.webReady ? "자율 주행 웹 GUI를 탭으로 엽니다" : "자율 주행을 실행하면 열 수 있습니다";
  const r = s.remote;
  const ts = tailscaleLocal(s.tailscale.state);
  const reach = reachLabel(s.reach);
  const nx = !r ? ["", "?"] : r.nxActive === "active" ? ["ok", "켜짐"] : r.nxActive === "inactive" ? ["bad", "꺼짐"] : ["", "미설치"];
  const row = (label: string, cls: string, val: string, warn = false) =>
    h("div", { class: `srow${warn ? " warn" : ""}` }, h("span", {}, label), h("span", {}, cls ? h("span", { class: `dot ${cls}` }) : null, val));
  const viewers = r?.nxViewers ?? 0;
  $("statusRows").replaceChildren(
    row("Tailscale", ts[0], ts[1]),
    row(s.via ? `젯슨 (${VIA_LABEL[s.via]})` : "젯슨", reach[0], reach[1]),
    row("SSH", sc, st),
    row("NoMachine 서버", nx[0], nx[1]),
    row("화면 수신", "", r ? (viewers ? `${viewers}명` : "없음") : "?", viewers > 0),
    row("tmux", r ? (r.tmux ? "ok" : "bad") : "", r ? (r.tmux ? "있음" : "없음 (apt install tmux)") : "?"),
  );
  const fw = $("foreignWarn");
  if (r?.foreign.length) {
    fw.classList.remove("hidden");
    fw.replaceChildren(h("div", { class: "strong" }, "앱 밖에서 실행 중인 ROS:"), ...r.foreign.slice(0, 4).map((f) => h("div", { class: "mono" }, f)));
  } else fw.classList.add("hidden");

  const sessions = r?.sessions ?? [];
  $("sessions").replaceChildren(
    ...(sessions.length
      ? sessions.map((x) => {
          const isAuto = profile?.presets.some((p) => sessionName(p) === x.name && p.target === "auto_drive.launch.py");
          return h("div", { class: "sess" },
            h("div", { class: "top" }, h("span", { class: "mono" }, x.name), isAuto ? h("span", { class: s.webReady ? "ok" : "muted" }, s.webReady ? "웹 준비됨" : "웹 대기") : null),
            h("div", { class: "muted meta" }, [x.hardware.join(" · ") || "하드웨어 없음", elapsed(x.created)].filter(Boolean).join(" · ")),
            h("div", { class: "row-inline" },
              h("button", { class: "sm", onclick: () => openTerminal(x.name) }, "세션 보기"),
              isAuto ? h("button", { class: "sm", disabled: !s.webReady, onclick: () => openWebTab() }, "웹 GUI") : null,
              h("button", { class: "sm danger", onclick: () => stopSession(x.name) }, "종료")));
        })
      : [h("div", { class: "muted small" }, "없음")]),
  );
  renderPresets();
  renderStartForm(true);
  if (lastSsh !== "connected" && s.ssh === "connected" && lastSsh === "reconnecting") reattachDead();
  lastSsh = s.ssh;
}

async function stopSession(name: string) {
  const r = await jl().session.stop(name);
  if (!r.ok) return alertBox("종료", r.error ?? "실패");
  if (r.value?.stopped) return;
  if (await confirmBox("종료되지 않았습니다", `${name}이(가) 15초 안에 끝나지 않았습니다.\n강제 종료(tmux kill-session)할까요?`, "강제 종료", true)) {
    const k = await jl().session.kill(name);
    if (!k.ok) alertBox("강제 종료", k.error ?? "실패");
  }
}

async function setNomachine(on: boolean) {
  const viewers = status?.remote?.nxViewers ?? 0;
  if (!on && viewers > 0 && !(await confirmBox("NoMachine 끄기", `NoMachine으로 접속 중인 사람(${viewers}명)의 화면이 끊깁니다.`, "끄기", true))) return;
  const r = await jl().nomachine(on);
  if (!r.ok) alertBox("NoMachine", r.error ?? "실패");
}

/* ---------------- 프리셋 ---------------- */

const sessionsNow = () => status?.remote?.sessions ?? [];

function renderPresets() {
  if (!profile) return;
  $("presets").replaceChildren(
    ...profile.presets.map((p) => {
      const gate = startGate(p);
      return h("button", { class: `preset ghost${p.id === selectedPreset ? " sel" : ""}${gate.ok ? "" : " blocked"}`, onclick: () => { selectedPreset = p.id; renderPresets(); renderStartForm(); } },
        h("span", { class: "name" }, p.name), h("span", { class: "why" }, gate.ok ? "▶" : !status?.remote?.tmux ? "tmux 없음" : p.hardware.length ? `${p.hardware.join("·")} 사용 중` : "실행 중"));
    }),
  );
}

async function savePreset(p: Preset) {
  if (!profile) return;
  const i = profile.presets.findIndex((x) => x.id === p.id);
  if (i >= 0) profile.presets[i] = p;
  else profile.presets.push(p);
  profiles = await jl().profiles.save(profile);
}

let saveTimer = 0;
function saveSoon(p: Preset) {
  clearTimeout(saveTimer);
  saveTimer = window.setTimeout(() => savePreset(p), 400);
}

/** tmux가 없으면 어떤 프리셋도 시작할 수 없다 */
function startGate(p: Preset): { ok: boolean; reason?: string } {
  if (status?.remote && !status.remote.tmux) return { ok: false, reason: "젯슨에 tmux가 없습니다: sudo apt install tmux" };
  return canStart(p, sessionsNow());
}

function renderStartForm(statusOnly = false) {
  const box = $("startForm");
  const p = profile?.presets.find((x) => x.id === selectedPreset);
  if (!p) {
    box.replaceChildren(h("p", { class: "muted" }, "왼쪽에서 실행 프리셋을 고르세요."));
    return;
  }
  const gate = startGate(p);
  if (statusOnly && box.dataset.preset === p.id) {
    // 입력 중인 폼은 다시 그리지 않고 상태만 갱신
    $("sfReason").textContent = gate.ok ? "" : gate.reason ?? "";
    $<HTMLButtonElement>("sfStart").disabled = !gate.ok;
    $<HTMLButtonElement>("sfStartDefault").disabled = !gate.ok;
    return;
  }
  box.dataset.preset = p.id;
  const preview = h("div", { class: "preview mono", id: "sfPreview" }, rosCommand(p));
  const update = () => {
    preview.textContent = rosCommand(p);
    for (const el of box.querySelectorAll<HTMLInputElement>("[data-arg]")) el.disabled = !!p.useDefaults;
    saveSoon(p);
  };

  let fields: HTMLElement;
  if (p.form === "auto_drive") {
    const v = (p.formValues ??= {});
    fields = h("div", {},
      h("div", { class: "form-grid" },
        ...AUTO_DRIVE_FIELDS.map((f) => {
          if (f.type === "bool") {
            const cb = h("input", { type: "checkbox", "data-arg": "1", checked: v[f.key] === true, onchange: (e: Event) => { v[f.key] = (e.target as HTMLInputElement).checked; update(); } });
            return h("label", { class: "check" }, cb, f.label);
          }
          if (f.type === "select") {
            return h("label", {}, f.label, h("select", { ...(f.launcherOnly ? {} : { "data-arg": "1" }), onchange: (e: Event) => { v[f.key] = (e.target as HTMLSelectElement).value; update(); } },
              ...f.options!.map((o) => h("option", { value: o, selected: (v[f.key] ?? "") === o }, o || "(기본값)"))));
          }
          return h("label", {}, f.label, h("input", { "data-arg": "1", type: "text", inputmode: "decimal", placeholder: f.placeholder ?? "", value: String(v[f.key] ?? ""), oninput: (e: Event) => { v[f.key] = (e.target as HTMLInputElement).value; update(); } }));
        })),
      h("label", {}, "추가 인자", h("input", { "data-arg": "1", class: "mono", placeholder: "corner_plan:=true", value: String(v.extra ?? ""), oninput: (e: Event) => { v.extra = (e.target as HTMLInputElement).value; update(); } })),
    );
  } else {
    fields = h("label", {}, p.kind === "launch" ? "인자 (key:=value ...)" : "인자 (--ros-args ...)",
      h("textarea", { "data-arg": "1", rows: 2, oninput: (e: Event) => { p.args = (e.target as HTMLTextAreaElement).value; update(); } }, p.args));
  }

  const toggle = h("label", { class: "toggle" },
    h("input", { type: "checkbox", checked: !!p.useDefaults, onchange: (e: Event) => { p.useDefaults = (e.target as HTMLInputElement).checked; update(); } }),
    "기본값으로 실행");

  box.replaceChildren(
    h("div", { class: "form-head" },
      h("span", { class: "strong" }, `${p.name} 시작`),
      h("span", { class: "row-inline" }, toggle,
        h("button", { class: "sm ghost", onclick: () => editPreset(p) }, "편집"),
        h("button", { class: "sm ghost", onclick: () => duplicatePreset(p) }, "복제"),
        h("button", { class: "sm ghost danger", onclick: () => deletePreset(p) }, "삭제"))),
    fields,
    preview,
    h("div", { class: "actions" },
      h("span", { class: "reason", id: "sfReason" }, gate.ok ? "" : gate.reason ?? ""),
      h("span", { class: "row-inline" },
        h("button", { id: "sfStartDefault", disabled: !gate.ok, title: "인자 없이 launch 파일 기본값으로 바로 시작", onclick: () => start(p, true) }, "기본값으로 바로 시작"),
        h("button", { id: "sfStart", class: "primary", disabled: !gate.ok, onclick: () => start(p, false) }, "시작"))),
  );
  for (const el of box.querySelectorAll<HTMLInputElement>("[data-arg]")) el.disabled = !!p.useDefaults;
}

async function start(p: Preset, defaults: boolean) {
  if (!profile) return;
  const foreign = status?.remote?.foreign ?? [];
  if (p.hardware.length && foreign.length &&
      !(await confirmBox("다른 실행이 있습니다", `앱 밖에서 실행 중인 ROS가 ${p.hardware.join("·")}를 쓰고 있을 수 있습니다:\n\n${foreign.join("\n")}\n\n그래도 시작할까요?`, "시작"))) return;
  await savePreset(p);
  // 시작 옵션 web_view: 웹 GUI 탭에 열 화면 (launch 인자가 아니므로 '기본값으로 시작'에도 적용)
  jl().web.setPath(p.form === "auto_drive" ? webViewPath(p.formValues ?? {}) : "");
  const r = await jl().session.start(profile.id, p.id, { useDefaults: defaults });
  if (!r.ok) alertBox("시작하지 못했습니다", r.error ?? "실패");
}

function presetEditor(p: Preset): Promise<Preset | null> {
  const name = h("input", { value: p.name }) as HTMLInputElement;
  const kind = h("select", {}, h("option", { value: "launch", selected: p.kind === "launch" }, "ros2 launch"), h("option", { value: "run", selected: p.kind === "run" }, "ros2 run")) as HTMLSelectElement;
  const pkg = h("input", { value: p.pkg, placeholder: "vehicle_bringup" }) as HTMLInputElement;
  const target = h("input", { value: p.target, placeholder: "auto_drive.launch.py / 실행 파일" }) as HTMLInputElement;
  const session = h("input", { value: p.session ?? "", placeholder: sessionName({ ...p, session: undefined }) }) as HTMLInputElement;
  const hw = (["OAK", "VESC"] as Hardware[]).map((x) => [x, h("input", { type: "checkbox", checked: p.hardware.includes(x) }) as HTMLInputElement] as const);
  const form = h("select", {}, h("option", { value: "generic", selected: p.form === "generic" }, "인자 직접 입력"), h("option", { value: "auto_drive", selected: p.form === "auto_drive" }, "자동 주행 전용 폼")) as HTMLSelectElement;
  return modal("프리셋", [
    h("label", {}, "이름", name),
    h("div", { class: "row-inline" }, h("label", { class: "narrow" }, "종류", kind), h("label", { class: "grow" }, "패키지", pkg)),
    h("label", {}, "launch 파일 / 실행 파일", target),
    h("label", {}, "tmux 세션 이름 (jl_로 시작, 비우면 자동)", session),
    h("label", {}, "폼", form),
    h("div", { class: "row-inline", style: "margin-top:10px" }, h("span", { class: "small muted" }, "쓰는 하드웨어 (동시 실행 막기)"), ...hw.map(([x, cb]) => h("label", { class: "toggle" }, cb, x))),
  ], [{ label: "취소", value: "no" }, { label: "저장", value: "yes", cls: "primary" }]).then((v) => {
    if (v !== "yes") return null;
    let s = session.value.trim();
    if (s && !s.startsWith("jl_")) s = `jl_${s}`;
    return {
      ...p, name: name.value.trim() || p.name, kind: kind.value as Preset["kind"], pkg: pkg.value.trim(), target: target.value.trim(),
      session: s || undefined, form: form.value as Preset["form"], hardware: hw.filter(([, cb]) => cb.checked).map(([x]) => x),
    };
  });
}

async function editPreset(p: Preset) {
  const np = await presetEditor(p);
  if (!np) return;
  await savePreset(np);
  renderPresets();
  renderStartForm();
}

async function duplicatePreset(p: Preset) {
  const copy: Preset = JSON.parse(JSON.stringify(p));
  copy.id = `${p.id}_${Date.now().toString(36)}`;
  copy.name = `${p.name} 복사본`;
  await savePreset(copy);
  selectedPreset = copy.id;
  renderPresets();
  renderStartForm();
}

async function deletePreset(p: Preset) {
  if (!profile || !(await confirmBox("프리셋 삭제", `"${p.name}" 프리셋을 삭제할까요?`, "삭제", true))) return;
  profile.presets = profile.presets.filter((x) => x.id !== p.id);
  profiles = await jl().profiles.save(profile);
  selectedPreset = profile.presets[0]?.id ?? "";
  renderPresets();
  renderStartForm();
}

async function addPreset() {
  const np = await presetEditor({ id: `custom_${Date.now().toString(36)}`, name: "새 프리셋", kind: "launch", pkg: "", target: "", args: "", hardware: [], form: "generic" });
  if (!np) return;
  await savePreset(np);
  selectedPreset = np.id;
  renderPresets();
  renderStartForm();
}

/* ---------------- 시작 ---------------- */

async function init() {
  setModalHooks({ open: () => setWebHidden(true), close: () => setWebHidden(false) });
  initTabs();
  profiles = await jl().profiles.list();
  fillLogin(profiles[0]);
  $("lgProfile").addEventListener("change", (e) => fillLogin(profiles.find((p) => p.id === (e.target as HTMLSelectElement).value)!));
  field("lgHost").addEventListener("input", () => checkTailscale());
  field("lgLanHost").addEventListener("input", () => checkTailscale());
  field("lgRoute").addEventListener("change", () => checkTailscale(0));
  field("lgPort").addEventListener("input", () => checkTailscale());
  $("loginForm").addEventListener("submit", onConnect);
  $("lgPickKey").addEventListener("click", async () => {
    const k = await jl().profiles.pickKey();
    if (k) field("lgKey").value = k;
  });
  $("lgNew").addEventListener("click", async () => {
    const cur = readLogin(profiles.find((p) => p.id === $<HTMLSelectElement>("lgProfile").value)!);
    const np: Profile = { ...cur, id: `p_${Date.now().toString(36)}`, name: `${cur.name} 복사본`, presets: JSON.parse(JSON.stringify(cur.presets)) };
    profiles = await jl().profiles.save(np);
    fillLogin(np);
  });
  $("lgDelete").addEventListener("click", async () => {
    const id = $<HTMLSelectElement>("lgProfile").value;
    if (!(await confirmBox("프로필 삭제", "이 프로필을 삭제할까요?", "삭제", true))) return;
    profiles = await jl().profiles.remove(id);
    fillLogin(profiles[0]);
  });
  $("tbDisconnect").addEventListener("click", disconnect);
  $("tbWeb").addEventListener("click", () => openWebTab());
  $("lgQuit").addEventListener("click", () => jl().quit());
  $("nxOff").addEventListener("click", () => setNomachine(false));
  $("nxOn").addEventListener("click", () => setNomachine(true));
  $("presetAdd").addEventListener("click", addPreset);

  jl().onStatus((s) => {
    status = s;
    if (profile && !$("main").classList.contains("hidden")) renderStatus();
  });
  jl().onSessionEnded((e) => {
    alertBox(`${e.name} 실행이 끝났습니다`, e.log.trim() ? `마지막 로그:\n\n${e.log}` : "로그를 찾지 못했습니다.", true);
  });
  jl().onHostKey(async (q) => {
    const ok = q.changed
      ? (await modal("호스트 키가 바뀌었습니다", [h("p", { class: "danger" }, `${q.host}의 키가 저장된 것과 다릅니다. 다른 기기이거나 젯슨을 다시 설치했을 수 있습니다. 접속하지 않습니다.`), h("p", { class: "mono" }, q.fingerprint), h("p", { class: "small muted" }, "젯슨을 다시 설치한 게 맞다면 known_hosts.json에서 이 호스트 줄을 지우고 다시 접속하세요.")], [{ label: "닫기", value: "no", cls: "primary" }])) === "yes"
      : await confirmBox("처음 접속하는 호스트", `${q.host}\n${q.fingerprint}\n\n이 지문이 맞으면 저장하고 접속합니다.`, "접속");
    jl().answerHostKey(q.id, ok);
  });
  setInterval(() => status && profile && !$("main").classList.contains("hidden") && renderStatusTimes(), 1000);
}

/** 실행 시간만 1초마다 갱신 */
function renderStatusTimes() {
  const sessions = status?.remote?.sessions ?? [];
  document.querySelectorAll("#sessions .sess").forEach((el, i) => {
    const x = sessions[i];
    const meta = el.querySelector(".meta");
    if (x && meta) meta.textContent = [x.hardware.join(" · ") || "하드웨어 없음", elapsed(x.created)].filter(Boolean).join(" · ");
  });
}

init();

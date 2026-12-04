// Controls local to this theme. The vehicle controls are bound by app.js.
let monitorView = 'drive';
function selectMonitorView(view, previewOn) {
  monitorView = view;
  for (const page of document.querySelectorAll('[data-page]')) {
    page.hidden = page.dataset.page !== (previewOn ? view : 'sensors');
  }
  for (const button of document.querySelectorAll('[data-view]')) {
    button.setAttribute('aria-pressed', String(button.dataset.view === view));
  }
}
for (const button of document.querySelectorAll('[data-view]')) {
  button.onclick = () => selectMonitorView(button.dataset.view, true);
}
document.getElementById('appearance').onclick = event => {
  const dark = document.documentElement.classList.toggle('night');
  event.currentTarget.setAttribute('aria-pressed', String(dark));
};

// 전체화면: 버튼 또는 F 키 (입력칸에 글을 쓰는 중에는 무시). Esc로도 빠져나온다.
const fullscreenButton = document.getElementById('fullscreen');
function toggleFullscreen() {
  if (document.fullscreenElement) document.exitFullscreen?.();
  else document.documentElement.requestFullscreen?.().catch(() => {});
}
fullscreenButton.onclick = toggleFullscreen;
document.addEventListener('keydown', event => {
  if ((event.key === 'f' || event.key === 'F') && !event.ctrlKey && !event.metaKey && !event.altKey &&
      !['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName)) toggleFullscreen();
});
document.addEventListener('fullscreenchange', () => {
  const on = Boolean(document.fullscreenElement);
  fullscreenButton.setAttribute('aria-pressed', String(on));
  fullscreenButton.textContent = on ? '⛶ 전체화면 끝' : '⛶ 전체화면';
});

// In preview mode requests are local and frames come from the repository fixture.
// Live mode continues through the original same-origin HTTP, SSE and MJPEG paths.
function createConsolePreview(query) {
  let mode = query.get('mode') === 'detect' ? 'detect' : 'drive';
  let state = query.get('state') || (mode === 'detect' ? 'MANUAL' : 'READY');
  let driveStart = 0;
  let forceIR = false;
  let resetting = false;
  let recording = null;
  let recordedLabel = '';
  let recordStart = 0;
  let registry = null;
  let loading = null;
  const overrides = new Map();
  const ok = (reason = '') => ({ ok:true, reason });
  const fail = reason => ({ ok:false, reason });
  const stopped = () => state === 'READY' || state === 'MANUAL';
  const idleState = () => mode === 'drive' ? 'READY' : 'MANUAL';
  async function parameters() {
    if (!loading) loading = fetch('demo/params.json').then(r => r.json()).then(data => {
      registry = data.params;
      return registry;
    }).catch(error => { loading = null; throw error; });
    return loading;
  }
  function download(filename, data, type) {
    const url = URL.createObjectURL(new Blob([data], { type }));
    const link = document.createElement('a');
    link.href = url;
    link.download = filename;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 30000);
    return ok(filename);
  }
  async function request(path, body = {}) {
    switch (path) {
      case '/api/view': return ok();
      case '/api/mode':
        if (!stopped()) return fail('정차 후 모드를 선택하세요');
        mode = body.mode; state = idleState(); return ok();
      case '/api/start':
        if (!stopped() || mode !== 'drive' || resetting) return fail('출발 조건을 확인하세요');
        state = 'DRIVING'; driveStart = performance.now(); return ok();
      case '/api/stop':
        state = 'STOPPING';
        setTimeout(() => { if (state === 'STOPPING') state = idleState(); }, 450);
        return ok();
      case '/api/refit':
        state = 'REFITTING'; setTimeout(() => { state = idleState(); }, 850); return ok();
      case '/api/camera/reset':
        if (!stopped()) return fail('정차 후 초기화하세요');
        state = 'INSPECTING'; resetting = true; setLink(false);
        setTimeout(() => { resetting = false; state = idleState(); setLink(true); }, 900);
        return ok();
      case '/api/tunnel/force-ir': forceIR = body.enabled; return ok();
      case '/api/record/start':
        if (recording) return fail('이미 녹화 중입니다');
        recording = []; recordStart = performance.now(); recordedLabel = body.label; return ok();
      case '/api/record/stop': {
        if (!recording) return fail('녹화 중인 세션이 없습니다');
        const result = download('preview-'+recordedLabel+'.json', JSON.stringify({ label:recordedLabel, frames:recording }), 'application/json');
        recording = null; return result;
      }
      case '/api/params': {
        const specs = await parameters();
        const changes = Object.entries(body.changes);
        for (const [name,value] of changes) {
          const p = specs.find(item => item.name === name);
          if (!p || !Number.isFinite(value) || value < p.min || value > p.max ||
              (p.options && !p.options.some(option => option.value === value))) return fail(name+' 값 범위 확인');
        }
        for (const [name,value] of changes) {
          specs.find(item => item.name === name).value = value;
          overrides.set(name,value);
        }
        return ok();
      }
      case '/api/params/save': {
        const specs = await parameters();
        const rows = specs.map(p => '    '+p.name+': '+(Number.isInteger(p.value) ? p.value.toFixed(1) : p.value));
        return download('preview_auto_drive.yaml', ['/**/auto_drive:', '  ros__parameters:', ...rows,''].join('\n'), 'text/yaml');
      }
      default: return fail('미리보기에서 지원하지 않는 요청');
    }
  }
  function frame(f) {
    f.mode = mode; f.state = state; f.drive_s = state === 'DRIVING' ? (performance.now()-driveStart)/1000 : 0;
    f.handover = query.get('handover') || (mode === 'detect' ? 'MANUAL' : 'AUTO');
    f.refit_supported = true; f.camera_reset_supported = true; f.camera_reset_allowed = stopped(); f.camera_reset_pending = resetting;
    f.tunnel.force_ir_change_allowed = !resetting; f.tunnel.force_ir = forceIR;
    if (forceIR) Object.assign(f.tunnel, {state:'INSIDE',source:'IR',ir_lane:'valid'});
    if (overrides.has('tunnel.validation_mode')) f.tunnel.validation_mode = Boolean(overrides.get('tunnel.validation_mode'));
    if (state !== 'DRIVING') Object.assign(f.vehicle, {speed:0,target:0,duty:0,brake:0,steer_deg:0});
    else if (overrides.has('drive.maximum_speed_mps')) {
      f.vehicle.target = Math.min(f.vehicle.target, overrides.get('drive.maximum_speed_mps'));
      f.vehicle.speed = Math.min(f.vehicle.speed, f.vehicle.target);
    }
    if (recording) recording.push({t:(performance.now()-recordStart)/1000,vehicle:f.vehicle,lane:f.lane,plan:f.plan,detections:f.detections});
    f.record = {active:!!recording,frames:recording?.length || 0,seconds:recording ? (performance.now()-recordStart)/1000 : 0};
    return f;
  }
  return { request, parameters, frame };
}

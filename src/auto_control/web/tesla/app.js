// 테슬라 프리뷰 (실시간): Jetson이 보내는 차선·계획 경로·장애물·차량·정지선·신호만 받아 3D 장면으로 그린다.
// 장면은 Autonomous_Drive_Viewer와 같은 모듈(recorded-drive.js)을 쓰고, 최근 몇 초의 프레임으로 매번 다시 만든다.
// 데모: index.html?demo=<url> 은 기록 형식 JSON(프레임 배열)을 실시간처럼 흘려 보낸다 (버튼은 동작하지 않음, &nolight=1 정지선만).
import * as THREE from './vendor/three.module.js';
import {offsetCenterline} from './data.js';
import {RoomEnvironment} from './vendor/environments/RoomEnvironment.js';
import {loadVehicle, VEHICLE_DISPLAY_SCALE} from './vehicle.js';
import {createRecordedDrive} from './recorded-drive.js';
import {createObstacleLayer} from './obstacles.js';
import {createTunnel} from './tunnel.js';
import {createTrafficLayer} from './traffic.js';
import {createConeAfterimage} from './cone-afterimage.js';

const $ = id => document.getElementById(id);
const query = new URLSearchParams(location.search);
const DEMO_URL = query.get('demo');

// ---------------------------------------------------------------- 표시 상수
const BUFFER_S = 6;              // 장면을 만드는 최근 프레임 구간
const REBUILD_S = .1;            // 장면을 다시 만드는 최소 간격 (한 번에 수십 ms)
const DISPLAY_DELAY_S = .2;      // 마지막 프레임보다 이만큼 늦게 그려 다시 만드는 사이도 보간
const SIGNAL_AHEAD_M = 2;        // 정지선 없이 신호만 보일 때 신호등을 둘 거리 (앞차축 기준, 경로 따라)
const SIGNAL_FORGET_S = 10;      // 신호·정지선을 이만큼 못 보면 신호등을 지운다
const SIGNAL_BLEND = .3;         // 정지선 위치가 갱신될 때 신호등이 따라가는 비율 (프레임당)
const VEHICLE_MATCH_M = .6;
const VEHICLE_MATCH_GAP_S = 1;
const VEHICLE_STEP_M = .08;       // 차량 방향을 갱신하는 최소 이동 거리
const VEHICLE_TURN_BLEND = .5;    // 이동 방향으로 돌아가는 비율 (갱신마다)
const DEFAULT_LANE_WIDTH_M = .7;
const EVENT_SHOW_MS = 2000;       // 이벤트 사진을 또렷하게 보여 주는 시간, 그 뒤 흐려지며 사라짐
const EVENT_FADE_MS = 800;
const READY_LABEL = {
  attitude_ok: '카메라 자세', lane_model_ready: '차선 모델', yolo_model_ready: 'YOLO 모델',
  vesc_connected: 'VESC', erpm_fresh: 'ERPM', lane_fresh: '차선 입력', client_alive: '브라우저',
  ir_model_ready: 'IR 차선 모델', handover_ready: '안전 전환', imu_calibrated: 'IMU 안정화 보정',
};
const STATE_LABEL = {BOOT:'시작 중', INSPECTING:'출발 전 점검', READY:'출발 대기', DRIVING:'자동 주행', STOPPING:'정지 중',
  MANUAL:'수동 (조이스틱)', REFITTING:'카메라 재측정'};

// ---------------------------------------------------------------- 3D 장면 (뷰어와 같음)
const viewport = $('viewport');
let sceneScale = 4;
const BASE_CHASE_HEIGHT = 11;
const VIEW_HEIGHT = BASE_CHASE_HEIGHT*1.4;
const VIEW_RISE = VIEW_HEIGHT-BASE_CHASE_HEIGHT;
const CHASE_VIEW = {height:VIEW_HEIGHT, distance:22+VIEW_RISE*.42, target:7.5+VIEW_RISE*.28, fov:41};
const scene = new THREE.Scene();
scene.background = new THREE.Color('#e5e7e9');
scene.fog = new THREE.Fog(scene.background, 30, 77);
const camera = new THREE.PerspectiveCamera(CHASE_VIEW.fov, 1, .1, 130);
let renderer;
try {
  renderer = new THREE.WebGLRenderer({antialias:true, alpha:false});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.25));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  viewport.appendChild(renderer.domElement);
} catch (error) {
  $('render-error').hidden = false;
  throw error;
}
const hemisphere = new THREE.HemisphereLight(0xffffff, 0x9299a3, .85);
scene.add(hemisphere);
const sun = new THREE.DirectionalLight(0xffffff, 2.1);
sun.position.set(0, 14, 8);
scene.add(sun);
const fill = new THREE.DirectionalLight(0xc6d9f5, .25);
fill.position.set(6, 4, 5);
scene.add(fill);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(220, 220), new THREE.MeshBasicMaterial({color:scene.background}));
floor.rotation.x = -Math.PI/2;
floor.position.y = -.025;
scene.add(floor);
const car = new THREE.Group();
const suspension = new THREE.Group();
car.add(suspension);
scene.add(car);

const shadowCanvas = document.createElement('canvas');
shadowCanvas.width = shadowCanvas.height = 128;
const shadowContext = shadowCanvas.getContext('2d');
const shadowGradient = shadowContext.createRadialGradient(64, 64, 10, 64, 64, 64);
shadowGradient.addColorStop(0, 'rgba(18,22,28,0.52)'); shadowGradient.addColorStop(.38, 'rgba(18,22,28,0.36)');
shadowGradient.addColorStop(.7, 'rgba(18,22,28,0.20)'); shadowGradient.addColorStop(1, 'rgba(18,22,28,0)');
shadowContext.fillStyle = shadowGradient;
shadowContext.fillRect(0, 0, 128, 128);
const contact = new THREE.Mesh(new THREE.PlaneGeometry(3.15, 5.8),
  new THREE.MeshBasicMaterial({map:new THREE.CanvasTexture(shadowCanvas), transparent:true, depthWrite:false}));
contact.rotation.x = -Math.PI/2;
contact.position.y = .004;
scene.add(contact);

const road = new THREE.Group();
scene.add(road);
const tunnel = createTunnel({scene, road, car, floor, contact, hemisphere, sun, fill});
let obstacleLayer;
let trafficLayer = null;
const LEAD_DETAIL = .85;
const LEAD_PAINT = 0x7d838a;
const carSize = new THREE.Vector3();
const SOFT_EDGES = [[0,0],[.06,.15],[.14,.6],[.25,1],[.75,1],[.86,.6],[.94,.15],[1,0]];
const SOLID_EDGES = [[0,1],[1,1]];
function ribbon(color, opacity=1, profile=SOFT_EDGES) {
  const material = new THREE.MeshBasicMaterial({color, vertexColors:true, transparent:true, opacity, side:THREE.DoubleSide, depthWrite:false});
  const mesh = new THREE.Mesh(new THREE.BufferGeometry(), material);
  mesh.userData.ribbonProfile = profile;
  mesh.frustumCulled = false;
  road.add(mesh);
  return mesh;
}
const MANUAL_LANE_COLOR = 0x176ccb;
const AUTO_LANE_COLOR = 0x949ba4;
const TUNNEL_LANE_COLOR = {manual:new THREE.Color(0x4f9dff), auto:new THREE.Color(0xc9d0d8)};
const laneColor = new THREE.Color();
const leftLane = ribbon(MANUAL_LANE_COLOR), rightLane = ribbon(MANUAL_LANE_COLOR);
const planGuide = ribbon(0x087bff, .96, SOLID_EDGES);
planGuide.visible = false;

function setRibbon(mesh, points, width, y=.015) {
  const left = offsetCenterline(points, -width/2), right = offsetCenterline(points, width/2);
  const vertices = [], indices = [], colors = [];
  const profile = mesh.userData.ribbonProfile;
  const columns = profile.length;
  mesh.visible = points.length>=2;
  points.forEach((point, i) => {
    const alpha = point.alpha ?? 1;
    profile.forEach(([u, edgeOpacity], j) => {
      const x = left[i].x+(right[i].x-left[i].x)*u;
      const z = left[i].z+(right[i].z-left[i].z)*u;
      vertices.push(-x*sceneScale, y, z*sceneScale);
      colors.push(1, 1, 1, alpha*edgeOpacity);
      if (i<points.length-1 && j<columns-1) {
        const a = i*columns+j;
        indices.push(a, a+1, a+columns, a+1, a+columns+1, a+columns);
      }
    });
  });
  const position = mesh.geometry.getAttribute('position');
  const color = mesh.geometry.getAttribute('color');
  if (position?.array.length===vertices.length && color?.array.length===colors.length) {
    position.array.set(vertices); position.needsUpdate = true;
    color.array.set(colors); color.needsUpdate = true;
  } else {
    mesh.geometry.dispose();
    mesh.geometry = new THREE.BufferGeometry();
    mesh.geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
    mesh.geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 4));
    mesh.geometry.setIndex(indices);
  }
}

let vehicleReady = false, renderDirty = true, autonomous = false;
let model, nativeSize;
let recordedMotion = null;
let updateWheels = () => {};
const motion = {roll:0, rollVelocity:0, pitch:0, pitchVelocity:0};
let rollTarget = 0, pitchTarget = 0;

function spring(value, velocity, target, frequency, damping, dt) {
  const acceleration = frequency**2*(target-value)-2*damping*frequency*velocity;
  velocity += acceleration*dt;
  return [value+velocity*dt, velocity];
}

function updateMotion(dt, snap=false) {
  const roadYaw = recordedMotion?.roadYaw ?? 0, yaw = recordedMotion?.bodyYaw ?? 0;
  car.rotation.y = yaw;
  road.rotation.y = roadYaw;
  car.position.set(0, 0, 0);
  contact.position.set(0, .004, 0);
  if (snap) {
    motion.roll = rollTarget; motion.rollVelocity = 0;
    motion.pitch = pitchTarget; motion.pitchVelocity = 0;
    tunnel.animate(0, true);
  } else {
    [motion.roll, motion.rollVelocity] = spring(motion.roll, motion.rollVelocity, rollTarget, 7.2, .76, dt);
    [motion.pitch, motion.pitchVelocity] = spring(motion.pitch, motion.pitchVelocity, pitchTarget, 6.4, .82, dt);
  }
  suspension.rotation.z = motion.roll;
  suspension.rotation.x = motion.pitch;
  contact.rotation.z = -yaw;
  const {height, distance, target} = CHASE_VIEW;
  camera.position.set(0, height, -distance);
  camera.lookAt(0, 0, target);
  renderDirty = true;
}

function drawLine(mesh, line, width, y, {visible=true, brightness=1, startFade=.22, endFade=.22}={}) {
  if (!visible || line.points.length<2 || line.opacity<=0) {
    mesh.visible = false;
    return;
  }
  let distance = 0;
  const points = line.points.map((point, index, all) => {
    if (index) distance += Math.hypot(point.x-all[index-1].x, point.z-all[index-1].z);
    return {...point, s:distance};
  });
  if (distance<.03) {
    mesh.visible = false;
    return;
  }
  const startDistance = Math.min(startFade, distance*.3);
  const endDistance = Math.min(endFade, distance*.45);
  const ease = value => {
    const t = THREE.MathUtils.clamp(value, 0, 1);
    return t*t*(3-2*t);
  };
  for (const point of points) {
    const startOpacity = startDistance>0 && points.length>2 ? ease(point.s/startDistance) : 1;
    const endOpacity = endDistance>0 && points.length>2 ? ease((distance-point.s)/endDistance) : 1;
    point.alpha = startOpacity*endOpacity*(point.strength ?? 1);
  }
  mesh.material.opacity = line.opacity*brightness;
  setRibbon(mesh, points, width, y);
}

// 계획 경로는 화면의 차체 중앙에서 시작해 차량 방향으로 이어 붙인다 (뷰어와 같음)
function planFromVehicleCenter(points) {
  if (points.length<2) return [];
  const joinDistance = nativeSize.z*model.scale.x/(2*sceneScale)+.055;
  const angle = recordedMotion.roadYaw-recordedMotion.bodyYaw;
  const forward = new THREE.Vector2(Math.sin(angle), Math.cos(angle));
  const join = points.findIndex(point => point.x*forward.x+point.z*forward.y>=joinDistance);
  const index = join<0 ? points.length-1 : join;
  const target = new THREE.Vector2(points[index].x, points[index].z);
  if (target.dot(forward)<.03) return [];
  const before = points[Math.max(0, index-1)], after = points[Math.min(points.length-1, index+1)];
  const tangent = new THREE.Vector2(after.x-before.x, after.z-before.z).normalize();
  const length = target.length();
  const curve = new THREE.CubicBezierCurve(
    new THREE.Vector2(0, 0), forward.multiplyScalar(Math.min(length*.4, .25)),
    target.clone().addScaledVector(tangent, -length*.3), target,
  );
  const lead = curve.getPoints(Math.max(8, Math.ceil(length/.035))).map(point => ({x:point.x, z:point.y}));
  return lead.concat(points.slice(index+1));
}

function paint(frame) {
  renderDirty = true;
  recordedMotion = frame.visualMotion;
  obstacleLayer.update(frame.obstacles, 0, sceneScale);
  trafficLayer?.update(frame, sceneScale, model, carSize.copy(nativeSize).multiplyScalar(model.scale.x));
  rollTarget = THREE.MathUtils.clamp(-frame.lateralAccelerationMps2*.018, -THREE.MathUtils.degToRad(.9), THREE.MathUtils.degToRad(.9));
  pitchTarget = THREE.MathUtils.clamp(-frame.accelerationMps2*.02, -THREE.MathUtils.degToRad(.35), THREE.MathUtils.degToRad(.35));
  updateWheels(frame.distanceM*sceneScale, recordedMotion.steeringDeg);
  autonomous = frame.autonomous;
  const lines = frame.boundaries;
  drawLine(leftLane, lines.left, .026, .015, {endFade:.38});
  drawLine(rightLane, lines.right, .026, .015, {endFade:.38});
  drawLine(planGuide, {...frame.planPreview, points:autonomous ? planFromVehicleCenter(frame.planPreview.points) : []},
    .22, .021, {brightness:.96, startFade:0, endFade:.36});
  tunnel.setLevel(frame.tunnelLevel ?? 0);
  tunnel.setGeometry(frame.tunnelView, sceneScale);
  laneColor.setHex(autonomous ? AUTO_LANE_COLOR : MANUAL_LANE_COLOR).lerp(TUNNEL_LANE_COLOR[autonomous ? 'auto' : 'manual'], tunnel.level);
  leftLane.material.color.copy(laneColor);
  rightLane.material.color.copy(laneColor);
  $('speed').textContent = Math.round(frame.speedMps*3.6);
  $('steering-wheel').style.transform = `rotate(${recordedMotion.steeringDeg*2}deg)`;
  $('maneuver').textContent = frame.maneuver;
}

function resize() {
  renderDirty = true;
  const width = viewport.clientWidth, height = viewport.clientHeight;
  if (!width || !height) return;
  renderer.setSize(width, height, false);
  camera.aspect = width/height;
  camera.updateProjectionMatrix();
  updateMotion(0, true);
}
new ResizeObserver(resize).observe(viewport);

// ---------------------------------------------------------------- 텔레메트리 → 기록 형식 프레임
// 기록 형식: [t, x, y, yaw, speed, yawRate, state, mode, left, right, center, plan, cones(odom), vehicles, signals, 터널 안]
const geometry = {wheelbase:.33, vehicle_length:.5, vehicle_width:.3, rear_overhang:.12, cone_size:.13};
const frontM = () => geometry.vehicle_length-geometry.rear_overhang-geometry.wheelbase;   // 앞차축 → 앞범퍼
let rows = [];
let drive = null, driveBase = 0, rebuild = false, lastError = null;
let clockOffset = null, shownTime = -Infinity;
const vehicleIds = {next:1, last:[]};
let signalAnchor = null, signalId = 0;
const coneAfterimage = createConeAfterimage();   // 콘이 몇 프레임 안 보여도 깜빡이지 않게

function toWorld(pose) {
  const cos = Math.cos(pose.yaw), sin = Math.sin(pose.yaw);
  return ([forward, left]) => [pose.x+cos*forward-sin*left, pose.y+sin*forward+cos*left];
}

// 앞차축에서 경로를 따라 distance만큼 간 점과 그 방향 (차량 좌표). 경로가 짧으면 마지막 방향으로 연장
function alongPath(path, distance) {
  const points = [[0, 0], ...(path ?? []).filter(([x]) => x>0)];
  let travelled = 0;
  for (let i = 1; i<points.length; i++) {
    const [ax, ay] = points[i-1], [bx, by] = points[i];
    const step = Math.hypot(bx-ax, by-ay);
    if (step<1e-6) continue;
    if (travelled+step>=distance || i===points.length-1) {
      const u = (distance-travelled)/step;
      return {x:ax+(bx-ax)*u, y:ay+(by-ay)*u, heading:Math.atan2(by-ay, bx-ax)};
    }
    travelled += step;
  }
  return {x:distance, y:0, heading:0};
}

function nearestOnLine(line, x, y) {
  let best = null;
  for (const point of line ?? []) {
    const d = Math.hypot(point[0]-x, point[1]-y);
    if (!best || d<best.d) best = {d, point};
  }
  return best;
}

function laneWidthAt(f, x, y) {
  const left = nearestOnLine(f.left, x, y), right = nearestOnLine(f.right, x, y);
  if (!left || !right || left.d>.8 || right.d>.8) return DEFAULT_LANE_WIDTH_M;
  const width = Math.hypot(left.point[0]-right.point[0], left.point[1]-right.point[1]);
  return width>.3 && width<1.6 ? width : DEFAULT_LANE_WIDTH_M;
}

// 차량 방향은 보내지 않는다: 처음에는 가까운 차선 경로 방향, 움직이기 시작하면 그 차가 실제로 움직인 방향
// (선행차가 도로를 벗어나면 벗어나는 쪽으로 차체·바퀴가 돈다). 경로에서 멀면 null
function headingNear(path, x, y) {
  const points = path ?? [];
  let best = null;
  for (let i = 1; i<points.length; i++) {
    const [ax, ay] = points[i-1], [bx, by] = points[i];
    const d = Math.hypot((ax+bx)/2-x, (ay+by)/2-y);
    if (!best || d<best.d) best = {d, heading:Math.atan2(by-ay, bx-ax)};
  }
  return best && best.d<.8 ? best.heading : null;
}

const angleDelta = (from, to) => Math.atan2(Math.sin(to-from), Math.cos(to-from));

function vehiclesOf(f, pose, world) {
  const out = [], tracks = [];
  const previous = vehicleIds.last.filter(entry => f.t-entry.t<=VEHICLE_MATCH_GAP_S);
  for (const [x, y] of f.vehicles ?? []) {
    const [wx, wy] = world([x, y]);
    let match = null, best = VEHICLE_MATCH_M;
    for (const entry of previous) {
      const d = Math.hypot(entry.x-wx, entry.y-wy);
      if (d<best && !tracks.some(track => track.id===entry.id)) { best = d; match = entry; }
    }
    const roadHeading = headingNear(f.path, x, y);
    const track = match ? {...match} : {id:vehicleIds.next++, ax:wx, ay:wy,
      yaw:pose.yaw+(roadHeading ?? 0)};
    // 검출 잡음에 흔들리지 않게 VEHICLE_STEP_M 넘게 움직였을 때만 그 이동 방향으로 돌린다 (뒤로 간 것은 무시)
    const dx = wx-track.ax, dy = wy-track.ay;
    if (Math.hypot(dx, dy)>=VEHICLE_STEP_M) {
      const moved = Math.atan2(dy, dx);
      if (Math.abs(angleDelta(track.yaw, moved))<Math.PI/2) track.yaw += angleDelta(track.yaw, moved)*VEHICLE_TURN_BLEND;
      track.ax = wx;
      track.ay = wy;
    } else if (!match && roadHeading===null) {
      track.yaw = pose.yaw;
    }
    Object.assign(track, {x:wx, y:wy, t:f.t});
    tracks.push(track);
    out.push([track.id, wx, wy, track.yaw]);
  }
  vehicleIds.last = [...tracks, ...previous.filter(entry => !tracks.some(track => track.id===entry.id))];
  return out;
}

// 신호등 위치는 차량이 판별하지 않는다: 정지선이 있으면 정지선 오른쪽 끝, 신호만 보이면 경로를 따라 SIGNAL_AHEAD_M 앞.
// 신호등 기둥은 신호(빨강·초록)를 실제로 봤을 때만 세운다: 정지선만 있으면 정지선만 그린다
function signalsOf(f, pose, world) {
  const traffic = f.traffic ?? {};
  const line = Number.isFinite(traffic.line_m) ? traffic.line_m : null;
  if (line!==null || traffic.light_seen) {
    const place = line!==null || !signalAnchor;
    if (place) {
      const at = alongPath(f.path, line!==null ? line+frontM() : SIGNAL_AHEAD_M);
      const [x, y] = world([at.x, at.y]);
      const anchor = {x, y, yaw:pose.yaw+at.heading, width:laneWidthAt(f, at.x, at.y)};
      if (!signalAnchor) {
        signalId++;
        signalAnchor = anchor;
      } else if (line!==null) {
        for (const key of ['x', 'y', 'width']) signalAnchor[key] += (anchor[key]-signalAnchor[key])*SIGNAL_BLEND;
        signalAnchor.yaw += Math.atan2(Math.sin(anchor.yaw-signalAnchor.yaw), Math.cos(anchor.yaw-signalAnchor.yaw))*SIGNAL_BLEND;
      }
    }
    signalAnchor.seen = f.t;
    if (traffic.light_seen) signalAnchor.lightSeen = f.t;
  }
  if (signalAnchor && f.t-signalAnchor.seen>SIGNAL_FORGET_S) signalAnchor = null;
  if (!signalAnchor) return [];
  const {x, y, yaw, width, lightSeen} = signalAnchor;
  const light = lightSeen!==undefined && f.t-lightSeen<=SIGNAL_FORGET_S;
  return [[signalId, x, y, yaw, traffic.signal ?? 'none', width, light]];
}

function rowOf(f) {
  if (!f.tesla || !Array.isArray(f.pose)) return null;
  const [x, y, yaw] = f.pose;
  const pose = {x, y, yaw};
  const world = toWorld(pose);
  const center = f.path ?? [];
  // 중앙선 추종이면 계획 경로를 따로 보내지 않는다: 중앙선이 곧 계획
  const plan = f.plan?.length>=2 ? f.plan : center;
  return [f.t, x, y, yaw, f.speed ?? 0, f.yaw_rate ?? 0, f.state ?? '', f.plan_mode ?? '',
    f.left ?? [], f.right ?? [], center, plan, coneAfterimage.update((f.cones ?? []).map(world), f.t),
    vehiclesOf(f, pose, world), signalsOf(f, pose, world), f.tunnel?.source==='IR'];
}

function onFrame(f) {
  renderStatus(f);
  if (f.event) onEvent(f.event);
  const row = rowOf(f);
  if (!row) return;
  const last = rows.at(-1);
  if (last && row[0]<=last[0]) {
    if (last[0]-row[0]>1) resetScene();   // 노드가 다시 시작됨
    else return;
  }
  const arrival = performance.now()/1000;
  const offset = row[0]-arrival;
  clockOffset = clockOffset===null || Math.abs(offset-clockOffset)>1 ? offset : clockOffset+(offset-clockOffset)*.05;
  rows.push(row);
  while (rows.length>2 && row[0]-rows[0][0]>BUFFER_S) rows.shift();
  rebuild = true;
}

function resetScene() {
  rows = [];
  drive = null;
  shownTime = -Infinity;
  clockOffset = null;
  signalAnchor = null;
  vehicleIds.last = [];
  coneAfterimage.reset();
}

function rebuildDrive() {
  rebuild = false;
  if (rows.length<2) return;
  driveBase = rows[0][0];
  try {
    drive = createRecordedDrive({geometry, rawGeometry:true, live:true,
      frames:rows.map(row => [row[0]-driveBase, ...row.slice(1)])});
  } catch (error) {
    lastError = error;
    console.warn(error);
    return;
  }
  lastError = null;
  if (sceneScale!==drive.scale) applyScale();
}

function applyScale() {
  sceneScale = drive?.scale ?? 4;
  const modelScale = VEHICLE_DISPLAY_SCALE*(drive?.vehicleWidthM ?? .3)*sceneScale/nativeSize.x;
  model.scale.setScalar(modelScale);
  contact.scale.setScalar(modelScale);
  obstacleLayer.setHeight(drive?.coneHeight ?? nativeSize.y*.5);
}

// ---------------------------------------------------------------- 서버 통신 (기존 웹 GUI와 같은 API)
let latest = null, connected = false;
let cameraResetRequest = false, cameraResetReconnect = false, cameraResetPending = false;
let clientId = '';
try { clientId = localStorage.getItem('cdt_client_tesla') || ''; } catch (e) { /* 저장소 없음 */ }
if (!clientId) {
  clientId = 'tesla-'+Math.random().toString(36).slice(2, 10);
  try { localStorage.setItem('cdt_client_tesla', clientId); } catch (e) { /* 저장소 없음 */ }
}
const VIEW = {tesla:true, lite:false, preview:false, bev:false, camera:false};

async function post(path, body) {
  if (DEMO_URL) return {ok:false, reason:'데모에서는 동작하지 않습니다'};
  if (path==='/api/view') body = {client:clientId, ...body};
  try {
    const response = await fetch(path, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body || {})});
    return await response.json();
  } catch (error) {
    return {ok:false, reason:'요청 실패: '+error.message};
  }
}

function setLink(ok) {
  if (!ok && cameraResetRequest) cameraResetReconnect = true;
  if (ok && cameraResetReconnect) {
    cameraResetRequest = cameraResetReconnect = cameraResetPending = false;
    $('cameraResetStatus').textContent = '카메라 시작 보정 중';
    post('/api/view', VIEW);
  }
  connected = ok;
  const link = $('link');
  link.textContent = ok ? (DEMO_URL ? '데모 재생' : '연결됨') : '연결 끊김';
  link.className = 'pill '+(ok ? 'ok' : 'bad');
  if (!ok) syncButtons();
}

function connect() {
  post('/api/view', VIEW);
  const events = new EventSource('/api/events?tesla=1');
  events.onmessage = event => {
    if (!connected) setLink(true);
    onFrame(JSON.parse(event.data));
  };
  events.addEventListener('shot', event => onShot(JSON.parse(event.data)));
  events.onerror = () => setLink(false);
  events.onopen = () => post('/api/view', VIEW);   // 노드가 다시 시작돼도 보기 설정을 다시 알림
  setInterval(() => post('/api/heartbeat', {client:clientId}), 200);
}

const stopped = f => ['READY', 'MANUAL'].includes(f?.state);
const allReady = f => Object.values(f?.readiness ?? {}).every(Boolean);

function syncButtons() {
  const f = latest;
  const live = connected && f;
  $('btnStart').disabled = !live || cameraResetRequest || f.camera_reset_pending || f.inspection?.models?.[1]?.status==='LOADING' ||
    !(f.mode==='drive' && stopped(f) && allReady(f));
  $('btnStop').disabled = !live || !['DRIVING', 'STOPPING'].includes(f.state);
  $('btnRefit').disabled = !live || !['READY', 'MANUAL', 'DRIVING'].includes(f.state);
  $('btnCameraReset').disabled = !live || !f.camera_reset_supported || !f.camera_reset_allowed || cameraResetRequest || f.camera_reset_pending;
  $('btnCameraReset').title = live && !f.camera_reset_supported ? '이 실행에서는 카메라 초기화를 쓸 수 없습니다' : '';
  document.querySelectorAll('#modeSeg button').forEach(button => {
    button.classList.toggle('on', button.dataset.mode===f?.mode);
    button.disabled = !live || !stopped(f);
  });
}

function renderStatus(f) {
  latest = f;
  syncButtons();
  $('stateLabel').textContent = STATE_LABEL[f.state] ?? f.state ?? '—';
  if (f.state==='DRIVING' || f.state==='STOPPING') $('reason').textContent = '';
  else if (f.reason && !$('reason').dataset.local) $('reason').textContent = f.reason;
  const joy = $('joyChip');
  joy.textContent = f.joystick ? '조이스틱 연결' : '조이스틱 없음';
  joy.className = 'pill '+(f.joystick ? 'ok' : '');
  const readiness = Object.entries(f.readiness ?? {});
  const missing = readiness.filter(([, ok]) => !ok).map(([key]) => READY_LABEL[key] ?? key);
  const ready = $('readyChip');
  ready.textContent = missing.length ? `점검 대기: ${missing.join(', ')}` : '출발 점검 통과';
  ready.className = 'pill '+(missing.length ? 'bad' : 'ok');
  if (cameraResetRequest && cameraResetPending && !f.camera_reset_pending) {
    cameraResetRequest = false;
    $('cameraResetStatus').textContent = '카메라 초기화 취소됨';
  }
  cameraResetPending = Boolean(f.camera_reset_pending);
  if (f.inspection?.attitude?.status==='PASS' && $('cameraResetStatus').textContent==='카메라 시작 보정 중') {
    $('cameraResetStatus').textContent = '카메라 시작 보정 완료';
  }
  if (!$('settingsTab').hidden) renderSettings(f);
}

function renderSettings(f) {
  $('checks').innerHTML = Object.entries(f.readiness ?? {})
    .map(([key, ok]) => `<span class="chip ${ok ? 'ok' : ''}">${READY_LABEL[key] ?? key}</span>`).join('');
  const inspection = f.inspection ?? {};
  const attitude = inspection.attitude ?? {status:'WAITING', message:''};
  const row = (name, status, detail) => `<div><span>${name}</span><b class="${status}">${status}</b><span>${detail ?? ''}</span></div>`;
  $('models').innerHTML =
    row('카메라 자세', attitude.status, attitude.status==='PASS'
      ? `높이 ${attitude.height_m.toFixed(3)} m · roll ${attitude.roll_deg.toFixed(1)}° · pitch ${attitude.pitch_down_deg.toFixed(1)}°`
      : attitude.message) +
    (inspection.imu ? row('IMU 안정화 보정', inspection.imu.status==='PASS' ? 'PASS' : 'LOADING', inspection.imu.message) : '') +
    (inspection.models ?? []).map(model => row(model.name, model.status, model.status==='READY'
      ? (model.stage && model.stage!=='ready' ? model.stage : model.elapsed_s.toFixed(1)+' s')
      : `${model.stage} · ${model.elapsed_s.toFixed(0)} s`)).join('');
  const traffic = f.traffic ?? {};
  $('kv').innerHTML = [
    ['상태', STATE_LABEL[f.state] ?? f.state], ['모드', f.mode==='drive' ? '자동 주행' : f.mode==='detect' ? '검출 테스트' : f.mode],
    ['조이스틱', f.joystick ? '연결' : '없음'], ['전환', f.handover ?? '-'],
    ['신호등', traffic.enabled ? ({red:'빨강', green:'초록'}[traffic.signal] ?? '없음') : '꺼짐'],
    ['차선 입력', f.tunnel?.source ?? '-'],
  ].map(([key, value]) => `<span>${key} <b>${value}</b></span>`).join('');
}

// 이벤트 사진: 새 이벤트면 바로 덮어쓰고, 2초 뒤 흐려지며 사라진다.
// 보통은 노드가 SSE "shot" 메시지로 사진(base64 JPEG)을 이벤트와 함께 먼저 보내 요청 왕복 없이 바로 그린다.
// 그 메시지를 못 받았으면(데모 포함) 텔레메트리의 이벤트 표시를 보고 /api/snapshot 에서 받아, 온 사진부터 띄운다.
// 페이지를 연 시점에 이미 지난 이벤트(2초 넘음)는 보여 주지 않는다
let eventId = null, shownId = null, eventTimers = [];
function snapshotUrl(name, id) {
  return DEMO_URL ? `../demo/camera.jpg?id=${id}` : `/api/snapshot/${name}.jpg?id=${id}`;
}
// id 이벤트의 사진 한 장(name = rgb | ir)을 띄운다. 새 이벤트면 이전 사진을 지우고 2초 타이머를 다시 건다
function showPhoto(id, label, name, src) {
  const shot = $('eventShot');
  if (shownId!==id) {
    shownId = id;
    for (const timer of eventTimers) clearTimeout(timer);
    shot.classList.remove('fading');
    $('eventLabel').textContent = label;
    $('eventRgb').hidden = $('eventIr').hidden = true;
    eventTimers = [
      setTimeout(() => shot.classList.add('fading'), EVENT_SHOW_MS),
      setTimeout(() => { shot.hidden = true; shot.classList.remove('fading'); }, EVENT_SHOW_MS+EVENT_FADE_MS),
    ];
  }
  const img = $(name==='rgb' ? 'eventRgb' : 'eventIr');
  img.src = src;
  img.hidden = false;
  shot.hidden = false;
}
function onShot(shot) {
  if (eventId!==null && shot.id<=eventId) return;
  eventId = shot.id;   // 뒤따르는 텔레메트리의 같은 이벤트는 무시
  for (const name of ['rgb', 'ir']) if (shot[name]) showPhoto(shot.id, shot.label, name, 'data:image/jpeg;base64,'+shot[name]);
}
function onEvent(event) {
  if (event.id===eventId) return;
  const first = eventId===null;
  eventId = event.id;
  if (first && event.age_s>EVENT_SHOW_MS/1000) return;
  const id = event.id;
  for (const name of ['rgb', 'ir']) {
    if (!event[name]) continue;   // 없는 사진은 받지 않는다
    const next = new Image();
    next.onload = () => { if (eventId===id) showPhoto(id, event.label, name, next.src); };
    next.src = snapshotUrl(name, id);
  }
}

function showReason(text) {
  $('reason').textContent = text;
  $('reason').dataset.local = text ? '1' : '';
  if (text) setTimeout(() => { if ($('reason').textContent===text) showReason(''); }, 4000);
}

function bind() {
  $('btnStart').addEventListener('click', async () => {
    const reply = await post('/api/start');
    showReason(reply.ok ? '' : reply.reason);
  });
  $('btnStop').addEventListener('click', () => post('/api/stop'));
  $('btnRefit').addEventListener('click', async () => {
    if (!confirm('Refit: 주행 중이면 먼저 멈춘 뒤, 카메라 높이·기울기를 다시 측정하고 콘·차량 기억을 모두 지웁니다.\n평평한 바닥에 세우고 몇 초간 움직이지 마세요.')) return;
    const reply = await post('/api/refit');
    showReason(reply.ok ? '' : reply.reason);
  });
  $('btnCameraReset').addEventListener('click', async () => {
    if (cameraResetRequest) return;
    cameraResetRequest = true;
    syncButtons();
    $('cameraResetStatus').textContent = '카메라 재시작 요청 중';
    const reply = await post('/api/camera/reset');
    if (!cameraResetReconnect && cameraResetRequest) {
      if (!reply.ok) cameraResetRequest = false;
      $('cameraResetStatus').textContent = reply.ok ? '카메라 재시작 중' : reply.reason;
      syncButtons();
    }
  });
  document.querySelectorAll('#modeSeg button').forEach(button => button.addEventListener('click', async () => {
    const reply = await post('/api/mode', {mode:button.dataset.mode});
    if (!reply.ok) showReason(reply.reason);
  }));
  // 전체화면: 버튼 또는 F 키 (Esc로 나감). Electron 런처에서는 창 전체로 커진다
  const toggleFullscreen = () => {
    if (document.fullscreenElement) document.exitFullscreen?.();
    else document.documentElement.requestFullscreen?.().catch(error => showReason('전체화면을 쓸 수 없습니다: '+error.message));
  };
  $('btnFullscreen').addEventListener('click', toggleFullscreen);
  document.addEventListener('keydown', event => {
    if ((event.key==='f' || event.key==='F') && !event.metaKey && !event.ctrlKey && !event.altKey &&
      !['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName)) toggleFullscreen();
  });
  document.addEventListener('fullscreenchange', () => {
    const on = Boolean(document.fullscreenElement);
    $('btnFullscreen').setAttribute('aria-pressed', String(on));
    $('btnFullscreen').textContent = on ? '⛶ 전체화면 끝' : '⛶ 전체화면';
  });
  const tabs = {tabDrive:'driveTab', tabSettings:'settingsTab'};
  for (const [tab, panel] of Object.entries(tabs)) {
    $(tab).addEventListener('click', () => {
      for (const [other, otherPanel] of Object.entries(tabs)) {
        $(other).setAttribute('aria-selected', String(other===tab));
        if (otherPanel==='settingsTab') $(otherPanel).hidden = other!==tab;
      }
      if (tab==='tabSettings' && latest) renderSettings(latest);
      renderDirty = true;
    });
  }
}

// 데모: 기록 형식 JSON을 텔레메트리처럼 흘려 보낸다 (차선 좌표는 기록의 차량 좌표 그대로). &nolight=1: 신호 없이 정지선만
async function runDemo(url) {
  const noLight = query.has('nolight');
  const data = await (await fetch(url, {cache:'no-store'})).json();
  Object.assign(geometry, data.geometry ?? {});
  const frames = data.frames;
  const start = performance.now()/1000;
  const duration = frames.at(-1)[0];
  let index = 0, lap = 0;
  // 데모 이벤트: 앞차 검출 → 앞차 이탈 → 빨간불 정지 (사진은 기존 웹 GUI 데모 컬러 영상만, IR 없음)
  let demoEvent = 0, demoState = {};
  const emit = label => ({id:++demoEvent, label, age_s:0, rgb:true, ir:false});
  setLink(true);
  setInterval(() => {
    const now = performance.now()/1000-start-lap*(duration+1);
    if (now>duration+1) { lap++; index = 0; demoState = {}; resetScene(); return; }
    while (index<frames.length && frames[index][0]<=now) {
      const [t, x, y, yaw, speed, yawRate, state, mode, left, right, center, plan, , vehicles = [], signals = []] = frames[index];
      const cos = Math.cos(yaw), sin = Math.sin(yaw);
      const local = ([wx, wy]) => [(wx-x)*cos+(wy-y)*sin, -(wx-x)*sin+(wy-y)*cos];
      const ahead = signals.map(([, sx, sy]) => local([sx, sy])[0]-frontM()).find(m => m>-1);
      let event;
      if (!demoState.lead && vehicles.length) { demoState.lead = true; event = emit('LEAD VEHICLE'); }
      else if (demoState.lead && !demoState.left && !vehicles.length) { demoState.left = true; event = emit('LEAD VEHICLE LEFT'); }
      else if (!demoState.red && signals.length && state==='STOPPING' && speed<.01) { demoState.red = true; event = emit('RED LIGHT STOP'); }
      onFrame({tesla:true, t:t+lap*(duration+1), pose:[x, y, yaw], speed, yaw_rate:yawRate, state, plan_mode:mode, mode:'drive',
        left, right, path:center, plan, cones:[], vehicles:vehicles.map(([, vx, vy]) => [...local([vx, vy]), .5, .3]),
        traffic:{enabled:true, signal:noLight ? 'none' : signals[0]?.[4] ?? 'none', light_seen:!noLight && signals.length>0, ...(ahead!==undefined && {line_m:ahead})},
        readiness:{attitude_ok:true, lane_model_ready:true}, joystick:true, ...(event && {event}), inspection:{attitude:{status:'PASS', height_m:.2, roll_deg:0, pitch_down_deg:20}, models:[]}});
      index += 2;   // 60 Hz 기록 → 30 Hz 텔레메트리
    }
  }, 33);
}

// ---------------------------------------------------------------- 시작
async function initialize() {
  obstacleLayer = createObstacleLayer(road, sceneScale);
  const studio = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(studio, .04).texture;
  scene.environmentIntensity = .72;
  studio.dispose();
  pmrem.dispose();
  model = await loadVehicle();
  nativeSize = new THREE.Box3().setFromObject(model, true).getSize(new THREE.Vector3());
  applyScale();
  suspension.add(model);
  tunnel.attachVehicle(model);
  try {
    trafficLayer = await createTrafficLayer(road, () => loadVehicle({detail:LEAD_DETAIL, paint:LEAD_PAINT}));
  } catch (error) {
    console.warn(error);
  }
  updateWheels = (distance, steering) => model.userData.updateWheels(distance/model.scale.x, steering);
  vehicleReady = true;
  resize();
}

async function loadGeometry() {
  try {
    const {params} = await (await fetch('/api/params', {cache:'no-store'})).json();
    const value = name => params.find(param => param.name===name)?.value;
    for (const [key, name] of [['vehicle_length', 'plan.vehicle_length_m'], ['vehicle_width', 'plan.vehicle_width_m'],
      ['rear_overhang', 'plan.vehicle_rear_overhang_m'], ['cone_size', 'object.cone_size_m']]) {
      if (Number.isFinite(value(name))) geometry[key] = value(name);
    }
  } catch (error) {
    console.warn('차량 치수를 읽지 못해 기본값을 씁니다', error);
  }
}

let previousNow = null, lastRebuild = -Infinity;
function animate(now) {
  requestAnimationFrame(animate);
  const dt = previousNow===null ? 0 : Math.min(.05, (now-previousNow)/1000);
  previousNow = now;
  if (vehicleReady && rebuild && now-lastRebuild>=REBUILD_S*1000) {
    lastRebuild = now;
    rebuildDrive();
  }
  if (vehicleReady && drive && clockOffset!==null && !document.hidden) {
    const latestTime = driveBase+drive.duration;
    let target = Math.min(latestTime, now/1000+clockOffset-DISPLAY_DELAY_S);
    target = Math.max(target, shownTime, driveBase);
    shownTime = target;
    paint(drive.frameAt(target-driveBase));
    updateMotion(dt);
    if (tunnel.animate(dt)) renderDirty = true;
  }
  if (renderDirty && $('settingsTab').hidden) {
    renderer.render(scene, camera);
    renderDirty = false;
  }
}

// 개발자 도구에서 상태 확인용
window.teslaPreview = () => ({rows:rows.length, drive:Boolean(drive), error:lastError && String(lastError.stack), clockOffset, shownTime, driveBase, latest});
bind();
syncButtons();
initialize().then(async () => {
  if (DEMO_URL) return runDemo(DEMO_URL);
  await loadGeometry();
  connect();
}).catch(error => {
  console.error(error);
  $('render-error').textContent = '주행 장면을 불러오지 못했습니다. 페이지를 새로 고쳐 주세요.';
  $('render-error').hidden = false;
});
requestAnimationFrame(animate);

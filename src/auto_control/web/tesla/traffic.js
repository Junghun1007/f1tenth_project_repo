import * as THREE from './vendor/three.module.js';

// Other vehicles and traffic lights in the road frame.
const MAX_VEHICLES = 2;
const MAX_SIGNALS = 2;
// Traffic light, in metres of the recorded track: a short post on the right of the road, red above green.
const STOP_LINE_DEPTH_M = .06;
const POST_HEIGHT_M = .3;
const POST_SIDE_M = .1;             // the post stands this far outside the lane edge
const HEAD_HEIGHT_M = .12;
const LAMP_RADIUS_M = .02;
const LAMP_STEP_M = .028;
const LAMPS = [{state:'red', color:0xff3b30, y:LAMP_STEP_M}, {state:'green', color:0x22d46b, y:-LAMP_STEP_M}];
// Vehicle body roll and pitch, as for the car.
const ROLL_GAIN = .018, ROLL_LIMIT = THREE.MathUtils.degToRad(.9);
const PITCH_GAIN = .02, PITCH_LIMIT = THREE.MathUtils.degToRad(.35);

function radialTexture(stops) {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 64;
  const context = canvas.getContext('2d');
  const gradient = context.createRadialGradient(32, 32, 0, 32, 32, 32);
  for (const [offset, color] of stops) gradient.addColorStop(offset, color);
  context.fillStyle = gradient;
  context.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(canvas);
}

// Remember each material's own opacity and transparency, so fading in and out restores them.
function prepareFade(object) {
  object.traverse(child => {
    if (!child.material) return;
    child.userData.baseOpacity ??= child.material.opacity;
    child.userData.alwaysTransparent ??= child.material.transparent;
  });
}

function fade(object, opacity) {
  object.traverse(child => {
    if (!child.material) return;
    child.material.opacity = child.userData.baseOpacity*opacity;
    child.material.transparent = child.userData.alwaysTransparent || opacity<.999;
    child.material.depthWrite = !child.userData.alwaysTransparent;
  });
}

function trafficLight(glow) {
  const group = new THREE.Group();
  // Built for a lane 1 m wide: the stop line is stretched and the post moved to the recorded width.
  const line = new THREE.Mesh(new THREE.PlaneGeometry(1, STOP_LINE_DEPTH_M).rotateX(-Math.PI/2),
    new THREE.MeshBasicMaterial({color:0xf4f6f8, side:THREE.DoubleSide, transparent:true, opacity:.95, depthWrite:false}));
  line.position.y = .02;
  line.renderOrder = 1;
  const post = new THREE.Group();
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(.01, .012, POST_HEIGHT_M, 10),
    new THREE.MeshStandardMaterial({color:0xb7bcc2, roughness:.7, metalness:.1}));
  pole.position.y = POST_HEIGHT_M/2;
  const head = new THREE.Group();
  head.add(new THREE.Mesh(new THREE.BoxGeometry(.05, HEAD_HEIGHT_M, .04),
    new THREE.MeshStandardMaterial({color:0x4d535a, roughness:.6})));
  // The lamps face the approaching car, which drives toward +z.
  const lamps = LAMPS.map(lamp => {
    const disc = new THREE.Mesh(new THREE.CircleGeometry(LAMP_RADIUS_M, 20).rotateY(Math.PI),
      new THREE.MeshBasicMaterial({color:lamp.color, toneMapped:false}));
    disc.position.set(0, lamp.y, -.021);
    const halo = new THREE.Sprite(new THREE.SpriteMaterial({map:glow, color:lamp.color, blending:THREE.AdditiveBlending,
      depthWrite:false, transparent:true, opacity:.85}));
    halo.scale.setScalar(LAMP_RADIUS_M*7);
    halo.position.set(0, lamp.y, -.027);
    head.add(disc, halo);
    return {...lamp, disc, halo, lit:new THREE.Color(lamp.color), off:new THREE.Color(lamp.color).multiplyScalar(.16)};
  });
  head.position.y = POST_HEIGHT_M+HEAD_HEIGHT_M/2;
  post.add(pole, head);
  group.add(line, post);
  group.userData = {line, post, lamps, state:null, width:null};
  group.visible = false;
  prepareFade(group);
  return group;
}

// makeVehicle: an async factory for the other vehicles' models, built like the car's.
export async function createTrafficLayer(road, makeVehicle) {
  const layer = new THREE.Group();
  layer.name = 'traffic';
  road.add(layer);
  const shadowMap = radialTexture([[0, 'rgba(18,22,28,.48)'], [.4, 'rgba(18,22,28,.3)'], [1, 'rgba(18,22,28,0)']]);
  const vehicles = await Promise.all(Array.from({length:MAX_VEHICLES}, async () => {
    const group = new THREE.Group();
    const shadow = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI/2),
      new THREE.MeshBasicMaterial({map:shadowMap, transparent:true, depthWrite:false}));
    shadow.position.y = .005;
    const suspension = new THREE.Group();
    const model = await makeVehicle();
    suspension.add(model);
    group.add(shadow, suspension);
    group.userData = {shadow, suspension, model};
    group.visible = false;
    prepareFade(group);
    layer.add(group);
    return group;
  }));
  const glow = radialTexture([[0, 'rgba(255,255,255,1)'], [.3, 'rgba(255,255,255,.35)'], [1, 'rgba(255,255,255,0)']]);
  const signals = Array.from({length:MAX_SIGNALS}, () => {
    const group = trafficLight(glow);
    layer.add(group);
    return group;
  });

  function setSignal(group, signal) {
    const {line, post, lamps} = group.userData;
    // A stop line alone has no traffic light beside it.
    post.visible = signal.light!==false;
    if (group.userData.width !== signal.width) {
      line.scale.x = signal.width;
      // On the right of the lane, which is -x in the road frame.
      post.position.x = -(signal.width/2+POST_SIDE_M);
      group.userData.width = signal.width;
    }
    // Two lamps only: red or green; a light whose colour is not known shows both lamps dark.
    const lit = signal.state==='green' || signal.state==='red' ? signal.state : 'off';
    if (group.userData.state !== lit) {
      for (const lamp of lamps) {
        const on = lamp.state === lit;
        lamp.disc.material.color.copy(on ? lamp.lit : lamp.off);
        lamp.halo.visible = on;
      }
      group.userData.state = lit;
    }
  }

  return {
    // vehicles: [{x, z, yaw, opacity, distanceM, steeringDeg, accelerationMps2, lateralAccelerationMps2}],
    // signals: [{x, z, yaw, state, width, opacity}], in metres relative to the car.
    // car: the car's model, whose scale and size the other vehicles share.
    update({vehicles: seen = [], signals: lights = []}, scale, car, carSize) {
      vehicles.forEach((group, index) => {
        const vehicle = seen[index];
        group.visible = Boolean(vehicle) && vehicle.opacity>.01;
        if (!group.visible) return;
        const {shadow, suspension, model} = group.userData;
        group.position.set(-vehicle.x*scale, 0, vehicle.z*scale);
        group.rotation.y = vehicle.yaw;
        model.scale.copy(car.scale);
        shadow.scale.set(carSize.x*1.35, 1, carSize.z*1.2);
        model.userData.updateWheels(vehicle.distanceM*scale/model.scale.x, vehicle.steeringDeg);
        suspension.rotation.z = THREE.MathUtils.clamp(-vehicle.lateralAccelerationMps2*ROLL_GAIN, -ROLL_LIMIT, ROLL_LIMIT);
        suspension.rotation.x = THREE.MathUtils.clamp(-vehicle.accelerationMps2*PITCH_GAIN, -PITCH_LIMIT, PITCH_LIMIT);
        fade(group, vehicle.opacity);
      });
      signals.forEach((group, index) => {
        const signal = lights[index];
        group.visible = Boolean(signal) && signal.opacity>.01;
        if (!group.visible) return;
        setSignal(group, signal);
        group.position.set(-signal.x*scale, 0, signal.z*scale);
        group.rotation.y = signal.yaw;
        group.scale.setScalar(scale);
        fade(group, signal.opacity);
      });
    },
  };
}

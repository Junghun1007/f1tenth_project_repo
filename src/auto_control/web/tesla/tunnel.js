import * as THREE from './vendor/three.module.js';

// Daylight and tunnel looks. The scene blends between them with the recorded tunnel level.
const DAY = {background:'#e5e7e9', hemisphere:.85, sun:2.1, fill:.25, environment:.72, wall:'#a9afb7'};
const NIGHT = {background:'#0b0e12', hemisphere:.3, sun:.35, fill:.08, environment:.26, wall:'#262c34'};
// Taller than the car (about 0.26 m), so it reads as driving between walls.
const WALL_HEIGHT_M = .36;
const WALL_RANGE_M = [-6, 10];
const MAX_WALLS = 6;
// Light bar: lights from the centre outward, then the beams come up.
const SWEEP_ON_S = .85;
const SWEEP_OFF_S = .55;
const SWEEP_END = 1.15;
const IDLE_GLOW = .32;
const FULL_GLOW = 2.4;
const SPOT_INTENSITY = 140;

function smoothstep(a, b, value) {
  const u = Math.max(0, Math.min(1, (value-a)/(b-a)));
  return u*u*(3-2*u);
}

function canvasTexture(width, height, draw) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext('2d'), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

// A headlight pool on the ground: bright next to the car (top of the canvas), widening and fading ahead.
function beamTexture() {
  return canvasTexture(256, 512, (context, width, height) => {
    const image = context.createImageData(width, height);
    for (let y = 0; y < height; y++) {
      const ahead = y/height;
      const spread = .34+.64*Math.sqrt(ahead);
      const along = smoothstep(0, .06, ahead)*(1-smoothstep(.35, 1, ahead));
      for (let x = 0; x < width; x++) {
        const across = Math.abs(x/width-.5)*2/spread;
        const value = along*(1-smoothstep(.55, 1, across));
        const index = (y*width+x)*4;
        image.data[index] = 255;
        image.data[index+1] = 247;
        image.data[index+2] = 228;
        image.data[index+3] = Math.round(255*value);
      }
    }
    context.putImageData(image, 0, 0);
  });
}

// Make an emissive light bar of the model light up from its centre outward.
function sweepMaterial(mesh) {
  const material = mesh.material.clone();
  mesh.updateWorldMatrix(true, false);
  const axis = new THREE.Vector3(1, 0, 0).transformDirection(mesh.matrixWorld.clone().invert());
  const position = mesh.geometry.getAttribute('position');
  let low = Infinity, high = -Infinity;
  const point = new THREE.Vector3();
  for (let i = 0; i < position.count; i++) {
    const along = point.fromBufferAttribute(position, i).dot(axis);
    low = Math.min(low, along);
    high = Math.max(high, along);
  }
  const uniforms = {
    uAxis:{value:axis}, uCenter:{value:(low+high)/2}, uHalf:{value:Math.max(1e-4, (high-low)/2)},
    uSweep:{value:0}, uGlow:{value:IDLE_GLOW},
  };
  material.onBeforeCompile = shader => {
    Object.assign(shader.uniforms, uniforms);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nuniform vec3 uAxis;\nuniform float uCenter;\nuniform float uHalf;\nvarying float vSweep;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvSweep = abs(dot(position, uAxis) - uCenter) / uHalf;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nuniform float uSweep;\nuniform float uGlow;\nvarying float vSweep;')
      .replace('#include <emissivemap_fragment>', `#include <emissivemap_fragment>
        float lit = 1.0 - smoothstep(uSweep - 0.1, uSweep, vSweep);
        float edge = exp(-pow((vSweep - uSweep) / 0.07, 2.0)) * step(0.001, uSweep) * (1.0 - step(${SWEEP_END.toFixed(2)}, uSweep));
        totalEmissiveRadiance *= ${IDLE_GLOW.toFixed(2)} + (uGlow - ${IDLE_GLOW.toFixed(2)}) * lit + 1.6 * uGlow * edge;`);
  };
  material.customProgramCacheKey = () => 'light-bar-sweep';
  mesh.material = material;
  return uniforms;
}

export function createTunnel({scene, road, car, floor, contact, hemisphere, sun, fill}) {
  const day = new THREE.Color(DAY.background), night = new THREE.Color(NIGHT.background);
  const dayWall = new THREE.Color(DAY.wall), nightWall = new THREE.Color(NIGHT.wall);
  let level = -1;

  const wallMaterial = new THREE.MeshBasicMaterial({color:DAY.wall, vertexColors:true, side:THREE.DoubleSide});
  const walls = Array.from({length:MAX_WALLS}, () => {
    const mesh = new THREE.Mesh(new THREE.BufferGeometry(), wallMaterial);
    mesh.frustumCulled = false;
    mesh.visible = false;
    road.add(mesh);
    return mesh;
  });

  const beam = new THREE.Mesh(new THREE.PlaneGeometry(11, 17),
    new THREE.MeshBasicMaterial({map:beamTexture(), blending:THREE.AdditiveBlending, transparent:true,
      depthWrite:false, opacity:0, side:THREE.DoubleSide, fog:false}));
  beam.rotation.x = -Math.PI/2;
  beam.position.set(0, .028, 1.9+8.5);
  beam.renderOrder = 2;
  car.add(beam);
  const spots = [-1, 1].map(side => {
    const spot = new THREE.SpotLight(0xfff1dc, 0, 0, .52, .75, 2);
    spot.position.set(side*.85, 1.1, 2.1);
    spot.target.position.set(side*1.3, 0, 14);
    car.add(spot, spot.target);
    return spot;
  });

  let bars = [];
  let sweep = 0;
  let lightsOn = false;

  function applyLights() {
    const glow = IDLE_GLOW+(FULL_GLOW-IDLE_GLOW)*smoothstep(0, .25, sweep);
    for (const bar of bars) {
      bar.uSweep.value = sweep;
      bar.uGlow.value = glow;
    }
    const beams = smoothstep(.55, SWEEP_END, sweep)*Math.max(0, level);
    beam.material.opacity = .5*beams;
    beam.visible = beams>.002;
    for (const spot of spots) spot.intensity = SPOT_INTENSITY*beams;
  }

  return {
    attachVehicle(model) {
      bars = [];
      model.traverse(mesh => {
        if (mesh.isMesh && mesh.material?.emissive && mesh.material.emissive.getHex()!==0) bars.push(sweepMaterial(mesh));
      });
      applyLights();
    },

    // Scene colours and lights for a tunnel level between 0 (outside) and 1 (inside).
    setLevel(value) {
      value = Math.max(0, Math.min(1, value));
      if (Math.abs(value-level)<.002) return;
      level = value;
      scene.background.copy(day).lerp(night, level);
      scene.fog.color.copy(scene.background);
      floor.material.color.copy(scene.background);
      hemisphere.intensity = DAY.hemisphere+(NIGHT.hemisphere-DAY.hemisphere)*level;
      sun.intensity = DAY.sun+(NIGHT.sun-DAY.sun)*level;
      fill.intensity = DAY.fill+(NIGHT.fill-DAY.fill)*level;
      scene.environmentIntensity = DAY.environment+(NIGHT.environment-DAY.environment)*level;
      contact.material.opacity = 1-.55*level;
      wallMaterial.color.copy(dayWall).lerp(nightWall, level);
      document.documentElement.classList.toggle('in-tunnel', level>.5);
      applyLights();
    },

    get level() {
      return Math.max(0, level);
    },


    // Walls in the road frame, from vehicle-relative points in metres. A new pass rises out of the ground.
    setGeometry(view, scale) {
      const wallLines = view?.walls ?? [];
      walls.forEach((mesh, index) => {
        const wall = wallLines[index];
        const line = (wall?.points ?? []).filter(point => point.z>=WALL_RANGE_M[0] && point.z<=WALL_RANGE_M[1]);
        const height = WALL_HEIGHT_M*scale*(wall?.rise ?? 1);
        mesh.visible = line.length>=2 && height>.001;
        if (!mesh.visible) return;
        const vertices = [], colors = [], indices = [];
        line.forEach((point, i) => {
          vertices.push(-point.x*scale, 0, point.z*scale, -point.x*scale, height, point.z*scale);
          colors.push(.62, .62, .62, 1, 1, 1);
          if (i) {
            const a = (i-1)*2;
            indices.push(a, a+1, a+2, a+1, a+3, a+2);
          }
        });
        mesh.geometry.dispose();
        mesh.geometry = new THREE.BufferGeometry();
        mesh.geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
        mesh.geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
        mesh.geometry.setIndex(indices);
      });
    },

    // Light bar animation: centre-out sweep on entry, quicker fade on exit.
    animate(dt, snap = false) {
      const on = level>.25;
      if (snap) sweep = on ? SWEEP_END : 0;
      else if (on) sweep = Math.min(SWEEP_END, sweep+dt*SWEEP_END/SWEEP_ON_S);
      else sweep = Math.max(0, sweep-dt*SWEEP_END/SWEEP_OFF_S);
      const changed = on!==lightsOn || (sweep>0 && sweep<SWEEP_END);
      lightsOn = on;
      applyLights();
      return changed;
    },
  };
}

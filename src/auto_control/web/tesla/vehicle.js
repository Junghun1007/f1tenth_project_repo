import * as THREE from './vendor/three.module.js';
import {GLTFLoader} from './vendor/loaders/GLTFLoader.js';
import {SimplifyModifier} from './vendor/modifiers/SimplifyModifier.js';
import {mergeVertices} from './vendor/utils/BufferGeometryUtils.js';
import {attachTruckWheels} from './wheels.js';

export const MODEL_LENGTH = 4.64;
export const VEHICLE_DISPLAY_SCALE = .92;

// Keep about `detail` of each part's triangles. Texture coordinates go: the model has no textures.
function simplify(scene, detail) {
  const modifier = new SimplifyModifier();
  scene.traverse(mesh => {
    if (!mesh.isMesh) return;
    const geometry = mesh.geometry.clone();
    geometry.deleteAttribute('uv');
    geometry.deleteAttribute('normal');
    const merged = mergeVertices(geometry);
    const simplified = modifier.modify(merged, Math.floor(merged.attributes.position.count*(1-detail)));
    simplified.computeVertexNormals();
    mesh.geometry = simplified;
  });
}

// paint: one colour for every part, tyres and lamps included, with no light of its own.
// Every material is cloned, so the car's own model keeps its look.
function repaint(scene, paint) {
  scene.traverse(mesh => {
    if (!mesh.isMesh) return;
    mesh.material = mesh.material.clone();
    mesh.material.color.set(paint);
    mesh.material.emissive?.setRGB(0, 0, 0);
    mesh.material.metalness = .15;
    mesh.material.roughness = .5;
  });
}

export async function loadVehicle({detail = 1, paint = null} = {}) {
  const {scene} = await new GLTFLoader().loadAsync('./assets/cybertruck.glb');
  if (detail<1) simplify(scene, detail);
  if (paint) repaint(scene, paint);
  // The supplied model has its headlights at +Z. Center its footprint and
  // ground the tires in the same coordinates as the previous preview model.
  const bounds = new THREE.Box3().setFromObject(scene,true);
  const center = bounds.getCenter(new THREE.Vector3());
  const scale = MODEL_LENGTH / (bounds.max.z-bounds.min.z);
  scene.scale.setScalar(scale);
  scene.position.set(-center.x*scale,-bounds.min.y*scale,-center.z*scale);

  const truck = new THREE.Group();
  truck.name = 'cybertruck';
  truck.add(scene);
  const axles = [];
  scene.traverse(object=>{
    if (object.name.startsWith('Circle')) axles.push(object);
  });
  truck.userData.updateWheels = attachTruckWheels(truck,axles);
  return truck;
}

import * as THREE from './vendor/three.module.js';

export function attachTruckWheels(truck, wheelNodes) {
  truck.updateWorldMatrix(true,true);
  const wheels = wheelNodes.map(node=>{
    const center = truck.worldToLocal(node.getWorldPosition(new THREE.Vector3()));
    const bounds = new THREE.Box3().setFromObject(node,true);
    const radius = (bounds.max.y-bounds.min.y)/2;
    const steering = new THREE.Group();
    steering.name = center.z>0 ? 'front-wheel-steering' : 'rear-wheel-steering';
    steering.position.copy(center);
    const roll = new THREE.Group();
    roll.name = 'wheel-roll';
    steering.add(roll);
    truck.add(steering);
    roll.attach(node);
    return {steering,roll,radius,front:center.z>0};
  });

  return (distance,steeringDeg)=>{
    const turn = -THREE.MathUtils.degToRad(steeringDeg);
    for (const {steering,roll,radius,front} of wheels) {
      roll.rotation.x = (distance/radius)%(2*Math.PI);
      steering.rotation.y = front ? turn : 0;
    }
  };
}

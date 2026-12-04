import * as THREE from './vendor/three.module.js';

// Batch each shared cone part across all visible obstacles.
export function createObstacleLayer(parent, scale) {
  const layer = new THREE.Group();
  layer.name = 'obstacles';
  parent.add(layer);
  const orange = new THREE.MeshStandardMaterial({color:0xff681c,roughness:.48,metalness:.03});
  const reflective = new THREE.MeshStandardMaterial({color:0xf5f1e9,roughness:.32,metalness:.12});
  const rubber = new THREE.MeshStandardMaterial({color:0x343639,roughness:.92});
  const shadow = new THREE.MeshBasicMaterial({color:0x555a60,transparent:true,opacity:.09,depthWrite:false});
  const parts = [];
  const part = (geometry,material,y) => parts.push({geometry,material,y,mesh:null});
  part(new THREE.BoxGeometry(.61,.07,.61),rubber,.035);
  part(new THREE.CylinderGeometry(.255,.285,.065,24),orange,.1025);
  const start=.135,end=1;
  const radius=y=>.255-(y-start)/(end-start)*.213;
  const cuts=[start,.36,.48,.66,.78,end];
  for (let i=0;i<cuts.length-1;i++) {
    const a=cuts[i],b=cuts[i+1];
    part(new THREE.CylinderGeometry(radius(b),radius(a),b-a,24),i===1||i===3?reflective:orange,(a+b)/2);
  }
  const shadowGeometry=new THREE.CircleGeometry(.43,24).rotateX(-Math.PI/2);
  part(shadowGeometry,shadow,.005);

  let capacity=0;
  let height=.75;
  const matrix=new THREE.Matrix4();

  function reserve(count) {
    if (count<=capacity) return;
    capacity=Math.max(16,count,capacity*2);
    for (const item of parts) {
      if (item.mesh) {
        layer.remove(item.mesh);
        item.mesh.dispose();
      }
      item.mesh=new THREE.InstancedMesh(item.geometry,item.material,capacity);
      item.mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
      item.mesh.frustumCulled=false;
      layer.add(item.mesh);
    }
  }

  return {
    setHeight(value) {
      height=value;
    },
    update(obstacles, lateralErrorM, displayScale=scale) {
      // A cone carries its display scale: it grows in far ahead and shrinks away behind the car.
      const visible=obstacles.filter(point=>Number.isFinite(point.x)&&Number.isFinite(point.z)&&(point.scale??(point.z>0?1:0))>.01);
      reserve(visible.length);
      if (!capacity) return;
      for (const {mesh,y} of parts) {
        mesh.count=visible.length;
        for (const [i,{x,z,scale=1}] of visible.entries()) {
          const size=height*scale;
          matrix.makeScale(size,size,size);
          // Transform the vehicle-relative observation into the road's frame.
          matrix.setPosition(-(x+lateralErrorM)*displayScale,y*size,z*displayScale);
          mesh.setMatrixAt(i,matrix);
        }
        mesh.instanceMatrix.needsUpdate=true;
      }
    },
  };
}

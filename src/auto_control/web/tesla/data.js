// All geometry uses meters: x = right, z = forward, near-to-far order.
const CORNER_RADIUS = 1.5;
const CORNER_LENGTH = CORNER_RADIUS*Math.PI/2;
const MIN_STRAIGHT = 8;
const MAX_STRAIGHT = 20;
const CONTROLLER_INTERVAL = 2.4;
const CONTROLLER_STEP = 1/120;
const CONTROLLER_OMEGA = 2.45;
const CONTROLLER_DAMPING = .82;
let routeSegments=[];
let routeEnd={s:0,x:0,z:0,heading:0};
let cones=[];
let lateralTargets=[];
let lateralTrajectory=[];

function randomStraightLength() {
  return MIN_STRAIGHT+Math.random()*(MAX_STRAIGHT-MIN_STRAIGHT);
}

function addStraight(length) {
  const start={...routeEnd};
  const end={
    s:start.s+length,
    x:start.x+Math.sin(start.heading)*length,
    z:start.z+Math.cos(start.heading)*length,
    heading:start.heading,
  };
  routeSegments.push({type:'straight',start,end,length});
  if(length>10) {
    const coneCount=Math.random()<.55?2:1;
    for(let i=0;i<coneCount;i++) {
      const fraction=coneCount===1?.62:.38+i*.36;
      cones.push({
        id:`cone-${cones.length+1}`,
        s:start.s+length*fraction,
        offset:(Math.random()<.5?-1:1)*(.54+Math.random()*.08),
      });
    }
  }
  routeEnd=end;
}

function addCorner(direction) {
  const start={...routeEnd};
  const heading=start.heading+direction*Math.PI/2;
  const end={
    s:start.s+CORNER_LENGTH,
    x:start.x+direction*CORNER_RADIUS*(Math.cos(start.heading)-Math.cos(heading)),
    z:start.z+direction*CORNER_RADIUS*(Math.sin(heading)-Math.sin(start.heading)),
    heading,
  };
  routeSegments.push({type:'corner',start,end,length:CORNER_LENGTH,direction});
  cones.push({
    id:`cone-${cones.length+1}`,
    s:start.s+CORNER_LENGTH*.56,
    offset:-direction*(.54+Math.random()*.06),
  });
  routeEnd=end;
}

function ensureRoute(distance) {
  while(routeEnd.s<distance) {
    addStraight(randomStraightLength());
    addCorner(Math.random()<.5?-1:1);
  }
}

function pointOnSegment(segment,distance) {
  const local=Math.max(0,Math.min(segment.length,distance-segment.start.s));
  if(segment.type==='straight') return {
    x:segment.start.x+Math.sin(segment.start.heading)*local,
    z:segment.start.z+Math.cos(segment.start.heading)*local,
    heading:segment.start.heading,
  };
  const heading=segment.start.heading+segment.direction*local/CORNER_RADIUS;
  return {
    x:segment.start.x+segment.direction*CORNER_RADIUS*(Math.cos(segment.start.heading)-Math.cos(heading)),
    z:segment.start.z+segment.direction*CORNER_RADIUS*(Math.sin(heading)-Math.sin(segment.start.heading)),
    heading,
  };
}

function routeState(distance) {
  if(distance<0) return {x:0,z:distance,heading:0,curvature:0,segmentIndex:0};
  ensureRoute(distance+.001);
  let segmentIndex=routeSegments.findIndex(segment=>distance<=segment.end.s);
  if(segmentIndex<0) segmentIndex=routeSegments.length-1;
  const segment=routeSegments[segmentIndex];
  const point=pointOnSegment(segment,distance);
  let curvature=0;
  if(segment.type==='corner') {
    const local=distance-segment.start.s;
    const blend=smoothstep(0,.32,local)*(1-smoothstep(segment.length-.32,segment.length,local));
    curvature=segment.direction/CORNER_RADIUS*blend;
  }
  return {...point,curvature,segmentIndex};
}

function ensureLateralTargets(time) {
  const targetCount=Math.ceil(time/CONTROLLER_INTERVAL)+2;
  while(lateralTargets.length<targetCount) {
    const previous=lateralTargets.at(-1)??0;
    const disturbance=(Math.random()*2-1)*.105;
    lateralTargets.push(Math.max(-.145,Math.min(.145,previous*.34+disturbance)));
  }
}

function lateralTargetAt(time) {
  ensureLateralTargets(time);
  const index=Math.floor(time/CONTROLLER_INTERVAL);
  const phase=Math.max(0,Math.min(1,time/CONTROLLER_INTERVAL-index));
  const u=phase**3*(10-15*phase+6*phase**2);
  return lateralTargets[index]*(1-u)+lateralTargets[index+1]*u;
}

function ensureLateralTrajectory(time) {
  ensureLateralTargets(time);
  while((lateralTrajectory.length-1)*CONTROLLER_STEP<time) {
    const previous=lateralTrajectory.at(-1);
    const sampleTime=lateralTrajectory.length*CONTROLLER_STEP;
    const target=lateralTargetAt(sampleTime);
    const lateralAcceleration=Math.max(-.42,Math.min(.42,
      CONTROLLER_OMEGA**2*(target-previous.lateral)-2*CONTROLLER_DAMPING*CONTROLLER_OMEGA*previous.lateralSpeed));
    const lateralSpeed=Math.max(-.24,Math.min(.24,previous.lateralSpeed+lateralAcceleration*CONTROLLER_STEP));
    const lateral=Math.max(-.16,Math.min(.16,previous.lateral+lateralSpeed*CONTROLLER_STEP));
    lateralTrajectory.push({lateral,lateralSpeed,lateralAcceleration});
  }
}

function lateralStateAt(time) {
  ensureLateralTrajectory(time+CONTROLLER_STEP);
  const index=Math.max(0,time/CONTROLLER_STEP);
  const a=Math.floor(index),b=Math.min(lateralTrajectory.length-1,a+1),u=index-a;
  return {
    lateral:lateralTrajectory[a].lateral*(1-u)+lateralTrajectory[b].lateral*u,
    lateralSpeed:lateralTrajectory[a].lateralSpeed*(1-u)+lateralTrajectory[b].lateralSpeed*u,
    lateralAcceleration:lateralTrajectory[a].lateralAcceleration*(1-u)+lateralTrajectory[b].lateralAcceleration*u,
  };
}

function speedState(time) {
  const speedMps=1.42+.2*Math.sin(time*.34)+.11*Math.sin(time*.79+.45);
  const accelerationMps2=.2*.34*Math.cos(time*.34)+.11*.79*Math.cos(time*.79+.45);
  const distanceM=1.42*time+.2/.34*(1-Math.cos(time*.34))+.11/.79*(Math.cos(.45)-Math.cos(time*.79+.45));
  return {speedMps,accelerationMps2,distanceM};
}

function drivingPose(time,lateralOverrideM=null) {
  const {speedMps,distanceM}=speedState(time);
  const state=lateralOverrideM===null?lateralStateAt(time):{lateral:lateralOverrideM,lateralSpeed:0,lateralAcceleration:0};
  const curvature=routeState(distanceM).curvature;
  const forwardSpeed=speedMps*(1-curvature*state.lateral);
  return {...state,headingError:Math.atan2(state.lateralSpeed,forwardSpeed),speed:Math.hypot(forwardSpeed,state.lateralSpeed)};
}

// Regenerate the endless route and controller disturbance on every replay.
export function resetDemo() {
  routeSegments=[];
  routeEnd={s:0,x:0,z:0,heading:0};
  cones=[];
  lateralTargets=[0];
  lateralTrajectory=[{lateral:0,lateralSpeed:0,lateralAcceleration:0}];
  ensureRoute(MAX_STRAIGHT+CORNER_LENGTH+8);
  ensureLateralTargets(CONTROLLER_INTERVAL);
}
resetDemo();

export function demoFrame(time,lateralOverrideM=null) {
  lateralOverrideM=Number.isFinite(lateralOverrideM)?Math.max(-.30,Math.min(.30,lateralOverrideM)):null;
  const t=Math.max(0,time);
  const {speedMps,accelerationMps2,distanceM}=speedState(t);
  ensureRoute(distanceM+8.5);
  const origin=routeState(distanceM);
  const pose=drivingPose(t,lateralOverrideM);
  const lateralErrorM=pose.lateral;
  const localPoint=offset=>{
    const p=routeState(distanceM+offset),dx=p.x-origin.x,dz=p.z-origin.z;
    return {
      x:dx*Math.cos(origin.heading)-dz*Math.sin(origin.heading),
      z:dx*Math.sin(origin.heading)+dz*Math.cos(origin.heading),
    };
  };
  const centerline=Array.from({length:81},(_,i)=>localPoint(i*.1));
  const rearPath=Array.from({length:30},(_,i)=>localPoint(-3+i*.1));
  const before=Math.max(0,t-.005),after=t+.005;
  const correctionRate=(drivingPose(after,lateralOverrideM).headingError-drivingPose(before,lateralOverrideM).headingError)/Math.max(.001,after-before);
  const steeringDeg=Math.atan(.33*(speedMps*origin.curvature+correctionRate)/pose.speed)*180/Math.PI;
  const lateralAccelerationMps2=speedMps**2*origin.curvature+pose.lateralAcceleration;
  const obstacles=cones.filter(cone=>cone.s>distanceM-1&&cone.s<distanceM+8.5).map(cone=>{
    const p=routeState(cone.s);
    const dx=p.x+Math.cos(p.heading)*cone.offset-origin.x;
    const dz=p.z-Math.sin(p.heading)*cone.offset-origin.z;
    return {
      id:cone.id,type:'cone',
      x:dx*Math.cos(origin.heading)-dz*Math.sin(origin.heading)-lateralErrorM,
      z:dx*Math.sin(origin.heading)+dz*Math.cos(origin.heading),
    };
  }).filter(point=>point.z>0&&Math.hypot(point.x,point.z)<=8);
  const segment=routeSegments[origin.segmentIndex];
  const next=routeSegments[origin.segmentIndex+1];
  const nextTurn=next?.type==='corner'?(next.direction>0?'우측':'좌측'):'';
  const maneuver=segment.type==='corner'
    ?`90° ${segment.direction>0?'우측':'좌측'} 코너 회전`
    :segment.end.s-distanceM<1.8&&nextTurn?`90° ${nextTurn} 코너 접근`:'직선 주행';
  return {
    centerline,rearPath,localPoint,distanceM,lookaheadM:8,laneWidth:.9,speedMps,
    accelerationMps2,lateralAccelerationMps2,lateralErrorM,obstacles,
    headingErrorDeg:pose.headingError*180/Math.PI,
    inferenceFps:46+Math.sin(t*2.8)*1.4+Math.sin(t*7)*.4,
    inferenceMs:21.7+Math.sin(t*2.3)*.8,
    steeringDeg,sequence:Math.floor(t*46)+1,
    viewYawDeg:10.395*origin.curvature*CORNER_RADIUS,
    maneuver,
  };
}

function smoothstep(a,b,value) {
  const u=Math.max(0,Math.min(1,(value-a)/(b-a)));
  return u*u*(3-2*u);
}

// Offset along each point's local normal, not just its x coordinate.
// This preserves width on bends. Boundaries are illustrative, not detections.
export function offsetCenterline(points,offset) {
  return points.map((p,i)=>{
    const previous=points[Math.max(0,i-1)];
    const next=points[Math.min(points.length-1,i+1)];
    const dx=next.x-previous.x,dz=next.z-previous.z;
    const length=Math.hypot(dx,dz)||1;
    return {...p,x:p.x+dz/length*offset,z:p.z-dx/length*offset};
  });
}

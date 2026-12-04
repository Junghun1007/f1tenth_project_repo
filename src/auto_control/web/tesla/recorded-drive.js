import {distance, filterLane, mix, resample, smoothCurve, stabilizeBoundary} from './lane-filter.js';

const STATE_LABEL = {MANUAL:'수동 주행', READY:'대기', ARMING:'출발 준비', DRIVING:'자동 주행', STOPPING:'정지 중',
  BOOT:'시작 중', INSPECTING:'출발 전 점검', REFITTING:'카메라 재측정'};
const MODE_LABEL = {lane:'차선 추종', 'lane-tight':'좁은 차선', free:'자유 경로', center:'중앙선 추종', fallback:'대체 경로'};
const CONE_MATCH_M = .18;
const REPLAY_GAP_S = .35;
const LINE_NAMES = ['left','right','center','plan'];
const DISPLAY_LANE_HOLD_S = .55;
// Lanes already driven stay on screen behind the car.
const DISPLAY_LANE_REAR_M = 5;
const DISPLAY_PLAN_HOLD_S = .18;
// The view is live: every filter here uses only frames up to the displayed time.
const DISPLAY_SMOOTHING = {window:.2,sigma:.07,skipMissing:true,causal:true};
// Body heading: integrate a smoothed yaw rate, pulled back to the measured yaw so it never drifts.
const BODY_RATE_TAU_S = .12;
const BODY_CORRECTION = 4;
// Chase view: a slow camera on straights that stiffens as the car turns away from it.
const CAMERA_FOLLOW_RATE = 2.5;
const CAMERA_STIFFEN_RAD = .08;
const CAMERA_MAX_TURN = .26;
const STEERING_TAU_S = .2;
const PLAN_BLEND_TAU_S = .04;
// Cones appear once the car has seen them a few times and stay until they are well behind it.
const CONE_MATCH_TRACK_M = .25;
const CONE_TRACK_GAP_S = 10;
const CONE_CONFIRM = 3;
const CONE_GROW_S = .3;
const CONE_SAME_M = .22;
const CONE_KEEP_S = 10;
const CONE_VIEW_AHEAD_M = 8.5;
const CONE_KEEP_BEHIND_M = 6;
// Inside the tunnel the car drives on the IR camera at about 30 FPS instead of 60.
const TUNNEL_FRAME_GAP_S = .026;
const TUNNEL_WINDOW_S = .6;
const TUNNEL_RAMP_S = .5;
// The frame rate drops a moment after the portal, so a new pass also covers the path just driven.
const TUNNEL_BACKFILL_S = .35;
const TUNNEL_BACKFILL_M = .5;
const TUNNEL_WALL_OFFSET_M = .6;
const TUNNEL_WALL_STEP_M = .12;
const TUNNEL_AHEAD_M = .8;
const TUNNEL_RISE_S = .45;
const TUNNEL_KEEP_S = 12;
// Detected vehicles and traffic lights fade in when first seen and out shortly after they are lost.
// A traffic light and its stop line stay while they are behind the car, like the lanes.
const ACTOR_FADE_IN_S = .35;
const VEHICLE_HOLD_S = .4;
const SIGNAL_HOLD_S = 10;
const SIGNAL_KEEP_BEHIND_M = 6;

function worldLine(points, pose) {
  const cos=Math.cos(pose.yaw), sin=Math.sin(pose.yaw);
  return points.map(([forward,left])=>({
    x:pose.x+cos*forward-sin*left,
    y:pose.y+sin*forward+cos*left,
  }));
}

function indexAt(samples, time, timestamp) {
  let low=0, high=samples.length;
  while (low<high) {
    const mid=(low+high)>>>1;
    if (timestamp(samples[mid])<=time) low=mid+1;
    else high=mid;
  }
  return low-1;
}

function directionDelta(a,b) {
  return Math.atan2(Math.sin(b-a),Math.cos(b-a));
}

// One pass over the recording in time order, so seeking shows what a live view would have shown.
function causalVehicleMotion(samples) {
  const boundedSteering=steering=>Math.max(-40,Math.min(40,steering));
  let body=null, rate1=0, rate2=0, camera=0, cameraRate=0, steer1=0, steer2=0;
  return samples.map((sample,index)=>{
    const dt=index?sample.time-samples[index-1].time:0;
    const steering=boundedSteering(sample.steeringDeg);
    if (body===null || dt>REPLAY_GAP_S) {
      body=camera=sample.pose.yaw;
      rate1=rate2=sample.yawRate;
      cameraRate=0;
      steer1=steer2=steering;
    } else {
      const steps=Math.max(1,Math.ceil(dt/.01)), h=dt/steps;
      const rateBlend=1-Math.exp(-h/BODY_RATE_TAU_S), steerBlend=1-Math.exp(-h/STEERING_TAU_S);
      for (let step=0; step<steps; step++) {
        rate1+=(sample.yawRate-rate1)*rateBlend;
        rate2+=(rate1-rate2)*rateBlend;
        body+=(rate2+BODY_CORRECTION*directionDelta(body,sample.pose.yaw))*h;
        const behind=directionDelta(camera,body);
        const follow=CAMERA_FOLLOW_RATE*(1+(behind/CAMERA_STIFFEN_RAD)**2);
        cameraRate+=(follow**2*behind-2*follow*cameraRate)*h;
        camera+=cameraRate*h;
        steer1+=(steering-steer1)*steerBlend;
        steer2+=(steer1-steer2)*steerBlend;
      }
      const behind=directionDelta(camera,body);
      if (Math.abs(behind)>CAMERA_MAX_TURN) camera=body-Math.sign(behind)*CAMERA_MAX_TURN;
    }
    const displayedTurn=Math.min(14,Math.max(0,Math.abs(steer2)-1.5)*.55);
    return {bodyHeading:body,camera,yawRate:rate2,steering:steer2,steeringDeg:Math.sign(steer2)*displayedTurn};
  });
}

function lerpOptional(a,b,weight) {
  return a===null || b===null ? (weight<.5?a:b) : mix(a,b,weight);
}

function blendLine(a,b,weight) {
  const opacity=mix(a.opacity,b.opacity,weight);
  if (!a.points.length || !b.points.length) return {points:a.points.length?a.points:b.points,opacity};
  const count=Math.max(a.points.length,b.points.length);
  const aa=a.points.length===count?a.points:resample(a.points,count);
  const bb=b.points.length===count?b.points:resample(b.points,count);
  if (!aa.length || !bb.length) return weight<.5?a:b;
  return {points:aa.map((p,i)=>({x:mix(p.x,bb[i].x,weight),y:mix(p.y,bb[i].y,weight)})),opacity};
}

function displayLineAt(lines,index,elapsed,gap,weight,hold) {
  const line=lines[index];
  if (gap>REPLAY_GAP_S) return {...line,opacity:Math.max(0,line.opacity-elapsed/hold)};
  return weight>0?blendLine(line,lines[index+1],weight):line;
}

function toView(point,pose,centerOffset) {
  const dx=point.x-pose.x, dy=point.y-pose.y;
  const cos=Math.cos(pose.yaw), sin=Math.sin(pose.yaw);
  return {x:dx*sin-dy*cos,z:dx*cos+dy*sin-centerOffset};
}

// Keep the part of the last observed boundary that the new scan no longer covers.
// All points here are in odometry coordinates, including the frozen rear section.
const REAR_HISTORY_M=2;
function withHistory(previous,live,pose,rearLimit=REAR_HISTORY_M) {
  const current=live.points;
  if (!previous.length) return live;
  let end=0;
  if (current.length>=2) {
    const head=current[0];
    const direction=current[Math.min(5,current.length-1)];
    const hx=direction.x-head.x, hy=direction.y-head.y;
    const headingLength=Math.hypot(hx,hy);
    let best=.16**2;
    for (let i=1;i<previous.length;i++) {
      const a=previous[i-1], b=previous[i], dx=b.x-a.x, dy=b.y-a.y;
      const lengthSquared=dx*dx+dy*dy;
      if (lengthSquared<1e-8 || dx*hx+dy*hy<=.65*Math.sqrt(lengthSquared)*headingLength) continue;
      const u=Math.max(0,Math.min(1,((head.x-a.x)*dx+(head.y-a.y)*dy)/lengthSquared));
      const error=(a.x+u*dx-head.x)**2+(a.y+u*dy-head.y)**2;
      if (error>=best) continue;
      best=error;
      end=i;
    }
    // Remove near-duplicates and any points ahead of the join.
    while (end>0) {
      const p=previous[end-1];
      if ((p.x-head.x)*hx+(p.y-head.y)*hy<0 && Math.hypot(p.x-head.x,p.y-head.y)>.0005) break;
      end--;
    }
  } else {
    // Only the already passed portion survives a sustained loss of detections.
    while (end<previous.length && toView(previous[end],pose,0).z<=0) end++;
  }

  let start=end;
  let length=0;
  while (start>0) {
    const p=previous[start-1];
    if (start<end) length+=Math.hypot(previous[start].x-p.x,previous[start].y-p.y);
    if (length>rearLimit || toView(p,pose,0).z < -rearLimit) break;
    start--;
  }
  if (start===end) return live;
  const past=previous.slice(start,end);
  return {points:past.concat(current),opacity:1,historyCount:past.length,liveOpacity:live.opacity};
}

function displayBoundary(samples,times,side) {
  const edges=filterLane(samples.map(sample=>sample[side].points),times,undefined,{
    hold:DISPLAY_LANE_HOLD_S,resetGap:REPLAY_GAP_S,passes:2,
  });
  const steady=stabilizeBoundary(edges,times,DISPLAY_SMOOTHING);
  let previous=[];
  let visible=[];
  return edges.map((edge,i)=>{
    if (edge.opacity===0||(i&&times[i]-times[i-1]>REPLAY_GAP_S)) {
      previous=[];
      visible=[];
    }
    if (edge.opacity===1) {
      const stitched=withHistory(previous,steady[i],samples[i].pose,DISPLAY_LANE_REAR_M);
      previous=stitched.points;
      visible=previous;
      if (stitched.historyCount) {
        // Smooth the display near the join while retaining the original world history for future matches.
        const end=stitched.historyCount+7;
        visible=smoothCurve(previous.slice(0,end),3).concat(previous.slice(end));
      }
    }
    return {points:visible,opacity:steady[i].opacity};
  });
}

// Each recorded plan is in the frame of its own sample's pose: kept in odometry coordinates it stays where the planner put it.
function displayPlans(samples) {
  const count=48;
  let last=null, lastTime=-Infinity;
  return samples.map((sample,i)=>{
    const dt=i?sample.time-samples[i-1].time:0;
    if (dt>REPLAY_GAP_S) last=null;
    const live=(sample.state==='DRIVING'||sample.state==='STOPPING') && sample.plan.length>=2 ? resample(worldLine(sample.plan,sample.pose),count) : [];
    if (live.length) {
      // A light blend with the previous frame only; a new plan elsewhere replaces it.
      if (last && distance(last[0],live[0])<.3) {
        const blend=1-Math.exp(-dt/PLAN_BLEND_TAU_S);
        last=last.map((point,k)=>({x:mix(point.x,live[k].x,blend),y:mix(point.y,live[k].y,blend)}));
      } else {
        last=live;
      }
      lastTime=sample.time;
      return {points:last,opacity:1};
    }
    const age=sample.time-lastTime;
    if (!last || age>=DISPLAY_PLAN_HOLD_S) {
      last=null;
      return {points:[],opacity:0};
    }
    return {points:last,opacity:1-age/DISPLAY_PLAN_HOLD_S};
  });
}

function atFrontDistance(points,z) {
  for (let i=1; i<points.length; i++) {
    const a=points[i-1], b=points[i];
    if (a.z<=z && z<=b.z && b.z-a.z>.005) return mix(a.x,b.x,(z-a.z)/(b.z-a.z));
  }
  return null;
}

function laneWidth(left,right,origin) {
  const widths=[.24,.36,.48,.60].map(ahead=>{
    const a=atFrontDistance(left,origin+ahead), b=atFrontDistance(right,origin+ahead);
    return a===null || b===null ? null : b-a;
  }).filter(width=>width!==null && width>.25 && width<1.2);
  return widths.length?median(widths):null;
}

function median(values) {
  const sorted=[...values].sort((a,b)=>a-b);
  return (sorted[Math.floor((sorted.length-1)/2)]+sorted[Math.floor(sorted.length/2)])/2;
}

function coneTracks(observations) {
  const byId=new Map();
  for (const observation of observations) {
    const [time,id,x,y]=observation;
    if (!Number.isFinite(time) || !Number.isFinite(x) || !Number.isFinite(y)) continue;
    if (!byId.has(id)) byId.set(id,[]);
    byId.get(id).push({time,x,y});
  }
  return [...byId].filter(([,samples])=>samples.length>=3).map(([id,samples])=>({
    id, x:median(samples.map(sample=>sample.x)), y:median(samples.map(sample=>sample.y)),
  }));
}

// Frames log remembered cones in odometry coordinates, even between detections.
function matchCones(positions,tracks) {
  const matched=new Map();
  const candidates=positions.flatMap(([x,y],index)=>tracks.map(track=>({
    track,index,delta:Math.hypot(x-track.x,y-track.y),
  })).filter(candidate=>candidate.delta<CONE_MATCH_M));
  candidates.sort((a,b)=>a.delta-b.delta);
  const used=new Set();
  for (const {track,index} of candidates) {
    if (used.has(index)||matched.has(track.id)) continue;
    used.add(index);
    matched.set(track.id,track);
  }
  return [...matched.values()];
}

function smoothstep(a,b,value) {
  const u=Math.max(0,Math.min(1,(value-a)/(b-a)));
  return u*u*(3-2*u);
}

// One track per physical cone: remembered positions within a few centimetres of each other are the same cone.
// Each track keeps its running position over time, so a frame shows only what was known by then.
function coneTimeline(samples) {
  const tracks=[];
  let active=[];
  for (const sample of samples) {
    active=active.filter(track=>sample.time-track.last<=CONE_TRACK_GAP_S);
    const used=new Set();
    for (const cone of sample.rememberedCones) {
      const [x,y]=cone;
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      let best=null, bestDistance=CONE_MATCH_TRACK_M;
      for (const track of active) {
        if (used.has(track)) continue;
        const gap=Math.hypot(x-track.x,y-track.y);
        if (gap<bestDistance) {best=track;bestDistance=gap;}
      }
      if (!best) {
        best={id:tracks.length,x,y,count:0,last:sample.time,history:[]};
        tracks.push(best);
        active.push(best);
      }
      const weight=Math.min(best.count,15);
      best.x=(best.x*weight+x)/(weight+1);
      best.y=(best.y*weight+y)/(weight+1);
      best.count++;
      best.last=sample.time;
      used.add(best);
      const known=best.history.at(-1);
      if (best.count>=CONE_CONFIRM && (!known || Math.hypot(best.x-known.x,best.y-known.y)>.01 || sample.time-known.time>.5)) {
        best.history.push({time:sample.time,x:best.x,y:best.y});
      }
    }
  }
  return tracks.filter(track=>track.history.length);
}

// Optional recording columns: vehicles [[id,x,y,yaw]] and signals [[id,x,y,yaw,state,width,light]], odometry frame.
// light false: a stop line with no traffic light seen, drawn without the post.
function actorTracks(samples,column) {
  const tracks=new Map();
  for (const sample of samples) {
    for (const [id,x,y,yaw,state,width,light] of sample[column]??[]) {
      if (![x,y,yaw].every(Number.isFinite)) continue;
      if (!tracks.has(id)) tracks.set(id,[]);
      tracks.get(id).push({time:sample.time,x,y,yaw,state,width:Number.isFinite(width)?width:.7,light:light!==false});
    }
  }
  return [...tracks].map(([id,history])=>({id,history}));
}

// Wheel roll, steering and body motion of another vehicle from its own detections, in time order only.
function addVehicleMotion(history,wheelbase) {
  let distanceM=0, speed=0, accel=0, steer1=0, steer2=0;
  for (const [i,entry] of history.entries()) {
    const previous=history[i-1];
    const dt=previous?entry.time-previous.time:0;
    if (!previous || dt>REPLAY_GAP_S || dt<=0) {
      speed=accel=steer1=steer2=0;
    } else {
      const step=Math.hypot(entry.x-previous.x,entry.y-previous.y);
      distanceM+=step;
      const blend=1-Math.exp(-dt/.15);
      const newSpeed=speed+(step/dt-speed)*blend;
      accel+=((newSpeed-speed)/dt-accel)*(1-Math.exp(-dt/.2));
      speed=newSpeed;
      const yawRate=directionDelta(previous.yaw,entry.yaw)/dt;
      const steering=speed>.08?Math.max(-40,Math.min(40,-Math.atan(wheelbase*yawRate/speed)*180/Math.PI)):0;
      const steerBlend=1-Math.exp(-dt/STEERING_TAU_S);
      steer1+=(steering-steer1)*steerBlend;
      steer2+=(steer1-steer2)*steerBlend;
      entry.yawRate=yawRate;
    }
    entry.distanceM=distanceM;
    entry.speed=speed;
    entry.accelerationMps2=accel;
    entry.lateralAccelerationMps2=-speed*(entry.yawRate??0);
    entry.steeringDeg=Math.sign(steer2)*Math.min(14,Math.max(0,Math.abs(steer2)-1.5)*.55);
  }
}

function latestBefore(history,time) {
  const index=indexAt(history,time,entry=>entry.time);
  return index<0?null:history[index];
}

// 0 outside, 1 inside the tunnel, from the median frame interval over the last moments.
// flags: the car's own inside/outside per frame (live view), instead of guessing from the frame rate.
function tunnelState(times,flags=null) {
  const inside=[], levels=[];
  let low=0, ramp=0;
  for (const [i,time] of times.entries()) {
    if (flags) {
      inside.push(Boolean(flags[i]));
    } else {
      while (time-times[low]>TUNNEL_WINDOW_S) low++;
      const gaps=[];
      for (let j=Math.max(1,low+1); j<=i; j++) {
        const gap=times[j]-times[j-1];
        if (gap<=REPLAY_GAP_S) gaps.push(gap);
      }
      inside.push(gaps.length>=6 && median(gaps)>TUNNEL_FRAME_GAP_S);
    }
    const dt=i?Math.min(REPLAY_GAP_S,time-times[i-1]):0;
    ramp=inside[i]?Math.min(1,ramp+dt/TUNNEL_RAMP_S):Math.max(0,ramp-dt/TUNNEL_RAMP_S);
    levels.push(smoothstep(0,1,ramp));
  }
  return {inside,levels};
}

// Each pass through the tunnel: the path of the car from just before the detection to its exit.
function tunnelPasses(samples,inside) {
  const passes=[];
  let current=null;
  for (let i=0; i<=samples.length; i++) {
    const now=i<samples.length && inside[i];
    if (now && !current) {
      let first=i;
      while (first>0 && samples[i].time-samples[first-1].time<=TUNNEL_BACKFILL_S) first--;
      const from=samples[first].distanceM-TUNNEL_BACKFILL_M;
      while (first>0 && samples[first-1].distanceM>=from) first--;
      current={first,detect:i,start:samples[i].time};
      passes.push(current);
    }
    if (!now && current) {
      current.last=i-1;
      current.end=samples[i-1].time;
      current=null;
    }
  }
  for (const pass of passes) {
    pass.path=[];
    for (let i=pass.first; i<=pass.last; i++) {
      const point=samples[i].vehicleCenter;
      const last=pass.path.at(-1);
      if (!last || Math.hypot(point.x-last.x,point.y-last.y)>=TUNNEL_WALL_STEP_M) pass.path.push({...point,index:i});
    }
  }
  return passes;
}

function offsetSides(path,offset) {
  return [-1,1].map(side=>path.map((point,i)=>{
    const a=path[Math.max(0,i-1)], b=path[Math.min(path.length-1,i+1)];
    const length=Math.hypot(b.x-a.x,b.y-a.y)||1;
    return {x:point.x-side*(b.y-a.y)/length*offset,y:point.y+side*(b.x-a.x)/length*offset};
  }));
}

// live: frames carry a 16th column, inside the tunnel (true/false), from the car itself.
export function createRecordedDrive({geometry,frames,cones=[],rawGeometry=false,live=false}) {
  const {wheelbase,vehicle_length,rear_overhang,cone_size}=geometry;
  const centerOffset=vehicle_length/2-rear_overhang-wheelbase;
  const scale=4.55/vehicle_length;
  if (!Number.isFinite(scale) || scale<=0 || !frames.length) throw new Error('기록의 차량 치수 또는 프레임이 올바르지 않습니다.');

  const timeOf=sample=>sample.time;
  const samples=frames.map(([time,x,y,yaw,speed,yawRate,state,mode,left,right,center,plan,rememberedCones,vehicles,signals,inTunnel])=>({
    time,pose:{x,y,yaw},speed:Math.max(0,speed),yawRate,state,mode,left,right,center,plan,rememberedCones,vehicles,signals,inTunnel,
  }));
  if (samples.some((sample,i)=>!Number.isFinite(sample.time) || (i && sample.time<=samples[i-1].time))) {
    throw new Error('Driving timestamps must be increasing');
  }
  const times=samples.map(timeOf);
  const duration=times.at(-1);
  const tracks=coneTracks(cones);
  const vehicleTracks=actorTracks(samples,'vehicles'), signalTracks=actorTracks(samples,'signals');
  for (const track of vehicleTracks) addVehicleMotion(track.history,wheelbase);
  // Before the loop below turns the recorded lines into odometry polylines.
  const planDisplay=displayPlans(samples);
  for (const name of LINE_NAMES) {
    if (rawGeometry) {
      for (const sample of samples) {
        const points=worldLine(sample[name],sample.pose);
        sample[name]={points,opacity:points.length>=2?1:0};
      }
      continue;
    }
    // A free-path interval is a hard break, including for the two-sided filter.
    let first=0;
    while (first<samples.length) {
      const free=name!=='plan' && samples[first].mode==='free';
      let end=first+1;
      while (end<samples.length && (name==='plan' || (samples[end].mode==='free')===free)) end++;
      const group=samples.slice(first,end);
      if (free) {
        for (const sample of group) sample[name]={points:[],opacity:0};
      } else {
        const world=group.map(sample=>worldLine(sample[name],sample.pose));
        const groupTimes=times.slice(first,end);
        const spatial=filterLane(world,groupTimes,name==='plan'?.27:undefined);
        const filtered=name==='plan'?spatial:stabilizeBoundary(spatial,groupTimes,{causal:true});
        let previous=[];
        for (const [i,sample] of group.entries()) {
          sample[name]=filtered[i];
          if (name==='left'||name==='right') {
            sample[name].previous=previous;
            const stitched=withHistory(previous,filtered[i],sample.pose);
            // Preserve the last world observation while an unseen edge passes the axle.
            if (filtered[i].points.length) previous=stitched.points;
          }
        }
      }
      first=end;
    }
  }
  const displayEdges=rawGeometry?{
    left:displayBoundary(samples,times,'left'),right:displayBoundary(samples,times,'right'),
  }:null;

  for (const [index,sample] of samples.entries()) {
    sample.coneSource=sample.rememberedCones;
    sample.rememberedCones=rawGeometry
      ? sample.rememberedCones.map(([x,y],id)=>({x,y,id}))
      : matchCones(sample.rememberedCones,tracks);
    [sample.vehicleCenter]=worldLine([[centerOffset,0]],sample.pose);
    const previous=samples[Math.max(0,index-1)];
    const dt=sample.time-previous.time;
    sample.distanceM=(previous.distanceM??0)+(previous.speed+sample.speed)/2*dt;
    // Frame rate and acceleration over the last moments only.
    const start=Math.max(0,indexAt(samples,sample.time-.5,timeOf));
    sample.fps=index>start?(index-start)/(sample.time-samples[start].time):0;
    const before=samples[Math.max(0,indexAt(samples,sample.time-.14,timeOf))];
    sample.acceleration=sample.time>before.time?(sample.speed-before.speed)/(sample.time-before.time):0;
    sample.steeringDeg=sample.speed>.08 ? -Math.atan(wheelbase*sample.yawRate/sample.speed)*180/Math.PI : 0;
    const center=sample.center.points.map(point=>toView(point,sample.pose,centerOffset));
    const near=atFrontDistance(center,-centerOffset+.16) ?? atFrontDistance(center,-centerOffset+.28);
    sample.lateralErrorM=near===null || sample.center.opacity<.5 ? null : -near;
    sample.laneWidth=sample.left.opacity<.5 || sample.right.opacity<.5 ? null : laneWidth(
      sample.left.points.map(point=>toView(point,sample.pose,centerOffset)),
      sample.right.points.map(point=>toView(point,sample.pose,centerOffset)),
      -centerOffset,
    );
  }
  const vehicleMotion=causalVehicleMotion(samples);
  const shownCones=coneTimeline(samples.map(sample=>({time:sample.time,rememberedCones:sample.coneSource})));
  const {inside:inTunnel,levels:tunnel}=tunnelState(times,live?samples.map(sample=>sample.inTunnel):null);
  const passes=tunnelPasses(samples,inTunnel);

  // Walls as known at a sample: the path driven so far in the pass, and a short straight guess ahead while inside.
  const wallCache=new Map();
  function passWalls(pass,index) {
    const upto=Math.min(index,pass.last);
    const cached=wallCache.get(pass);
    if (cached?.upto===upto) return cached.walls;
    const path=pass.path.filter(point=>point.index<=upto);
    const here=samples[upto].vehicleCenter;
    path.push({...here});
    if (index<=pass.last) {
      const heading=vehicleMotion[upto].bodyHeading;
      for (let ahead=TUNNEL_WALL_STEP_M; ahead<=TUNNEL_AHEAD_M+.001; ahead+=TUNNEL_WALL_STEP_M) {
        path.push({x:here.x+Math.cos(heading)*ahead,y:here.y+Math.sin(heading)*ahead});
      }
    }
    const walls=path.length>=3?offsetSides(smoothCurve(path,24),TUNNEL_WALL_OFFSET_M):[];
    wallCache.set(pass,{upto,walls});
    return walls;
  }

  function frameAt(time) {
    time=Math.max(0,Math.min(duration,time));
    const index=indexAt(samples,time,timeOf);
    const a=samples[index],b=samples[index+1]??a;
    const gap=b.time-a.time;
    const weight=gap<=0 || (rawGeometry&&gap>REPLAY_GAP_S)?0:(time-a.time)/gap;
    const pose={
      x:mix(a.pose.x,b.pose.x,weight),
      y:mix(a.pose.y,b.pose.y,weight),
      yaw:a.pose.yaw+directionDelta(a.pose.yaw,b.pose.yaw)*weight,
    };
    const from=vehicleMotion[index],to=vehicleMotion[index+1]??from;
    const displayYaw=from.camera+directionDelta(from.camera,to.camera)*weight;
    const bodyYaw=from.bodyHeading+directionDelta(from.bodyHeading,to.bodyHeading)*weight;
    const local=point=>toView(point,pose,centerOffset);
    const boundaries={};
    for (const name of LINE_NAMES) {
      const edges=displayEdges?.[name];
      if (edges) {
        const display=displayLineAt(edges,index,time-a.time,gap,weight,DISPLAY_LANE_HOLD_S);
        boundaries[name]={points:display.points.map(point=>{
          const view=local(point);
          const strength=Math.min(1,Math.max(0,view.z+DISPLAY_LANE_REAR_M));
          return {...view,strength};
        }),opacity:display.opacity};
        continue;
      }
      const lane=name!=='plan';
      const freeTransition=(a.mode==='free')!==(b.mode==='free');
      const next=lane && freeTransition?a:b;
      let line=rawGeometry?a[name]:blendLine(a[name],next[name],weight);
      if (a[name].previous) line=withHistory(a[name].previous,line,pose);
      boundaries[name]={points:line.points.map((p,i)=>({
        ...local(p),strength:i<line.historyCount?1:(line.liveOpacity??1),
      })),opacity:line.opacity};
    }
    const speedMps=mix(a.speed,b.speed,weight), yawRate=mix(from.yawRate,to.yawRate,weight);
    const candidates=[];
    for (const track of shownCones) {
      const shown=track.history[0].time;
      if (time<shown) continue;
      const known=latestBefore(track.history,time);
      const unseen=time-known.time;
      if (unseen>CONE_KEEP_S) continue;
      const point=local(known);
      if (point.z<-CONE_KEEP_BEHIND_M || point.z>CONE_VIEW_AHEAD_M || Math.abs(point.x)>3) continue;
      const scale=smoothstep(shown,shown+CONE_GROW_S,time)
        *(1-smoothstep(CONE_KEEP_S-1,CONE_KEEP_S,unseen))
        *smoothstep(-CONE_KEEP_BEHIND_M,-CONE_KEEP_BEHIND_M+1,point.z);
      if (scale>.01) candidates.push({...point,id:track.id,type:'cone',scale,seen:known.time});
    }
    // The car can remember one cone twice; show the most recently seen one.
    candidates.sort((p,q)=>q.seen-p.seen);
    const obstacles=[];
    for (const cone of candidates) {
      if (obstacles.every(other=>Math.hypot(other.x-cone.x,other.z-cone.z)>=CONE_SAME_M)) obstacles.push(cone);
    }
    const tunnelLevel=tunnel[index];
    const tunnelView={walls:[]};
    for (const pass of passes) {
      if (index<pass.detect || time>pass.end+TUNNEL_KEEP_S) continue;
      const rise=smoothstep(pass.start,pass.start+TUNNEL_RISE_S,time);
      for (const wall of passWalls(pass,index)) tunnelView.walls.push({points:wall.map(local),rise});
    }
    // The latest detection at or before this time, blended toward the next frame like everything else.
    function actorsAt(trackList,hold) {
      const shown=[];
      for (const {id,history} of trackList) {
        const index=indexAt(history,time,entry=>entry.time);
        if (index<0) continue;
        const last=history[index], next=history[index+1];
        const age=time-last.time;
        if (age>hold) continue;
        let x=last.x,y=last.y,yaw=last.yaw,u=0;
        if (next && next.time-last.time<=REPLAY_GAP_S) {
          u=age/(next.time-last.time);
          x=mix(x,next.x,u);
          y=mix(y,next.y,u);
          yaw+=directionDelta(yaw,next.yaw)*u;
        }
        const point=local({x,y});
        // Lost detections fade over the last part of the hold.
        const lost=next && next.time-last.time<=REPLAY_GAP_S ? 0 : age;
        const opacity=smoothstep(history[0].time,history[0].time+ACTOR_FADE_IN_S,time)
          *(1-smoothstep(hold*.6,hold,lost));
        const motion={};
        for (const key of ['distanceM','steeringDeg','accelerationMps2','lateralAccelerationMps2']) {
          if (Number.isFinite(last[key])) motion[key]=next&&Number.isFinite(next[key])&&u>0?mix(last[key],next[key],u):last[key];
        }
        shown.push({...point,...motion,id,yaw:directionDelta(pose.yaw,yaw),state:last.state,width:last.width,light:last.light,opacity});
      }
      return shown;
    }
    const vehicles=actorsAt(vehicleTracks,VEHICLE_HOLD_S);
    const signals=actorsAt(signalTracks,SIGNAL_HOLD_S).filter(signal=>signal.z>-SIGNAL_KEEP_BEHIND_M).map(signal=>({
      ...signal,opacity:signal.opacity*smoothstep(-SIGNAL_KEEP_BEHIND_M,-SIGNAL_KEEP_BEHIND_M+1,signal.z),
    }));
    const centerline=boundaries.center.points;
    const lookaheadM=boundaries.plan.points.reduce((sum,p,i,path)=>i?sum+Math.hypot(p.x-path[i-1].x,p.z-path[i-1].z):0,0);
    const displayPlan=displayLineAt(planDisplay,index,time-a.time,gap,weight,DISPLAY_PLAN_HOLD_S);
    const planPreview={points:displayPlan.points.map(local),opacity:displayPlan.opacity};
    const trail=[{x:0,z:0}];
    let trailLength=0;
    for (let i=index; i>=Math.max(0,index-600); i--) {
      if (i<index&&samples[i+1].time-samples[i].time>REPLAY_GAP_S) break;
      const point=local(samples[i].vehicleCenter), last=trail.at(-1);
      const distance=Math.hypot(point.x-last.x,point.z-last.z);
      if (distance<.035) continue;
      trailLength+=distance;
      if (trailLength>6) break;
      trail.push(point);
    }
    trail.reverse();
    return {
      boundaries, centerline, obstacles, vehicles, signals, lookaheadM, speedMps, trail, planPreview, tunnelLevel, tunnelView,
      autonomous:a.state==='DRIVING'||a.state==='STOPPING',
      distanceM:mix(a.distanceM,b.distanceM,weight),
      laneWidth:a.mode==='free'?null:lerpOptional(a.laneWidth,b.laneWidth,weight),
      lateralErrorM:a.mode==='free'?null:lerpOptional(a.lateralErrorM,b.lateralErrorM,weight),
      accelerationMps2:mix(a.acceleration,b.acceleration,weight),
      lateralAccelerationMps2:-speedMps*yawRate,
      steeringDeg:mix(from.steering,to.steering,weight),
      inferenceFps:mix(a.fps,b.fps,weight),
      visualMotion:{
        roadYaw:directionDelta(displayYaw,pose.yaw),
        bodyYaw:directionDelta(displayYaw,bodyYaw),
        steeringDeg:mix(from.steeringDeg,to.steeringDeg,weight),
      },
      inferenceMs:null, sequence:index+1,
      viewYawDeg:0, headingErrorDeg:0,
      maneuver:[STATE_LABEL[a.state]??a.state,MODE_LABEL[a.mode]??a.mode,
        signals.some(signal=>signal.z>0&&signal.state==='red'&&signal.opacity>.5)&&'적색 신호',
        vehicles.some(vehicle=>vehicle.z>0&&vehicle.z<3&&Math.abs(vehicle.x)<.3&&vehicle.opacity>.5)&&'선행차 추종',
      ].filter(Boolean).join(' · ')||'—',
    };
  }

  const vehicleWidthM=geometry.vehicle_width??.30;
  return {duration,scale,vehicleWidthM,coneHeight:cone_size*scale,frameAt};
}

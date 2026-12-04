const GAP_M = .24;
const SAMPLE_STEP_M = .04;
const MAX_MATCH_M = .26;
export const MAX_LANE_AGE = .28;

export function distance(a, b) {
  return Math.hypot(b.x-a.x, b.y-a.y);
}

export function mix(a, b, weight) {
  return a+(b-a)*weight;
}

export function resample(points, count) {
  const lengths = [0];
  for (let i=1; i<points.length; i++) {
    lengths.push(lengths[i-1]+distance(points[i-1],points[i]));
  }
  const length = lengths.at(-1);
  if (points.length<2 || length<.001) return [];
  const samples = count ?? Math.ceil(length/SAMPLE_STEP_M)+1;
  let segment = 1;
  return Array.from({length:samples}, (_,i)=>{
    const s=length*i/(samples-1);
    while (segment<lengths.length-1 && lengths[segment]<s) segment++;
    const fraction = (s-lengths[segment-1])/(lengths[segment]-lengths[segment-1] || 1);
    const a=points[segment-1], b=points[segment];
    return {x:mix(a.x,b.x,fraction), y:mix(a.y,b.y,fraction)};
  });
}

function smoothSpatial(points, maxGap, passes) {
  let primary=[];
  let primaryLength=0;
  let strip = [];
  let stripLength=0;
  for (const point of points) {
    const previous = strip.at(-1);
    const gap = previous ? distance(previous,point) : 0;
    if (gap>maxGap) {
      if (stripLength>primaryLength) {primary=strip;primaryLength=stripLength;}
      strip=[point];
      stripLength=0;
    } else if (!previous||gap>.008) {
      strip.push(point);
      stripLength+=gap;
    }
  }
  if (stripLength>primaryLength) primary=strip;

  return smoothCurve(primary,passes);
}

export function smoothCurve(points,passes) {
  let sampled=resample(points);
  for (let i=0; i<passes; i++) sampled=smoothPass(sampled);
  return sampled;
}

function smoothPass(sampled) {
  const weights = [1,3,6,9,11,9,6,3,1];
  return sampled.map((point,i)=>{
    if (i===0 || i===sampled.length-1) return point;
    let x=0, y=0, total=0;
    for (let offset=-4; offset<=4; offset++) {
      const neighbor=sampled[i+offset];
      if (!neighbor) continue;
      const weight=weights[offset+4];
      x+=neighbor.x*weight;
      y+=neighbor.y*weight;
      total+=weight;
    }
    return {x:x/total,y:y/total};
  });
}

// Match only nearby segments with a compatible direction in odometry space.
// Correct across the line so forward motion never pulls a new detection backward.
function priorOffset(point, tangent, prior) {
  let best = MAX_MATCH_M**2;
  let offset;
  for (let i=1; i<prior.length; i++) {
    const a=prior[i-1], b=prior[i], dx=b.x-a.x, dy=b.y-a.y;
    const length=Math.hypot(dx,dy);
    if (length<.001 || (dx*tangent.x+dy*tangent.y)/length<.65) continue;
    const projection=((point.x-a.x)*dx+(point.y-a.y)*dy)/length**2;
    if (projection<0 || projection>1) continue;
    const x=a.x+projection*dx-point.x, y=a.y+projection*dy-point.y;
    const squared=x*x+y*y;
    if (squared>=best) continue;
    best=squared;
    offset=-x*tangent.y+y*tangent.x;
  }
  return offset;
}

export function filterLane(observations, times, maxGap=GAP_M, {hold=MAX_LANE_AGE,resetGap=Infinity,passes=1}={}) {
  let history=[];
  let lastSeen=-Infinity;
  return observations.map((points,index)=>{
    const present=times[index];
    if (index&&present-times[index-1]>resetGap) {
      history=[];
      lastSeen=-Infinity;
    }
    const measured=smoothSpatial(points,maxGap,passes);
    const age=present-lastSeen;
    if (!measured.length) {
      const opacity=Math.max(0,1-age/hold);
      return {points:opacity>0?history:[],opacity};
    }
    if (age<hold && history.length) {
      const keep=Math.exp(-age/.105);
      history=measured.map((point,i)=>{
        const before=measured[Math.max(0,i-1)], after=measured[Math.min(measured.length-1,i+1)];
        const length=distance(before,after);
        if (length<.001) return point;
        const tangent={x:(after.x-before.x)/length,y:(after.y-before.y)/length};
        const offset=priorOffset(point,tangent,history);
        if (offset===undefined) return point;
        const correction=offset*keep;
        return {x:point.x-tangent.y*correction,y:point.y+tangent.x*correction};
      });
    } else {
      history=measured;
    }
    lastSeen=present;
    return {points:history,opacity:1};
  });
}

// Average corresponding arc fractions of nearby frames, which also stabilizes the visible start and end of each edge.
// causal: only earlier frames, as a live view would have them.
export function stabilizeBoundary(lines,times,{window=.36,sigma=.13,skipMissing=false,causal=false}={}) {
  const count=65;
  const curves=lines.map(line=>line.opacity===1?resample(line.points,count):[]);
  let last=[];
  let visibility=1;
  let lastDetectionVisibility=1;
  return lines.map((line,i)=>{
    if (!curves[i].length) {
      visibility=lastDetectionVisibility*line.opacity;
      return {points:visibility>0?last:[],opacity:visibility};
    }
    const elapsed=i?times[i]-times[i-1]:0;
    visibility=mix(visibility,1,1-Math.exp(-elapsed/.085));
    lastDetectionVisibility=visibility;
    const sum=curves[i].map(p=>({...p}));
    let total=1;
    for (const direction of causal?[-1]:[-1,1]) {
      for (let j=i+direction; j>=0 && j<lines.length; j+=direction) {
        const dt=Math.abs(times[j]-times[i]);
        if (dt>window) break;
        if (!curves[j].length) {
          if (skipMissing) continue;
          break;
        }
        // Ignore a detached detection at another location.
        if (distance(curves[i][0],curves[j][0])>.6) continue;
        const weight=Math.exp(-.5*(dt/sigma)**2);
        for (let k=0;k<count;k++) {
          sum[k].x+=curves[j][k].x*weight;
          sum[k].y+=curves[j][k].y*weight;
        }
        total+=weight;
      }
    }
    last=sum.map(p=>({x:p.x/total,y:p.y/total}));
    return {points:last,opacity:visibility};
  });
}

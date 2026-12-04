// 콘 잔상: 받은 콘 위치(odom)를 화면 쪽에서 이어 붙여, 몇 프레임 안 보여도 바로 사라지지 않게 한다.
// 가까운 관측은 같은 콘으로 합치고 위치는 천천히 따라가, 매 프레임 조금씩 흔들리는 위치가 다른 콘으로 갈라지지 않게 한다.
export const CONE_AFTERIMAGE_S = 1;   // 마지막으로 본 뒤 이만큼 더 보여 준다
export const CONE_MERGE_M = .3;       // 이 거리 안의 관측은 같은 콘
export const CONE_FOLLOW = .3;        // 새 관측 쪽으로 옮기는 비율 (관측마다)

export function createConeAfterimage({keepS = CONE_AFTERIMAGE_S, mergeM = CONE_MERGE_M, follow = CONE_FOLLOW} = {}) {
  let cones = [];
  return {
    // points: 이번 프레임의 콘 [[x, y], ...] (odom), time: 프레임 시각 (s). 돌려주는 것: 잔상까지 포함한 콘 [[x, y], ...]
    update(points, time) {
      const used = new Set();
      for (const [x, y] of points) {
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        let best = null, bestDistance = mergeM;
        for (const cone of cones) {
          if (used.has(cone)) continue;
          const distance = Math.hypot(cone.x-x, cone.y-y);
          if (distance<bestDistance) { best = cone; bestDistance = distance; }
        }
        if (best) {
          best.x += (x-best.x)*follow;
          best.y += (y-best.y)*follow;
          best.seen = time;
        } else {
          best = {x, y, seen:time};
          cones.push(best);
        }
        used.add(best);
      }
      cones = cones.filter(cone => time-cone.seen<=keepS && time>=cone.seen-1);
      return cones.map(cone => [cone.x, cone.y]);
    },
    reset() {
      cones = [];
    },
  };
}

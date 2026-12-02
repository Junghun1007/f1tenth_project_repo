# 경로 비교 재생 (log_replay)

주행 녹화(frames.csv, cone_obs.csv, params.yaml, param_changes.csv, meta.json)를 **이 저장소의 지금 auto_control 코드**로 다시 계획해서 보여 줍니다.
옛 `tools/log_replay`(1113ML 체크아웃, f23d766 스냅샷 + 패치)를 대신합니다. 소스를 직접 빌드하므로 차량 코드와 어긋나지 않습니다. 소스가 바뀌면 다음 재계산 때 다시 빌드합니다.

```bash
python3 src/auto_control/tools/log_replay/server.py --logs ~/Desktop/디자인프로젝트/driving_log_local --open
```

기본 포트는 8766입니다. 옛 도구의 기본 포트 8765와 겹치지 않습니다.

## 프레임마다 하는 일

`ControlLoop::on_lane`과 같은 순서로 실행합니다.

1. 경계 관측 (`BoundaryReturn::observe`). DRIVING이고 녹화의 meta에서 boundary_return이 켜져 있을 때만 합니다.
2. 복귀 계획을 세웁니다.
3. 기본 계획 (`AvoidancePlanner::plan`)을 세웁니다.
4. 새 경로를 따라갈 수 없으면 직전 경로를 최대 0.5 s 유지합니다.

이 과정을 두 번 돌립니다.

- **base**: 지금 차량과 같은 계획입니다. `plan.side_clearance`는 녹화 설정과 상관없이 끔으로 둡니다.
- **방향 기준**: `plan.side_clearance`를 켠 계획입니다. ③ 차선 밖 단계에서 피하는 쪽(바깥) 콘은 `plan.free_soft_clearance_outer`로 붙고,
  경로와 차선 중앙 사이(지나치는 장애물) 콘은 `plan.free_soft_clearance_inner`로 넓게 둡니다.

## 지표

**간격**은 계획 경로 위에 차체 사각형을 놓았을 때 콘까지의 최소 거리(근사)입니다.

- 경로는 제어기처럼 앞쪽 거리 순으로 정렬하고, 앞차축 앞 1.5 m만 봅니다.
- 음수이면 겹친다는 뜻입니다.
- 콘은 경로마다 둘로 나눠 잽니다.
  - ③에서 피하는 방향이 있으면: 경로의 피하는 쪽 편 = 바깥 콘, 반대편 = 안쪽 콘. 유도 경로처럼 양쪽이 콘 줄인 통로에서도 맞게 나뉩니다.
  - 피하는 방향이 없으면: 경로와 차선 중앙 사이 = 안쪽 콘, 나머지 = 바깥 콘.

## 명령줄로만 돌리기

```bash
replay_planner <녹화 폴더> [key=value ...] [c.key=value ...]
replay_planner --params <녹화 폴더>
```

- 첫 번째 형식은 프레임마다 JSON 한 줄을 냅니다.
  - `key=value`는 base와 방향 기준 둘 다에 적용됩니다.
  - `c.key=value`는 방향 기준 계획에만 적용됩니다.
- 두 번째 형식은 녹화 당시 값으로 채운 파라미터 목록을 냅니다.

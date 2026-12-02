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

- **base**: 지금 차량과 같은 계획입니다. `plan.age_clearance`는 녹화 설정과 상관없이 끔으로 둡니다.
- **C안**: `plan.age_clearance`를 켠 계획입니다. ③ 차선 밖 단계에서 콘마다 관측 나이로 권장 여유를 정합니다.
  - 방금 본 콘은 `plan.free_soft_clearance`를 씁니다.
  - `plan.clearance_age_sec` 넘게 안 보인 기억 콘은 `plan.free_soft_clearance_memory`를 씁니다.
  - 그 사이 나이는 선형으로 섞습니다.
  - 콘 나이는 cone_obs.csv에서 복원합니다. 기억 콘에서 0.1 m 안에 있는 관측 가운데 가장 최근 것을 씁니다.

## 지표

**간격**은 계획 경로 위에 차체 사각형을 놓았을 때 콘까지의 최소 거리(근사)입니다.

- 경로는 제어기처럼 앞쪽 거리 순으로 정렬하고, 앞차축 앞 1.5 m만 봅니다.
- 음수이면 겹친다는 뜻입니다.
- 콘은 둘로 나눠 잽니다.
  - 보인 콘: 나이가 기준 시간보다 짧은 콘
  - 기억 콘: 기준 시간 이상 안 보인 콘

## 명령줄로만 돌리기

```bash
replay_planner <녹화 폴더> [key=value ...] [c.key=value ...]
replay_planner --params <녹화 폴더>
```

- 첫 번째 형식은 프레임마다 JSON 한 줄을 냅니다.
  - `key=value`는 base와 C안 둘 다에 적용됩니다.
  - `c.key=value`는 C안에만 적용됩니다.
- 두 번째 형식은 녹화 당시 값으로 채운 파라미터 목록을 냅니다.

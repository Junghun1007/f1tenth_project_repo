# auto_control — 자동 주행

차선 추종 + 콘 기억·회피 + 신호등 정지 + 앞차 추종 + duty-only 속도 제어 + 브라우저 GUI.
주행 판단부는 `cone_drive_test`에서 실차 검증한 코드를 옮겨 왔다(파일 첫 줄에 출처). `cone_drive_test` 패키지를 지워도
빌드·실행에 영향이 없다. 설계: `docs/superpowers/specs/2026-11-20-auto-control-cone-integration-design.md`

## 구성

```
[bev_processor_container (한 프로세스, 영상·깊이·차선 결과를 복사 없이 공유)]
 bev_processor  시작 측정(카메라 높이·roll·pitch) → 카메라 장착값 공유
 camera_driver  OAK CAM_A NV12 1280×800 70fps + IMU 영상 안정화 + 스테레오 깊이(CAM_A 정렬 640×400, 30fps)
   ├─ BEV(CUDA) → line_detactor(차선 Fast-SCNN) → LaneResult(중앙선·차선 경계·정지선 거리)
   └─ 직접 전달 NV12
 auto_control::AutoDriveNode (src/drive/auto_drive_node.cpp)
   ├ 검출 스레드: 최신 프레임만, 평균 40fps(yolo.max_fps) — YOLO11n-seg FP16(con/truck/sedan/traffic_light)
   │    신호등: 화면 전체 추론, 점수 가장 높은 신호등 박스의 HSV 색 / 콘·차량: 하단 ROI 안, 박스 안 깊이 → 위치
   ├ 제어: LaneResult마다 콘 기억 → Frenet 회피 계획·롤아웃 → 신호등 정지·앞차 추종 속도 상한 → Stanley·duty-only → 상태기계
   ├ 웹: http://<jetson-ip>:8765 (SSE 텔레메트리, BEV 원본·카메라 MJPEG은 켰을 때만)
   └ 출력: /auto_drive/auto/{duty,brake_current,servo_position}
 (tunnel_enabled:=true) shared_ir_bev · ir_line_detactor · TunnelLaneSelector

[safety_node (Python)] /vesc/*의 유일한 발행자. MANUAL로 시작(조이스틱 수동 주행) → [주행 시작] 승인 시 AUTO
[vesc_bridge] [vehicle_dynamics_monitor] [joy_initializer]
```

## 연산 구조 (오린 나노 8GB 기준으로 정리)

- **영상은 프로세스 밖으로 나가지 않는다**: 카메라·BEV·차선·YOLO·주행 컴포넌트가 한 컨테이너. 프로세스 사이로는 작은 메시지만 오간다
- **원본 GPU 업로드 1회** (`perception.yaml` `gpu_shared_upload_enabled`): camera_driver가 원본 NV12를 GPU 버퍼 풀에 한 번 올리고
  BEV(bev_processor)와 YOLO가 같은 버퍼를 읽는다 (전에는 BEV용 호스트 크롭 복사 + BEV 업로드 + YOLO 업로드).
  신호등 색 판정과 웹 카메라 보기만 같은 시각의 호스트 프레임을 쓴다. 풀이 바쁘거나 실패하면 그 프레임만 예전 경로
- **터널 OAK 부하**: RGB 솎기 장치 Script 게이트를 없애고 호스트에서 버림 (스테레오 게이트는 유지: 터널 안에서 StereoDepth를 쉬게 함), IR 왜곡 보정은 IR BEV LUT에 합침.
  `camera_config.yaml`의 `tunnel.ir_resolution`(800p|400p): 왼쪽 흑백 센서를 깊이와 같이 써서 800p면 터널 밖에서도 센서가 800p로 돈다
- **터널 TCN**: camera_driver가 프레임 통계 7개를 C++로 계산해 `/tunnel/rgb_stats`로 보낸다 (전에는 원본 1.5 MB × 30 Hz를 Python 프로세스로)
- **콜백 그룹**: IMU(400 Hz) · 차량 입력 · 차선 제어 · 상태 · 웹을 나눠 회피 계획 중에도 IMU 요레이트가 밀리지 않는다
- **웹 카메라 보기**: 변환·그리기·JPEG 인코딩을 검출 스레드 밖에서 (켜도 검출 FPS 그대로)
- **메시지 패키지**: `LaneResult`는 `line_detactor_msgs` (auto_control은 CUDA 패키지 없이 메시지만 의존)

## 빌드·실행 (Jetson, 워크스페이스 루트)

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-up-to vehicle_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

ros2 launch vehicle_bringup auto_drive.launch.py                  # 자동 주행 모드
ros2 launch vehicle_bringup auto_drive.launch.py mode:=detect     # 검출 테스트 (자동 명령 없음, 조이스틱 수동 주행)
ros2 launch vehicle_bringup auto_drive.launch.py tunnel_enabled:=true
# 옵션: speed_mps:=1.0  drive_params_file:=<yaml>  web_port:=8765  vehicle_namespace:=autopilot03
#       vesc_port:=/dev/ttyTHS1  joy_enabled:=false  preview_enabled:=true(Jetson 차선 창)
```

브라우저로 `http://<jetson-ip>:8765`를 연다. 인증이 없으므로 차량 전용 네트워크에서만 쓴다.
수동 주행 launch, cone_drive_test 등 OAK·VESC를 쓰는 다른 실행은 끈다.

## 이탈 경계로 복귀

`boundary_return:=true`로 RGB 차선에서 실험 기능을 켭니다. 기본값은 `false`이며,
명시적으로 끄려면 `boundary_return:=false`를 지정합니다.

```bash
ros2 launch vehicle_bringup auto_drive.launch.py \
  tunnel_enabled:=true \
  tunnel_valid_handover:=true \
  corner_plan:=false \
  speed_mps:=1.5 \
  min_speed_mps:=0.9 \
  erpm_source:=can \
  boundary_return:=true
```

이탈하기 전부터 좌우 경계를 월드 좌표로 따로 추적합니다. 검출 라벨이 바뀌면 관측된 선의
위치와 진행 방향을 비교해 좌우를 복원하고, 그 안쪽 중앙선을 기존 회피 계획에 사용합니다.
복귀 후보는 콘 충돌 검사와 앞뒤 차축의 복귀 조건을 통과했을 때 적용합니다. 복귀 후보가
검사를 통과하지 못해도 기본 플래너는 검출 라벨이 아니라 좌우를 복원한 차선으로 계획합니다
(차선 밖에서 한쪽 선만 보일 때 라벨대로 중앙선을 세우면 도로 밖으로 꺾입니다).
경계 기록이 짧아(1.1 s) 선을 못 맞추면, 기억한 원래 도로 중앙선(3 s)에서 그 선의 옆 위치와
방향으로 좌우를 정합니다. 차선 밖에서 선이 하나도 안 보이면 기억한 도로 중앙선을 그 방향으로
이어 붙여 복귀합니다(`boundary_return_decision` = `remembered`). 잘려서 짧아진 중앙선도
계획 거리까지 이어 붙입니다. IR과 활성 경로 고정 구간에서는 기본 플래너를 사용합니다.

- 이탈 방향: 두 선을 함께 본 도로(1.1 s)뿐 아니라 마지막으로 본 선의 도로(3 s)로도 판정합니다.
  유도 경로에서 감속하며 천천히 나가면 두 선을 본 지 1.1 s가 지나 이탈 방향이 정해지지 않았고,
  그동안 한쪽 선만 보이면 검출 라벨 그대로의 중앙선으로 계획이 튀었습니다.
- 짧은 선(0.35 m 미만)이나 앞쪽 멀리(0.8 m 너머)서만 보이는 선은 방향을 믿기 어렵습니다.
  기억한 도로의 방향을 쓰고 선에서는 옆 위치만 가져옵니다(어긋남 0.2 m 이내일 때).
- 두 선이 다 보이면 기준 선은 길이에서 차 앞쪽에 비어 있는 거리를 뺀 값이 큰 쪽입니다.
- 웹 화면의 차선은 고친 차선이 있으면 그것(계획에 넘긴 차선)을 그립니다. 검출기 원본 라벨은
  차선 밖에서 바뀌어 보여, 계획은 그대로인데 화면의 차선만 점프하는 것처럼 보였습니다.

- 차선 이탈 중(`plan.depart_hug`)에는 플래너가 나간 쪽 콘 줄에 붙어 가며, 그동안은 차선이 둘 다 보여도 복귀하지 않고
  이탈 방향도 풀지 않습니다(`boundary_return_decision` = `guided`). 나간 쪽 차선 관측과 도로 기억은 이탈이 끝날 때까지
  오도메트리로 유지합니다. 줄이 끝난 뒤에는 중앙선과의 거리가 이탈 중 가장 먼 값보다 0.03 m 넘게 가까워질 때만
  복귀하고, 그 전에는 기본 플래너 경로를 씁니다(`hold`).

boundary_return과 관계없이, 새 경로가 0.3 m보다 짧아 따라갈 수 없으면(코너에서 잘린 차선 등)
직전 경로가 앞에 남아 있는 동안 최대 0.5 s 그대로 씁니다. 예전에는 이때 목표 속도가 0이 되어
달리던 속도에서 비상 제동이 걸렸습니다.

녹화로 다시 확인: `boundary_replay <녹화 폴더> [출력.csv]` (호스트 빌드의 도구). 프레임마다
판정, 계획에 넘긴 좌우 차선, 최종 경로와 그 경로를 따라갈 수 있는지를 적습니다.
`REPLAY_CONE_SHIFT="dx dy"`로 콘 위치를 옮겨 볼 수 있습니다.

폐루프 시뮬레이션: `boundary_sim <params.yaml 폴더> side offset ramp hold start curvature gap seed
[--speed v] [--drop p] [--trace 파일]`, 또는 주행 녹화의 구간으로
`boundary_sim --log <녹화 폴더> t_from t_to seed [--end x,y] [--drop-recorded-overlap] [--set key=value]`. 가상 도로에 콘 통로(유도 경로)를 놓고,
카메라에 보이는 차선·콘(앞 콘에 가림, 놓침, 잡음)만으로 같은 순서로 계획해 실제 조향 법칙으로
따라갑니다. 차선이 하나만 보이면 검출기처럼 차 기준 위치로 라벨을 붙입니다. 출력은 계획 차선이
실제 차선과 0.3 m 넘게 어긋난 프레임(`wrong`, 경계 판정이 있던 프레임은 `wrongE`), 점프, 콘 충돌,
멈춤, 복귀 여부입니다. `--hide-inner r`은 통로의 차선 쪽 콘을 r(m)보다 가까워질 때까지 못 보게 하고,
`--no-guard`는 위의 복귀 막기(`guided`/`hold`)를 끕니다.
녹화 모드는 깨끗한 프레임의 차선 중앙값으로 도로를, 중거리(0.45 ~ 1.5 m) 검출을 모아 콘을 만들고, t_from의 녹화 자세에서
출발해 t_to의 녹화 위치(또는 `--end`)를 지나면 끝냅니다. `--drop-recorded-overlap`은 녹화 차가 차체로 덮고 지나간
(위치가 틀린) 콘을 뺍니다. `SIM_HIT_DETAIL=1`이면 부딪힌 콘의 구간을 stderr에 적습니다.

활성 상태의 `frames.csv`에 `boundary_return_side`(왼쪽 1, 오른쪽 -1)와
`boundary_return_decision`이 기록됩니다.

## 출발

1. 차를 평평한 바닥에 세운 채 실행 → bev_processor가 카메라 자세를 측정(점검 영역 "카메라 자세 PASS")
2. 차선·YOLO 모델 READY (첫 실행은 TensorRT 엔진 생성으로 수 분) → 상태 READY
3. [주행 시작]: 점검 통과(자세·모델·VESC·ERPM·차선·브라우저 연결, 터널이면 IR 모델) → safety_node가 정지를 확인하고 AUTO
   - **조이스틱을 먼저 만질 필요 없다.** 조이스틱 입력이 없으면(미연결·꺼짐) 조작 해제로 본다
   - 조이스틱이 연결돼 있으면 페달·조향이 풀려 있어야 AUTO를 허용한다 (RT를 밟은 채 넘어가지 않게)
   - 조이스틱이 없을 때는 X 비상 정지를 쓸 수 없다 (상단 "조이스틱: 없음 (X 정지 불가)" 표시). 브라우저 [정지]·창 닫기로 멈춘다

## 안전 동작

| 상황 | 동작 |
|---|---|
| 실행 직후 | safety_node MANUAL. 자동 명령은 무시 |
| [정지] / 고장 | 제동 → 정지 확인 → MANUAL. 다시 [주행 시작] 가능 |
| 고장 조건 | 차선 끊김(`drive.lane_timeout_sec`), ERPM 0.2 s, VESC 끊김, 모든 브라우저 heartbeat가 `web.link_loss_stop_sec`(1 s) 끊김 |
| 조이스틱 X | 언제든 자동 명령 차단 → 제동 → 정지 확인 → MANUAL (주행 컴포넌트가 멈춰도 동작) |
| 자동 명령 끊김 | 0.3 s 안 오면 safety_node가 제동 |

## 화면
- **파라미터 → YAML 저장**은 현재 적용값을 `~/.cache/auto_control/auto_drive_saved.yaml` 한 파일에 덮어쓴다.
  다음 실행에서 `drive_params_file:=~/.cache/auto_control/auto_drive_saved.yaml`로 불러온다.
  이름 있는 프리셋 저장·불러오기 기능은 제거했다. 기본 설정 파일(`config/auto_drive.yaml`)은
  `202611251743_ver31.yaml`의 튜닝값을 쓴다 (`tunnel.validation_mode`는 노드 기본값과 같은 true).
- Refit 옆 **초기화**는 수동 모드의 정차 상태에서 인식 컨테이너를 재시작한다.
  카메라를 닫고 다시 열면서 시작 자세 보정을 수행하고, 현재 설정을 새 인식 컨테이너에 넘긴다.
  VESC·조이스틱·안전 노드는 계속 실행된다.
- **파라미터 → 차선 → RGB · 카메라**에서 전체 자동, 자동 노출·고정 ISO 또는 전체 수동을 선택한다.
  고정 ISO 모드는 `rgb_cam.iso`를 그대로 쓰고 RGB 밝기에 따라 호스트가 노출 시간만 조절한다.
  설정은 실행 중에 적용되고 YAML로 저장할 수 있다. **카메라 노출** 패널에는 현재값과 RGB 시작 측정값이 표시된다.
- 파라미터 "IR 카메라 · 터널 안 (차선)" / "IR 카메라 · 터널 밖 (장애물 깊이)": 스테레오 흑백 카메라 노출(µs, 밖은 0=자동노출)·ISO·점 투사기·플러드 조명.
  바꾸면 camera_driver가 바로 다시 적용한다 (터널 안 IR 프레임 노출 검사 기준도 같이 바뀜)
- **주행 → IR 카메라 · 터널 안 (차선)**에서 IR 영상 해상도를 시작값(기본 800p)과 400p 사이에 바꿀 수 있다. **적용**을 누르면 OAK가 전송하는 CAM_B 영상이 전환되며, 카메라 화면에 실제 해상도·노출·ISO가 표시된다.
  터널 안 기본값은 노출 20,000 µs, ISO 500, 점 투사기 0, 플러드 조명 0.7이다 (1.0은 과열로 조명이 꺼지는 현상이 있었음).
  센서 구동 해상도까지 낮추려면 camera YAML의 `tunnel.ir_resolution`을 `400p`로 바꾸고 다시 시작한다.
- 조이스틱 버튼 (8BitDo): **A** 주행 시작, **B** Refit, **X** 정지 (X는 safety_node에서도 제동 → MANUAL). `joy.start_button`/`joy.refit_button`/`joy.stop_button`
- 차량 추종: 앞차가 `acc.lost_timeout_sec`(0.3 s) 넘게 안 보이면 크루즈를 끝내고 정상 주행

- 상단: 모드, 상태, 안전 전환(AUTO/제동 중/MANUAL), 차선 입력(RGB/IR 터널), 신호, [주행 시작] [정지] [Refit], 녹화, [프리뷰] [BEV 원본] [카메라], [파라미터]
- **[라이트 모드]**: 네트워크가 느릴 때. 출발 점검, 상태, 중앙 경로, 회피 경로만 초당 10회 받는다(`/api/events?lite=1`). 이 브라우저에는 일반 텔레메트리·영상·단계 통계·사용률을 보내지 않고, 라이트 화면만 남아 있으면 Jetson은 그것들을 만들지도 않는다. 라이트 모드를 켜면 진행 중인 녹화를 끝내고 녹화 버튼을 숨긴다. 켜고 끄는 값은 브라우저에 저장되며 주소에 `?lite=1`을 붙여도 켜진다
- 터널 안(ENTERING/INSIDE): [카메라]는 IR 카메라(CAM_B 왼쪽 흑백) 원본, [BEV 원본]은 IR BEV(120×300, 2배 확대)를 보여 준다
- **파라미터 → 차선**에서 RGB와 터널 IR의 검출, 차선 연결, 중앙선, 코너, 평활화 및 정지선 거리를 센서별로 조절한다. 터널 IR 카메라 설정도 이 탭에 있다. 가장자리 보간선은 기본적으로 중앙선 계산에 사용한다. 추론 방식과 보간 여백은 YAML 저장 후 해당 파일로 재시작할 때 적용한다. 나머지 검출기 설정은 다음 프레임부터 적용된다.
- **파라미터 → 차선 → 공통 → 차선 검사 모드**에서 0(추가 검사 끔), 1(기존 검사, 기본값), 2(회피 방향별 차선 복귀)를 선택한다. 모드 2는 이탈 방향과 복귀 시점을 차량 자세로 판단한다. 왼쪽으로 이탈한 경우 복귀에서 처음 보이는 적합한 경계를 왼쪽으로 지정하고, 같은 쪽 바깥 후보는 제외한다. 오른쪽은 대칭으로 처리한다. 차체가 차선 안에 돌아온 뒤 반대쪽 경계의 폭이 최소 50 cm일 때 양쪽을 사용한다.
- **[Refit]**: 주행 중이면 먼저 멈춘 뒤, 카메라를 닫지 않고 실시간 깊이로 지면을 다시 맞춰(bev_processor) 높이·roll·pitch·BEV·영상 안정화 기준을 갱신하고
  콘·차량 기억을 모두 지운다. 측정 실패(흔들림 등)면 이전 보정을 유지하고 사유를 표시. 평평한 바닥에 세우고 몇 초간 움직이지 말 것
- BEV: 차선·중앙선·회피 경로·관측 콘·기억 콘·앞차·정지선
- 주행 상태: 상태, 속도를 줄이는 이유(신호등 정지·앞차 추종·콘 회피), 안전 전환·차선 입력·터널·조이스틱
- 신호등·정지선: 램프, 검출 점수, 단계(대기/정지선 추적/정지 접근/정지 유지), 정지선 거리, 속도 상한, 검출 FPS,
  앞범퍼 위치와 정차 허용 구간 막대
- 단계별 연산(ms/FPS): 차선 지연(촬영→제어)·전처리·추론·형상, YOLO 전처리·추론·후처리, 깊이 정합, 기억+회피 계획, 제어, 웹
- 파라미터 창 [장애물] [주행] [차선] [신호등]에서 변경을 한 번에 적용하고 YAML로 저장할 수 있다. 다음 실행에서 `drive_params_file:=~/.cache/auto_control/auto_drive_saved.yaml`을 지정하면 저장한 값을 불러온다.

## 객체 인식 모델 선택

기본 실행은 회전 학습 YOLO11n-seg(`yolo.model_variant: 1`)를 FP16(`yolo.precision: 1`)으로 불러온다. 정차한 수동 상태에서 **파라미터 설정 → 장애물 → 객체 인식 모델**을 열어 YOLOX Tiny(0)로 바꾸거나 세그멘테이션 정밀도를 FP32(0), FP16(1), INT8(2) 중에서 고를 수 있다. Jetson은 모델을 불러올 때 엔진을 준비하고 시험 추론을 한다. 준비 중에는 주행 시작이 잠기며, 교체가 실패하면 현재 모델을 유지한다.

세그멘테이션은 CAM_A에 정렬한 깊이에서 객체당 최대 256개, 프레임당 최대 2,048개 후보를 확인한다. 마스크 안의 유효한 깊이점으로 구한 객체 위치를 기존 콘 기억, 앞차 추종, Frenet 회피에 넘긴다. 카메라 프리뷰에서 회색 점은 마스크 밖 후보, 하늘색 점은 깊이가 있는 마스크 안 후보, 주황색 점은 깊이가 0인 마스크 안 후보다.
- 실차 없이 화면 보기: `web/index.html?demo&still` (`&scene=red|green|lead|tunnel`, `&cam=1`, `&params=1`)

## 차선 모델 선택 (`lane.model`)

웹 파라미터 창 [차선] 맨 위 **차선 모델 (RGB·IR 공통)** 하나로 RGB·IR 검출기 모델을 같이 고르며, 재시작 없이 바뀐다.
통합 모델을 골라도 검출기는 두 개 그대로이고(RGB 검출기 ← RGB 영상, IR 검출기 ← IR 영상), 같은 ONNX로 각자 엔진을 띄운다.
IR 엔진 캐시는 `<모델>.ir_line_detactor.<방식>.engine`으로 따로 써서 두 검출기가 한 파일을 동시에 만들지 않는다.

| 값 | RGB 검출기 | IR 검출기 (터널) |
|---|---|---|
| `0` 기존 | stop_0910 INT8 (`line_detactor.yaml`) | `ir_stereo_bev_120x300.onnx` FP32 |
| `1` v5 | `models/fast_scnn_stop_line_v5_120x300_batch_1.int8.qdq.onnx` | 기존 IR FP32 |
| `2` (기본) 통합 C3 INT8 | `models/lane_c3_120x300.int8.qdq.onnx` | 같은 파일 (정지선 미사용) |
| `3` 통합 C3 FP32 | `models/lane_c3_120x300.onnx` | 같은 파일 (정지선 미사용) |

- v5: 차선 없는 장면 오검출 45.7% → 2.2%, 어두운·과노출 장면 F1이 크게 오름 (PC ONNX Runtime 기준).
- C3: v5에서 시작해 RGB + IR(연구실·체육관 터널)을 같이 학습한 모델. RGB 성능은 v5와 같은 수준(차선 F1 0.850, 빈 화면 오검출 1.1%),
  체육관 터널 IR test F1 0.60 → 0.76 (기존 IR 대비). INT8은 FP32 대비 하락 0.002 이하 (`models/lane_c3_*.json`에 평가값).
- 좌·우 차선 임계값 기본값은 RGB·IR 모두 0.8이다 (위 평가는 0.5 기준).

바꾸면 각 검출기가 지금 모델로 계속 추론하면서 뒤에서 TensorRT 엔진을 만들고, 준비되면 다음 프레임부터 교체한다.
그동안 점검 화면 차선 모델 칸에 `ready · 교체 LOADING ...`이 보이고 주행 준비 상태는 READY로 유지된다.
처음 고르는 모델은 INT8 엔진 빌드에 수 분 걸릴 수 있고 (이후는 엔진 캐시 재사용), 빌드 중 GPU를 같이 쓰므로
주행 중보다 정차 상태에서 바꾸는 것이 좋다. 실패하면 기존 모델을 그대로 쓰고 `swap=FAILED <이유>`를 표시한다.
시작 모델은 저장된 `lane.model` 값을 따른다. 예전 `lane.engine_precision`·`ir_lane.engine_precision` 값은 더 이상 쓰지 않는다.

## 신호등 정지 (`traffic.*`)

| 상황 | 동작 |
|---|---|
| 정지 조건 | **빨간불 + 정지선**. 빨간불만으로는 서지 않음 |
| 빨간불, 정지선 아직 없음 | 정상 속도로 달리며 찾음 (빨간불을 본 뒤 `traffic.red_memory_m` 4 m 동안 기억). 찾으면 정지선 앞에 정차 |
| 찾았는데 너무 가까움 | 통과 (예상 정지 거리 = 응답 지연 + v²/2·`traffic.max_decel_mps2`가 정지선까지 거리 + 0.05 m보다 길 때). 그 정지선을 지날 때까지 다시 서지 않음 |
| 정지 중 신호등이 안 보임 | 초록불을 볼 때까지 정지 유지 |
| 정지선이 안 보임 (차 아래 등) | 바퀴 이동 거리로 위치를 이어 가 그 앞에 정차 |
| 색 판정 | 같은 색 연속 3프레임 (`traffic.signal_confirm_frames`) |
| 신호등 여러 개 | 가장 크고 화면 가운데에 가까운 것 |
| 초록불 | 바로 출발 |

- 색: 고른 신호등 박스 픽셀을 HSV로 보고 빨강/초록 에너지 비교
- 정지선: line_detactor 정지선 거리, 연속 확인(`traffic.line_confirm_frames`) 후 추적
- 정차 위치: 앞범퍼가 정지선 앞 0~`traffic.stop_range_max_m`. 종방향은 duty-only(전류 제동 없이 duty를 줄이고 관성 정지)
- 웹 신호등 패널 단계: 대기 / 빨간불·정지선 찾는 중 / 정지선 추적 / 정지 접근 / 정지 유지 / 통과(못 설 거리)

## 기존 auto_control에서 바뀐 것

- 제어: `auto_control_node`(Stanley + 전류 단계 제동 + 신호등 통과 판단·임시 정지 + 곡률 감속) → cone_drive_test 제어 루프
- 장애물: 깊이 점구름 군집(`ObstacleDetectorNode`·`AvoidancePlan`) → YOLO 박스 깊이 + 콘 기억 + Frenet 회피
- 신호등: `traffic_detection_test`(전용 YOLOX-s 640×160) → 객체 인식 모델의 `traffic_light` 클래스
- 화면: Python 원격 프리뷰·점검 창 → 내장 웹 서버(C++)
- 안전 전환: `manual_control auto_handover`(AUTO → MANUAL 한 방향) → `safety_node`(MANUAL ↔ AUTO 반복)
- 다른 패키지: `line_detactor`(LaneResult에 차선 경계·기준 중앙선, 좌우 재판정), `camera_driver`(깊이 CAM_A 정렬,
  IMU 보정에 카메라 앞쪽 거리 항), `bev_handoff`(차선 힌트, BEV 보기 탭)
- 그대로: 카메라·BEV·차선 파이프라인, 터널 IR 전환(`AUTO_CONTROL_TUNNEL.md`)

## 기록·분석 (`tools/`)

- 주행 시작마다 `~/auto_control_data/cone_obs_<시각>.csv` (콘 관측): `python3 tools/analyze_cone_obs.py <csv>`
- 웹 [● 녹화 시작]으로 수동 주행 녹화: `~/auto_control_data/manual/<시각>_<상황>/`
  - `python3 tools/analyze_manual.py <폴더>...` (사람이 지나간 빈틈·추천 여유)
  - `python3 tools/analyze_layout.py <폴더>` (정답 배치로 검출 위치 보정)
  - 녹화 옆 [퍼포먼스 로그]를 켜면 `perf.csv`(웹 스테이지 표의 모든 단계 기록 한 줄씩: 차선 지연·추론, 계획, 제어, YOLO, 깊이 대기, 카메라·IMU 도착)와
    `usage.csv`(1초마다 CPU·GPU·메모리)도 저장 → `python3 tools/analyze_perf.py <폴더>` (DRIVING 구간 단계별 p50/p90/p99, 기록 간격)
  - 계획 파라미터 맞추기: `cmake -S src/auto_control/test/host -B build/acd && cmake --build build/acd --target fit_planner`
    → `build/acd/fit_planner --fit ~/auto_control_data/manual/*`

## 검증

개발 PC(ROS·CUDA·TensorRT 없음)에서:

```bash
cmake -S src/auto_control/test/host -B build/acd && cmake --build build/acd -j4 && ctest --test-dir build/acd   # 주행부 25개
python3 -m pytest -q src/auto_control/test/python                                                             # 안전 전환
PYTHONPATH=src/auto_control python3 -m pytest -q src/auto_control/test/tunnel                                 # 터널 선택기
node src/auto_control/test/web/bev_geometry.test.js                                                            # 웹 BEV 좌표 (playwright)
```

ROS 2 Humble 헤더로 `auto_control`(TensorRT 끔, `-DAUTO_CONTROL_TENSORRT=OFF`)을 실제로 빌드하고, 컨테이너에 컴포넌트를 올려
가짜 차선·VESC·시작 측정 입력으로 점검 → [주행 시작] → AUTO(조이스틱 없음) → duty 출력 → [정지] → MANUAL → 재출발까지 확인했다
(YOLO는 `yolo.model_variant:=0`, `model.yolo_backend:=CPU`, `model.yolo_precision:=fp32`).

**Jetson에서 확인 필요**: colcon 전체 빌드(CUDA·TensorRT·DepthAI), 깊이 CAM_A 정렬과 콘 위치(1.25배 확대 RGB ↔ 깊이 내부 파라미터 변환),
YOLO 엔진·FPS, 신호등이 화면 전체 추론에서 잡히는지, IMU 요레이트 방향, 실차 주행·터널 전환.

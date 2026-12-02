# vesc_can_odometry

VESC가 CAN으로 방송하는 상태 메시지(STATUS 1: ERPM·모터 전류·duty)를 C++로 직접 읽는다.

- `/vesc/can/erpm_stamped` (`geometry_msgs/Vector3Stamped`): 헤더 = CAN 수신 시각, `x` = ERPM, `y` = 모터 전류 A, `z` = duty
- `/vesc/can/measured_erpm` (`std_msgs/Int32`): 확인용
- `/vehicle/dynamics/acceleration` (`Vector3Stamped`, `base_link`): 카메라 IMU 안정화용 종·횡가속도.
  `vehicle_dynamics_monitor`의 계산(`dynamics_estimator.py`)을 그대로 옮겼다 (같은 입력에 결과 동일, `test/compare_estimator.py`)
- `/vehicle/dynamics/speed_mps` (`Float32`)

수신 전용이다. VESC에 명령을 보내지 않는다 (SLCAN은 어댑터 설정 `C`·`S6`·`Z0`·`O`만 보냄).

## 켜고 끄기

`auto_drive.launch.py`의 기본(`erpm_source:=can`)에서 메인 컨테이너에 올라간다. `erpm_source:=uart`면 기존 경로를 쓴다.

| | `erpm_source:=uart` (기존) | `erpm_source:=can` (기본) |
|---|---|---|
| auto_drive 오도메트리 ERPM | vesc_bridge UART `/vesc/measured_erpm` (도착 시각) | CAN `/vesc/can/erpm_stamped` (수신 시각). CAN이 0.2 s(`erpm.can_fallback_sec`) 넘게 끊기면 UART로 자동 전환 |
| 카메라 안정화 가속도 | Python `vehicle_dynamics_node` (80 Hz) | 이 패키지 (CAN 프레임마다) |
| `vehicle_dynamics_node` | 실행 | 실행 안 함 (같은 토픽·같은 CAN 어댑터를 쓰므로) |
| vesc_bridge (모터 명령·연결 상태) | 그대로 | 그대로 |

CAN 장치: `can_backend:=slcan` (기본, CANable 2 기본 펌웨어, `slcan_channel:=/dev/ttyACM0 slcan_bitrate:=500000`) 또는
`can_backend:=socketcan` (`can_interface:=can0`, 커널 수신 시각; candleLight 펌웨어 + `gs_usb` 모듈 필요).
VESC 번호는 `can_controller_id` (기본 `auto`: 처음 STATUS 1을 보낸 VESC로 고정하고 로그 `VESC CAN controller auto-selected: N`에 남김. 다른 VESC도 STATUS 1을 보내면 경고. 숫자로 주면 그 번호만 사용). 차량 값(기어비·바퀴 지름·필터)은 `vehicle_dynamics_monitor/config/vehicle_dynamics.yaml`을 그대로 읽는다.

## 확인

웹 화면 헤더의 **ERPM 칩**이 지금 쓰는 통신 방식을 보여 준다: `ERPM CAN 4 ms`(파랑) · `ERPM UART`(회색, 기존 방식) ·
`ERPM UART (CAN 끊김)`(노랑, CAN이 0.2 s 넘게 안 와서 UART로 대체 중) · `ERPM 없음`(빨강). 마우스를 올리면 설정값과
CAN·UART 각각의 마지막 수신 시간이 나온다.

```bash
ros2 topic hz /vesc/can/erpm_stamped
ros2 topic echo /rosout --field msg | grep -E "VESC CAN|ERPM source"
```

- `[VESC CAN] ... vesc=112(auto) status1=<Hz>`: status1이 0이면 VESC가 CAN 상태 메시지를 안 보냄 → VESC Tool App Settings →
  General → CAN Status Message (STATUS 1 켜기, 100~200 Hz) 확인. `vesc=auto(waiting)`이면 아직 STATUS 1을 하나도 못 받음.
  `can_controller_id`를 숫자로 줬다면 VESC 번호와 같은지 확인 (`other_vesc`가 늘면 다른 번호의 VESC가 보내는 중)
- 연결 점검 (auto_drive를 끄고, 수신만): `python3 src/vesc_can_odometry/tools/can_check.py` → 프레임 수, VESC 번호,
  메시지별 Hz, 최근 ERPM·온도와 auto_drive 실행 인자를 보여 준다 (표준 라이브러리만 사용)
- `ERPM source: CAN` / `UART fallback`: auto_drive가 지금 쓰는 ERPM

## 기존 경로 폐기 (CAN이 실차에서 안정적으로 확인된 뒤)

1. `auto_drive.launch.py`의 `erpm_source` 기본값을 `can`으로 바꾼다 (UART 자동 전환은 남겨 둔다).
2. 충분히 쓴 뒤 auto_drive에서 `vehicle_dynamics_node` 실행부를 지운다 (`manual_capture` 등 다른 launch가 쓰는지 먼저 확인).
3. vesc_bridge의 ERPM 조회 주기(`telemetry_rate_hz`)를 낮추거나 연결 확인용으로만 남긴다.

## 테스트 (ROS 없이)

```bash
g++ -std=c++17 -O2 -Iinclude src/can_backend.cpp test/host_test.cpp -o /tmp/vco_test -pthread
/tmp/vco_test
python3 test/compare_estimator.py /tmp/vco_test ../vehicle_dynamics_monitor
```

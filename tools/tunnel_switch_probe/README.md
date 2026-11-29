# tunnel_switch_probe (일회용 측정 도구)

터널 없이 RGB ↔ IR 차선 전환 지연을 잰다. TCN 노드에 강제 판정(`/tunnel_tcn/state_override`
`inside`/`outside`)을 보내 실제 TCN → 선택기 → 제어기 경로로 진입·탈출을 반복한다.
설정마다 `auto_drive.launch.py tunnel_enabled:=true mode:=detect`를 직접 켜고 끈다.

| 설정 | launch 인자 |
|---|---|
| S1 기준 | (없음) |
| S2 | `tunnel_valid_handover:=true` |
| S3 | `tunnel_valid_handover:=true tunnel_inside_rgb_fps:=10` |
| S4 | `tunnel_valid_handover:=true tunnel_inside_rgb_fps:=15` |

prearm은 실제 TCN 진입 점수가 있어야 켜지므로 측정하지 않는다.

## 실행

1. 다른 launch를 모두 끈다. 차는 컬러 차선 위에 정지, VESC·조이스틱은 상관없다.
2. 워크스페이스 루트에서 `./tools/tunnel_switch_probe/run.sh`
3. 끝나면 `~/tunnel_switch_probe_<시각>.zip`이 생긴다. 중간에 Ctrl+C로 멈춰도 그때까지 결과가 저장된다.

옵션: `--configs S1,S2` `--trials 8` `--launch-arg corner_plan:=true`(모든 설정에 덧붙임) 등, `--help` 참고.

## 결과 파일

- `summary.txt` 설정별 맹목 시간·전환 지연·handover 사유·FPS·GPU·IR−RGB 중앙선 차이
- `trials.csv` 전환 1회 = 한 줄
- `lane_stream.csv` 모든 차선 결과 (원본 rgb_raw/ir_raw, 제어기 전달 rgb_fwd/ir_fwd)
- `tcn.csv`, `handover.csv`, `events.csv`, `rosout.log`, `tegrastats.log`, `launch_S*.log`, `progress.log`

## 폐기

`git rm -r tools/tunnel_switch_probe` (다른 코드는 건드리지 않음, colcon 빌드에서도 제외됨).

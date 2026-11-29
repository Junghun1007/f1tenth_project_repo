#!/usr/bin/env bash
# RGB <-> IR 차선 전환 측정: 한 번 실행하면 S1~S4를 자동으로 돌고 끝난다 (약 8~10분, S1에서 터널 밖 정상 상태 15초 포함).
# 사용: ./tools/tunnel_switch_probe/run.sh   (옵션은 probe.py --help)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
source /opt/ros/humble/setup.bash
if [ ! -f "$WS/install/setup.bash" ]; then
  echo "빌드 결과가 없습니다: $WS/install/setup.bash (먼저 colcon build)"; exit 1
fi
source "$WS/install/setup.bash"
cd "$WS"
exec python3 "$HERE/probe.py" "$@"

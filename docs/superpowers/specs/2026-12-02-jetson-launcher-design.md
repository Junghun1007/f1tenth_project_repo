# Jetson Launcher (크로스플랫폼 데스크톱 앱) 설계

날짜: 2026-12-02 · 상태: 승인됨 (UI 샘플 검토 후, 기본값 실행 옵션 추가)

UI 배치(승인된 샘플): 로그인 화면(프로필·호스트·사용자·포트·키·작업 폴더 + Tailscale/젯슨 온라인 표시) →
메인 창 = 상단 연결 바 + 왼쪽 사이드바(상태판, NoMachine 끄기/켜기, 실행 중 세션 카드, 실행 프리셋 목록) +
오른쪽(탭: 웹 GUI · 세션 터미널 · 셸, 그 아래 선택한 프리셋의 시작 폼과 명령 미리보기)

## 의도와 이유

젯슨에서 `auto_control`을 돌릴 때 지금은 노트북에서 NoMachine으로 젯슨 데스크톱에 붙어 터미널을 열고
`cd … && source … && ros2 launch vehicle_bringup auto_drive.launch.py …`를 매번 친다.

- NoMachine 화면 전송(캡처·인코딩)이 젯슨 CPU를 먹어 주행 연산과 경쟁한다.
- 명령 입력이 길고 반복적이다 (`src/JETSON_RUN_COMMANDS.txt` 참고).
- 지금 내가 젯슨에 닿는지(Tailscale·SSH), NoMachine이 켜져 있고 누가 화면을 받아가고 있는지 한눈에 알 수 없다.

로컬 노트북에서 실행하는 앱 하나로 **접속 → 상태 확인 → launch 실행 → 웹 GUI 보기 → 종료**까지 끝내고,
필요하면 앱 안 터미널로 직접 명령도 친다. 주행 중에는 NoMachine 없이 SSH + 웹 GUI만 쓰게 만드는 것이 목적이다.

## 목표

1. 로그인 창처럼 생긴 첫 화면: 저장된 젯슨 프로필(주소·사용자·키 경로·작업 폴더)을 골라 [접속] 한 번으로 SSH 연결
2. 상태판: Tailscale, SSH, NoMachine 서버 켜짐/꺼짐, NoMachine 화면 수신 중 여부, auto_control 실행 여부
3. 여러 실행(자동 주행, 수동 주행, 테스트 주행, 카메라 드라이버 등)을 프리셋으로 골라 시작 (젯슨 tmux 세션 안에서 실행)
4. 웹 GUI(`http://<host>:<web_port>`)를 앱 안에 띄움
5. 종료 버튼으로 launch를 정상 종료(Ctrl+C)
6. 앱 안 SSH 터미널 (탭 여러 개, 실행 중인 launch tmux 세션에 붙기 포함)
7. NoMachine 서버 끄기/켜기 버튼
8. macOS · Windows · Linux에서 동작

## 비목표

- 젯슨 쪽 ROS 코드·웹 GUI 수정 (기존 `:8765` 웹 GUI를 그대로 띄운다)
- 비밀번호 인증 (SSH 키만. 키가 없으면 안내 문구만 보여 준다)
- 앱이 SSH 키를 생성·배포하는 기능 (`ssh-keygen`/`ssh-copy-id` 안내 문구로 대신)
- 파라미터 편집 UI (웹 GUI에 이미 있음)
- 자동 업데이트, 코드 서명/공증 (팀 내부 배포)
- NoMachine을 AUTO 상태에 맞춰 자동으로 끄고 켜는 젯슨 노드 (별도 작업, 이 앱은 수동 버튼만)

## 반목표 (돌아가도 실패인 것)

- **앱이 꺼지거나 네트워크가 끊겼을 때 주행 중인 launch가 같이 죽는 것.** launch는 반드시 젯슨 tmux 세션 안에서 돌고, 앱은 붙었다 떨어질 뿐이다.
- 두 사람이 동시에 launch를 시작해 OAK·VESC를 두고 충돌하는 것
- 비밀번호·개인키 내용을 앱 설정 파일에 평문으로 저장하는 것
- 상태 확인 때문에 젯슨 CPU를 눈에 띄게 쓰는 것 (상태 폴링은 2초 이상 간격, 하나의 SSH 연결 재사용)

## 제약

- 젯슨: Ubuntu (JetPack), ROS 2 Humble, 작업 폴더 예: `~/Desktop/f1tenth_test0724/f1tenth_project_repo`
- 실행 명령: `source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch vehicle_bringup auto_drive.launch.py <args>`
- 웹 GUI: 기본 포트 8765 (`web_port` 인자), 인증 없음, SSE(`/api/events`)·MJPEG 사용
- NoMachine: `/usr/NX/bin/nxserver`, 기본 포트 4000, 서비스명 `nxserver`
- 젯슨에 `tmux`가 설치돼 있어야 함 (없으면 상태판에 설치 안내)
- Tailscale은 노트북에 설치돼 있을 수도, 없을 수도 있음 (없으면 "미설치"로 표시하고 나머지는 동작)
- 기존 코드가 C++/Python 위주이므로 앱은 리포 안 독립 폴더 `tools/jetson_launcher/`에 두고 ROS 빌드(colcon)와 섞지 않는다
  (`COLCON_IGNORE` 파일을 둔다)

## 접근 방법 (검토한 것)

| 방법 | 장점 | 단점 |
|---|---|---|
| **A. Electron + ssh2 (선택)** | Node 라이브러리 `ssh2`로 연결 하나를 유지하며 명령·셸·포트 포워딩을 모두 처리 (Windows OpenSSH의 ControlMaster 미지원 문제 회피). 모든 OS에서 같은 Chromium이라 MJPEG/SSE 동작이 동일. Node만 있으면 빌드 | 앱 크기 100MB+ |
| B. Tauri | 앱 ~10MB | Rust 툴체인 필요, OS별 웹뷰가 달라 MJPEG 등 개별 검증, SSH 라이브러리 선택 부담 |
| C. PySide6 + paramiko | 팀에 익숙한 Python | 크로스플랫폼 패키징(PyInstaller)이 까다롭고 UI 다듬기 어려움 |

사용자가 A를 골랐다. 이유: 크로스플랫폼에서 SSH 연결 재사용과 웹 GUI 렌더링을 가장 적은 OS별 분기로 해결.

## 사용자가 정한 것

- 크로스플랫폼 (macOS · Windows · Linux)
- SSH 키 인증만
- Electron
- 앱 안에 직접 명령을 칠 수 있는 터미널 창
- 자동 주행만이 아니라 여러 launch/run 실행 지원 (자동 주행은 전용 폼, 나머지는 인자 직접 입력)

## 구조

```
tools/jetson_launcher/
  COLCON_IGNORE
  package.json            electron, ssh2, @xterm/xterm, @xterm/addon-fit, electron-builder
  src/main/               메인 프로세스 (Node)
    main.ts               창 생성, IPC 등록
    profiles.ts           프로필 저장/로드 (app.getPath('userData')/profiles.json)
    ssh.ts                ssh2 Client 하나 유지·재연결, exec(), shell(), forwardOut()
    status.ts             상태 폴링 (로컬 tailscale + 원격 명령 한 번에 묶어 실행)
    launch.ts             tmux 세션으로 launch 시작/종료/상태
    tunnel.ts             웹 GUI 로컬 포트 포워딩
  src/preload/preload.ts  contextBridge로 좁은 API만 노출
  src/renderer/           UI (프레임워크 없이 TS 또는 가벼운 것, 빌더 재량)
    login, dashboard, terminal, webview 화면
```

보안 설정: `contextIsolation: true`, `nodeIntegration: false`, 렌더러는 preload API만 사용.

### 1. 로그인 화면 (프로필)

```
┌────────── Jetson Launcher ──────────┐
│ 프로필: [ autopilot03 (tailscale) ▾]│
│ 호스트: [ 100.x.y.z / jetson-name  ]│
│ 사용자: [ jetson                   ]│
│ 키 파일: [ ~/.ssh/id_ed25519   ][..]│
│ 작업 폴더: [ ~/Desktop/f1tenth_... ]│
│ [ 새 프로필 ]          [   접속   ] │
└─────────────────────────────────────┘
```

- 프로필 필드: 이름, 호스트, 포트(기본 22), 사용자, 개인키 경로, 작업 폴더, web_port(기본 8765), 추가 환경 명령(선택), launch 프리셋 목록
- 저장 위치: `userData/profiles.json`. 키는 **경로만** 저장, 내용은 저장하지 않음
- 키에 암호(passphrase)가 있으면: 먼저 ssh-agent(`SSH_AUTH_SOCK`, Windows는 OpenSSH agent 파이프)를 시도,
  안 되면 접속할 때 passphrase 입력 창을 띄우고 메모리에만 둔다
- 호스트 키: 처음 접속 시 지문을 보여 주고 확인 받은 뒤 `userData/known_hosts.json`에 저장. 바뀌면 접속 거부하고 경고
- 키 인증 실패 시 안내: "젯슨에 공개키를 등록하세요: `ssh-copy-id user@host`" (Windows용 대체 명령도 표시)

### 2. 상태판

상단 고정 바 + 대시보드 카드. 2초 간격 폴링(창이 최소화되면 10초).

| 항목 | 방법 | 표시 |
|---|---|---|
| Tailscale (로컬) | `tailscale status --json` 실행 (PATH 또는 OS별 기본 설치 경로). 프로필 호스트와 일치하는 peer의 `Online` | 연결됨 / 젯슨 오프라인 / 로컬 미연결 / 미설치 |
| SSH | ssh2 연결 상태 + 마지막 exec 왕복 시간 | 연결됨(ms) / 끊김(재연결 중) |
| NoMachine 서버 | 원격 `systemctl is-active nxserver` | 켜짐 / 꺼짐 / 미설치 |
| NoMachine 화면 수신 | 원격 `ss -Htn state established '( sport = :4000 )' \| wc -l` | 수신 중 N명 / 없음 — **N≥1이면 경고 색**(주행 중 CPU 사용) |
| 실행 중 세션 | 원격 `tmux ls -F '#{session_name}'`의 `jl_*` 목록 + 각 세션 `JL_HW`. 자동 주행 세션은 로컬에서 포워딩된 `/api/params` HTTP 200도 확인 | 세션별 실행 중(자동 주행은 웹 준비됨/웹 대기) / 없음 |

원격 항목은 한 번의 exec에 묶어 JSON 한 줄로 받는다 (스크립트 문자열은 앱에 내장, 젯슨에 파일을 두지 않음).

### 3. 실행 프리셋과 시작/종료

**실행 프리셋**(프로필마다 목록으로 저장):

| 필드 | 설명 |
|---|---|
| 이름 | 예: "자동 주행 (터널)", "수동 주행", "카메라 드라이버" |
| 종류 | `launch` 또는 `run` |
| 패키지 · 대상 | 예: `vehicle_bringup` · `auto_drive.launch.py`, `vesc_bridge` · `vesc_bridge_node` |
| 인자 | launch는 `key:=value` 목록, run은 `--ros-args …` 문자열 |
| 세션 이름 | tmux 세션 이름, 기본은 이름에서 자동 생성 (`jl_<slug>`) |
| 하드웨어 사용 | `OAK`, `VESC` 체크박스 (동시 실행 막기에 사용) |
| 폼 종류 | `auto_drive`(전용 폼) 또는 `generic`(인자 직접 입력) |

- **기본 프리셋** (사용자 지정): 자율 주행(`auto_drive.launch.py`, OAK+VESC, 전용 폼) · 수동 주행(`manual_drive_with_dynamics.launch.py vesc_port:=/dev/ttyTHS1 controller_name_contains:=8BitDo input_mode:=slcan slcan_channel:=/dev/ttyACM0 slcan_bitrate:=500000 can_controller_id:=112`, VESC). 기본 프리셋이 바뀌면 `PRESETS_VERSION`을 올려 저장된 프로필의 프리셋을 교체한다
- **auto_drive 전용 폼**: `mode`(drive/detect), `tunnel_enabled`, `speed_mps`, `min_speed_mps`, `adaptive_avoidance`, `erpm_source` + "추가 인자" 한 줄
- **generic 폼**: 인자 칸 하나 (여러 줄 가능)
- **[기본값으로 실행] 옵션**: 모든 프리셋의 시작 폼에 "기본값으로 실행" 스위치를 둔다. 켜면 폼 칸이 흐려지고 인자 없이
  `ros2 launch <pkg> <file>`(run은 `ros2 run <pkg> <exe>`)만 실행해 launch 파일에 선언된 기본값을 그대로 쓴다.
  폼에 입력해 둔 값은 지우지 않고 보관해, 스위치를 끄면 되살아난다. 스위치 옆에 [기본값으로 바로 시작] 버튼도 둔다 (사용자 요청)
- 실행 전에 최종 명령 한 줄을 미리 보여 준다. 프리셋 추가·복제·편집·삭제 가능
- **동시 실행 규칙**:
  - 앱이 띄운 세션은 모두 `jl_` 접두사. 상태 폴링이 `tmux ls`로 `jl_*` 세션 목록을 받아 "실행 중" 목록으로 보여 준다 (여러 개 동시 표시)
  - 같은 세션 이름이 이미 있으면 그 프리셋 시작 비활성
  - 시작하려는 프리셋이 OAK 또는 VESC를 쓰고, 같은 하드웨어를 쓰는 `jl_` 세션이 실행 중이면 시작 비활성 + 이유 표시.
    세션→하드웨어 정보는 tmux 세션 환경변수(`tmux set-environment -t <세션> JL_HW OAK,VESC`)로 젯슨에 남겨, 다른 노트북에서 접속해도 보이게 한다
  - 하드웨어를 안 쓰는 프리셋(예: `ros2 topic echo`)은 제한 없이 동시 실행
- 시작 (예: 자동 주행):
  ```bash
  mkdir -p ~/.jetson_launcher/logs
  tmux new-session -d -s jl_auto_drive -c <작업폴더> \
    "bash -ic 'source /opt/ros/humble/setup.bash && source install/setup.bash && <프로필 추가 환경 명령> && ros2 launch vehicle_bringup auto_drive.launch.py <args> 2>&1 | tee ~/.jetson_launcher/logs/<세션>-<YYYYmmdd-HHMMSS>.log'"
  tmux set-environment -t jl_auto_drive JL_HW OAK,VESC
  ```
  run 종류는 `ros2 launch <pkg> <file>` 대신 `ros2 run <pkg> <exe>`
  - 인자는 앱에서 셸 이스케이프한다 (프리셋 값이 명령 주입이 되지 않게)
  - `bash -ic`(interactive): 지금 터미널에서 실행할 때처럼 `~/.bashrc`의 export(ROS_DOMAIN_ID, RMW, depthai/CUDA 경로 등)를 그대로 읽게 한다. 프로필에 "추가 환경 명령" 칸(기본 비어 있음)을 둔다 *(빌더 체크 후 결정, 내 판단)*
  - launch가 끝나면 tmux 세션도 바로 닫힌다(`read` 없음). 그래서 "세션 있음 = 실행 중"이 성립한다. 크래시 로그는 로그 파일로 남기고, 세션이 예기치 않게 사라지면 앱이 마지막 로그 50줄을 보여 준다 *(내 판단)*
- 시작 버튼이 비활성일 때는 "이미 실행 중 (다른 사람일 수 있음)" 또는 "OAK를 쓰는 jl_xxx 실행 중" 같은 이유를 표시
- **앱 밖에서 실행된 것도 경고:** 상태 폴링에 `pgrep -af 'ros2 launch|camera_driver_node|vesc_bridge_node'`를 넣어, `jl_*` 세션 밖의 ROS 프로세스가 OAK·VESC를 쓰고 있을 수 있으면 시작 전에 "다른 실행이 있습니다: …" 확인 창을 띄운다. 막지는 않고 경고만 한다. pgrep은 다른 Unix 사용자가 띄운 것도 보이므로 계정이 달라도 동작한다 *(내 판단)*
- 종료(실행 중 세션마다 버튼): `tmux send-keys -t <세션> C-c` → 최대 15초 동안 세션 종료 확인 → 안 끝나면 [강제 종료](`tmux kill-session`) 버튼을 확인 창과 함께 노출
- 앱을 닫아도 launch는 계속 돈다. 닫을 때 launch가 실행 중이면 "launch는 젯슨에서 계속 실행됩니다" 안내

### 4. 웹 GUI 보기

- ssh2 `forwardOut`으로 로컬 임의 포트 → 젯슨 `127.0.0.1:<web_port>` 터널을 연다.
  (Tailscale 주소로 바로 열어도 되지만 터널을 쓰면 젯슨 방화벽·네트워크 경로와 무관하게 동작)
- 자동 주행 세션이 "웹 준비됨"이 되면 웹 GUI 탭을 자동으로 연다. `<webview>` 대신 메인 창 안 `WebContentsView`(또는 별도 BrowserWindow) 사용, 해당 뷰는 노드 접근 없음
- 웹 GUI가 쓰는 SSE·MJPEG 장시간 연결이 터널에서 끊기지 않는지 확인 대상

### 5. 터미널

- `@xterm/xterm` + fit 애드온. 원격 셸은 ssh2 `shell({ term: 'xterm-256color', cols, rows })` PTY 채널 — 로컬 `node-pty` 불필요(네이티브 모듈 빌드 회피)
- 탭 여러 개. 새 탭은 작업 폴더로 `cd` 후 ROS 환경 source까지 마친 셸로 시작(옵션)
- [세션 보기] 버튼(실행 중 세션마다): 새 탭에서 `tmux attach -t <세션>` (로그 확인·직접 조작용). 탭을 닫아도 detach일 뿐 launch는 유지
- 창 크기 변경 시 `setWindow`로 PTY 크기 갱신, 복사/붙여넣기 OS 단축키 지원

### 6. NoMachine 끄기/켜기

- 버튼: 원격 `sudo -n /usr/NX/bin/nxserver --shutdown` / `--startup`
- `sudo -n`이 비밀번호를 요구해 실패하면, 젯슨에 넣을 sudoers 한 줄을 안내 문구로 보여 준다:
  `<user> ALL=(root) NOPASSWD: /usr/NX/bin/nxserver --shutdown, /usr/NX/bin/nxserver --startup`
- 끄기 전에 "NoMachine으로 접속 중인 사람(N명)의 화면이 끊깁니다" 확인

### 연결 끊김 처리

- ssh2 keepalive 5초. 끊기면 상태 바 빨강 + 지수 백오프 재연결(최대 10초 간격). 재연결 후 터미널 탭은 "연결이 끊겼습니다 [다시 열기]" 표시, tmux attach 탭은 재연결 시 다시 attach
- 웹 GUI 뷰는 터널 재수립 후 자동 새로고침

## 배포

- `electron-builder`로 macOS(.dmg), Windows(.exe/NSIS), Linux(AppImage) 생성. 각 OS 빌드는 해당 OS에서 실행 (CI는 이번 범위 밖)
- 서명 없음 → macOS는 처음 열 때 우클릭 > 열기 안내를 README에

## 테스트

- 단위: 프로필 저장/로드, launch 인자 → 명령 문자열 변환과 셸 이스케이프, 상태 JSON 파싱, tailscale JSON에서 호스트 매칭
- 통합: 로컬에 SSH 서버(예: Docker `linuxserver/openssh-server`)를 띄워 접속·exec·tmux 시작/종료·포워딩 검증 (ROS 대신 `sleep`/간단한 HTTP 서버로 대체)
- 실차 수동 확인: 젯슨에서 시작 → 웹 GUI 표시 → 앱 강제 종료 → launch 생존 확인 → 재접속 후 종료

## 빌더 재량

- 렌더러 UI 프레임워크(없음/React/Svelte 등)와 스타일링
- TypeScript 빌드 도구(electron-vite 등)
- 폴링 묶음 스크립트의 정확한 구현, 로그 저장 여부
- 아이콘·디자인 세부

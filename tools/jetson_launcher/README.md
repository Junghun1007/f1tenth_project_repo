# Jetson Launcher

노트북(macOS · Windows · Linux)에서 젯슨에 SSH 키로 접속해 **상태 확인 → launch 실행/종료 → 웹 GUI 보기 → 원격 터미널**을 한 앱에서 한다.
설계: `docs/superpowers/specs/2026-12-02-jetson-launcher-design.md`

## 처음 한 번 준비

1. 노트북에 SSH 키가 없으면 만든다: `ssh-keygen -t ed25519`
2. 젯슨에 공개키 등록: `ssh-copy-id -i ~/.ssh/id_ed25519.pub jetson@<젯슨 주소>`
   (Windows PowerShell: `type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh jetson@<주소> "cat >> ~/.ssh/authorized_keys"`)
3. 젯슨에 tmux: `sudo apt install tmux`
4. (선택) 앱에서 NoMachine 끄기/켜기를 쓰려면 젯슨에서 `sudo visudo -f /etc/sudoers.d/nomachine` 로 한 줄 추가:
   ```
   jetson ALL=(root) NOPASSWD: /usr/NX/bin/nxserver --shutdown, /usr/NX/bin/nxserver --startup
   ```

## 실행·빌드

```bash
cd tools/jetson_launcher
npm install
npm start          # 개발 실행
npm test           # 단위·SSH 테스트
npm run dist       # 이 OS용 설치 파일 (release/ 아래, macOS .dmg / Windows .exe / Linux AppImage)
```

서명하지 않은 앱이므로 macOS는 처음 열 때 우클릭 > 열기.

## 동작

- launch는 젯슨의 tmux 세션(`jl_*`) 안에서 돈다. **앱을 닫거나 네트워크가 끊겨도 주행은 계속된다.** 다시 접속하면 이어서 보고 종료할 수 있다
- 출력은 젯슨 `~/.jetson_launcher/logs/<세션>-<시각>.log`에 남는다. 앱이 멈추지 않았는데 세션이 끝나면 마지막 50줄을 보여 준다
- OAK·VESC를 쓰는 프리셋끼리는 동시에 하나만 시작된다 (다른 노트북에서 띄운 세션도 포함)
- 웹 GUI는 SSH 터널(로컬 임의 포트 → 젯슨 `127.0.0.1:<웹 포트>`)로 연다
- 프로필·호스트 키 지문은 앱 데이터 폴더(`profiles.json`, `known_hosts.json`)에 저장. 키는 경로만 저장한다

## 개발용 로컬 SSH 서버

젯슨 없이 UI를 확인할 때:

```bash
npm run dev-ssh    # 127.0.0.1:2222, 키 .dev-ssh/id_ed25519, 가짜 웹 GUI 127.0.0.1:18765
```

앱에서 호스트 `127.0.0.1`, 포트 `2222`, 사용자 `jetson`, 키 `.dev-ssh/id_ed25519`, 웹 포트 `18765`로 접속.
이 서버는 PTY와 tmux가 없으므로 터미널 표시가 단순하고 실행 시작은 "tmux 없음"으로 막힌다.
`JL_SMOKE_DIR=<폴더> npx electron .` 은 이 서버에 자동 접속해 화면을 캡처하는 스모크 실행이다.

## 실차 확인 절차

1. 앱에서 젯슨 접속 → 상태판에 Tailscale·SSH·NoMachine·tmux가 맞게 뜨는지
2. "자동 주행" 시작 → 웹 GUI 탭이 자동으로 열리는지
3. 앱을 강제 종료 → 젯슨에서 `tmux ls`로 `jl_auto_drive`가 살아 있는지
4. 다시 접속 → [세션 보기]로 로그, [종료]로 정상 종료

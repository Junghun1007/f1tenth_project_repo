# Jetson Launcher Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 노트북에서 젯슨에 SSH 키로 접속해 상태 확인·여러 launch 실행/종료·웹 GUI 보기·원격 터미널을 하는 크로스플랫폼 Electron 앱.

**Architecture:** 순수 로직(`src/core`: 명령 문자열 생성, 상태 파싱, 충돌 규칙, 기본 프리셋)은 Node/Electron 없이 단위 테스트한다.
메인 프로세스(`src/main`)가 ssh2 연결 하나를 유지하며 exec·shell·forwardOut을 제공하고 IPC로 노출한다.
렌더러(`src/renderer`)는 프레임워크 없는 TypeScript DOM + xterm.js, 웹 GUI는 별도 `WebContentsView`.

**Tech Stack:** Electron 33, TypeScript 5, ssh2 1.16, @xterm/xterm 5.5 + @xterm/addon-fit, esbuild(번들), vitest(테스트), electron-builder(배포)

**Spec:** `docs/superpowers/specs/2026-12-02-jetson-launcher-design.md`

## Global Constraints

- 위치 `tools/jetson_launcher/`, `COLCON_IGNORE` 포함
- `contextIsolation: true`, `nodeIntegration: false`, 렌더러는 preload API만
- SSH 키 인증만. 키 내용·passphrase를 디스크에 저장하지 않음 (프로필에는 키 경로만)
- 앱이 띄우는 tmux 세션 이름은 `jl_` 접두사, 하드웨어는 세션 환경변수 `JL_HW` (예 `OAK,VESC`)
- 로그 `~/.jetson_launcher/logs/<세션>-<YYYYmmdd-HHMMSS>.log`, launch는 `bash -ic`로 실행
- 상태 폴링 2초(창 최소화 시 10초), 원격 항목은 exec 한 번에 JSON 한 줄
- 종료: `C-c` 후 최대 15초 대기, 이후 [강제 종료](확인 창)
- NoMachine: `sudo -n /usr/NX/bin/nxserver --shutdown|--startup`, 포트 4000, 서비스 `nxserver`
- 모든 사용자 값은 `shQuote`로 셸 이스케이프
- "기본값으로 실행" 켜면 인자 없이 실행, 폼 값은 보관

## Review Focus

1. 인자 값에 공백·따옴표·`;`가 들어간 경우 → 그대로 한 인자로 전달되고 명령 주입이 안 됨 (Task 2 `commands.test.ts`)
2. 젯슨에 tmux가 없거나 세션이 0개일 때 `tmux ls`가 실패 → 상태가 "세션 없음"으로 정상 표시 (Task 2 `status.test.ts`)
3. Tailscale이 없거나 JSON이 비정상 → "미설치/알 수 없음"으로 표시하고 나머지 동작 (Task 2 `status.test.ts`)
4. 다른 노트북이 띄운 `jl_` 세션(같은 하드웨어) → 시작 불가와 이유 표시 (Task 2 `conflicts.test.ts`)
5. SSH 연결이 끊긴 상태에서 버튼 클릭 → 예외 대신 "연결이 끊겼습니다" 오류 반환 (Task 3 `ssh.test.ts`)

---

### Task 1: 프로젝트 골격

**Files:** Create `tools/jetson_launcher/{package.json,tsconfig.json,COLCON_IGNORE,.gitignore,build.mjs,README.md}`

- [ ] `npm install` 후 `npm run build`(esbuild로 main/preload/renderer 번들 → `dist/`), `npm test`(vitest)가 돈다
- [ ] Commit

### Task 2: 순수 로직 (`src/core`)

**Files:** Create `src/core/{types.ts,shell.ts,commands.ts,autoDriveForm.ts,presets.ts,status.ts,conflicts.ts}`, Test `test/*.test.ts`

**Interfaces (Produces):**
- `types.ts`: `Hardware = 'OAK'|'VESC'`, `Preset {id,name,kind:'launch'|'run',pkg,target,args:string,session?:string,hardware:Hardware[],form:'auto_drive'|'generic',formValues?:Record<string,string|boolean>,useDefaults?:boolean}`,
  `Profile {id,name,host,port,user,keyPath,workdir,webPort,extraEnv,presets:Preset[]}`, `SessionInfo {name,hardware:Hardware[],created:number}`,
  `RemoteStatus {nxActive:'active'|'inactive'|'missing',nxViewers:number,tmux:boolean,sessions:SessionInfo[],foreign:string[]}`,
  `TailscaleState {state:'connected'|'peer-offline'|'local-down'|'missing'|'unknown',peerIp?:string}`
- `shell.ts`: `shQuote(s:string):string`
- `commands.ts`: `sessionName(p:Preset):string` (`jl_`+slug), `presetArgs(p:Preset):string[]`, `rosCommand(p:Preset):string`,
  `startCommand(profile:Profile,p:Preset,stamp:string):string`, `stopCommand(session:string):string`, `killCommand(session:string):string`, `attachCommand(session:string):string`
- `autoDriveForm.ts`: `AUTO_DRIVE_FIELDS` (mode drive/detect, tunnel_enabled, speed_mps, min_speed_mps, adaptive_avoidance, erpm_source uart/can, extra), `autoDriveArgs(values):string[]` (빈 값은 생략)
- `presets.ts`: `defaultPresets():Preset[]` — `src/JETSON_RUN_COMMANDS.txt`의 자동 주행/검출 테스트/자동 주행(터널)/수동 주행/테스트 주행/조이스틱/VESC 브리지/카메라 드라이버/BEV, `/joy` 토픽 보기
- `status.ts`: `REMOTE_STATUS_SCRIPT:string`, `parseRemoteStatus(stdout:string):RemoteStatus`, `parseTailscale(json:string|null, host:string):TailscaleState`
- `conflicts.ts`: `canStart(p:Preset, sessions:SessionInfo[]):{ok:boolean,reason?:string}`

- [ ] 테스트: `shQuote("a'b; rm")` → `'a'\''b; rm'`; `rosCommand(useDefaults)` → `ros2 launch vehicle_bringup auto_drive.launch.py` 정확히; auto_drive 폼 값 → `mode:=drive tunnel_enabled:=true speed_mps:=1.5` 순서; 공백 포함 인자 한 덩어리 유지;
  `startCommand`에 `tmux new-session -d -s jl_auto_drive`, `bash -ic`, `tee`, `set-environment -t jl_auto_drive JL_HW OAK,VESC` 포함;
  `parseRemoteStatus` 정상/빈 세션/`tmux` 없음/깨진 입력; `parseTailscale` peer 온라인/오프라인/BackendState≠Running/null;
  `canStart` 같은 세션명·같은 하드웨어 → 불가(이유에 세션명), 하드웨어 없음 → 가능
- [ ] 구현 후 `npm test` 통과, Commit

### Task 3: 메인 프로세스 (`src/main`)

**Files:** Create `src/main/{main.ts,profileStore.ts,knownHosts.ts,ssh.ts,service.ts,tailscale.ts}`, `src/preload/preload.ts`, Test `test/ssh.test.ts`

**Interfaces:**
- `SshManager` (`ssh.ts`): `connect(opts:{host,port,user,keyPath,passphrase?,verifyHost(fp:string):Promise<boolean>}):Promise<void>`, `exec(cmd:string,timeoutMs=8000):Promise<{code:number,stdout:string,stderr:string}>`,
  `openShell(cols,rows):Promise<ClientChannel>`, `forward(remotePort:number):Promise<number /*local port*/>`, `close()`, 이벤트 `state`(`'connected'|'disconnected'|'reconnecting'`)·`rtt`. 연결 없을 때 exec는 `Error('연결이 끊겼습니다')`
- `service.ts`: 폴러(2s/10s), 세션 시작/종료(15s 확인)/강제 종료, NoMachine 토글, 터미널 채널 관리(id→channel), 로그 tail(`tail -n 50`)
- IPC 채널(preload `window.jl`): `profiles.list/save/delete`, `connect(profileId, passphrase?)`, `disconnect`, `status:onUpdate`, `session.start(presetId)`, `session.stop(name)`, `session.kill(name)`,
  `nx.set(on)`, `term.open({attach?:string})→id`, `term.write(id,data)`, `term.resize(id,c,r)`, `term.close(id)`, `term:onData`, `web.show(bounds)`/`web.hide()`/`web.reload()`, `hostkey:onAsk`→응답
- [ ] 테스트: ssh2 `Server`로 띄운 로컬 테스트 서버에 키 인증 접속 → `exec('echo hi')` stdout `hi\n`; 서버 종료 후 `exec` → reject '연결이 끊겼습니다'
- [ ] 구현, `npm test`, Commit

### Task 4: 렌더러 UI

**Files:** Create `src/renderer/{index.html,styles.css,app.ts,login.ts,sidebar.ts,startForm.ts,tabs.ts}`

- 승인된 샘플 배치 그대로: 로그인 → 상단 연결 바 + 왼쪽 사이드바(상태, NoMachine 버튼, 실행 중 카드, 프리셋 목록) + 오른쪽 탭(웹 GUI, 세션 터미널, 셸, +) 및 시작 폼(명령 미리보기, "기본값으로 실행" 스위치, [기본값으로 바로 시작])
- 라이트/다크 모드는 `prefers-color-scheme`
- [ ] `npm run build` 성공, `npm start`로 로그인 화면이 뜸
- [ ] Commit

### Task 5: 검증·문서

- [ ] Task 3 테스트 서버를 쓰는 `scripts/dev-ssh-server.mjs`로 앱 접속·터미널 수동 확인, 스크린샷
- [ ] README: 설치, `ssh-copy-id`, sudoers 한 줄, 빌드(`npm run dist`), 실차 확인 절차
- [ ] Commit

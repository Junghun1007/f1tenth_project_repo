#!/usr/bin/env python3
"""RGB <-> IR 차선 전환 측정 (일회용, 측정 뒤 tools/tunnel_switch_probe 폴더째 삭제).

터널 없이 TCN에 강제 판정(/tunnel_tcn/state_override inside/outside)을 보내 실제 TCN → 선택기 → 제어기
경로로 진입·탈출을 반복한다. 설정(S1~S4)마다 auto_drive를 mode:=detect로 직접 실행하고 끝나면 끈다.
사람이 할 일은 실행(run.sh)과 끝날 때까지 기다리기뿐이다. 웹 화면은 열 필요 없다(같은 차에서 API만 읽음).

  S1 기준                     : 기능 모두 끔 (TCN 판정 즉시 전환)
  S2 valid handover            : tunnel_valid_handover:=true
  S3 valid handover + 안 RGB 10: + tunnel_inside_rgb_fps:=10
  S4 valid handover + 안 RGB 15: + tunnel_inside_rgb_fps:=15

prearm은 실제 TCN 진입 점수가 필요해서 이 방식으로는 켜지지 않는다(측정 안 함).
차는 컬러 차선 위에 정지. 자동 주행 명령은 나가지 않는다(mode:=detect).
Python 3.8 호환.
"""
import argparse
import bisect
import csv
import json
import math
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time
import urllib.request

# launch 기본값이 바뀌어도 같은 비교가 되도록 인자를 모두 명시 (IR yaw 보정은 launch 기본값을 따름)
CONFIGS = {
    'S1': ('기준 (기능 끔)', ['tunnel_valid_handover:=false', 'tunnel_inside_rgb_fps:=5']),
    'S2': ('valid handover', ['tunnel_valid_handover:=true', 'tunnel_inside_rgb_fps:=5']),
    'S3': ('valid handover + 터널 안 RGB 10 FPS', ['tunnel_valid_handover:=true', 'tunnel_inside_rgb_fps:=10']),
    'S4': ('valid handover + 터널 안 RGB 15 FPS', ['tunnel_valid_handover:=true', 'tunnel_inside_rgb_fps:=15']),
}
BASE_LAUNCH = ['ros2', 'launch', 'vehicle_bringup', 'auto_drive.launch.py', 'tunnel_enabled:=true', 'mode:=detect']
LANE_TOPICS = {'rgb_raw': None, 'ir_raw': '/ir_bev_line_detection/result',
               'rgb_fwd': '/tunnel/lane_result/rgb', 'ir_fwd': '/tunnel/lane_result/ir'}
ROSOUT_KEYS = ('Tunnel', 'IR CAMERA', 'IR BEV', 'INSIDE RGB BEV', 'IMU stabilization', 'RGB EXPOSURE',
               'MODEL CHECK', 'lane source', 'ENTRY', 'EXIT', 'FPS:', 'tunnel ')
HANDOVER_RE = re.compile(r'Tunnel handover (\{.*\})')
GR3D_RE = re.compile(r'GR3D_FREQ (\d+)%')
CPU_RE = re.compile(r'CPU \[([^\]]*)\]')
RAM_RE = re.compile(r'RAM (\d+)/(\d+)MB')


def now():
    return time.monotonic()


# ---------------------------------------------------------------- 차선 기하 (tunnel_selection.hpp metric_path_ready 이식)
class PathRules:
    frame_id = 'front_axle_bev'
    minimum_points, minimum_span, minimum_x, maximum_x, maximum_gap = 8, .12, .05, 2.20, .15
    x_max, y_max, mpp = 3., .6, .01


def _close(a, b, rel=1e-4):
    return abs(a - b) <= rel * max(abs(a), abs(b))


def lane_path(m, rules=PathRules):
    """(선택기 기준 유효 경로 여부, 연속 경로 [(x, y)] 앞차축 기준 m). 제어기도 같은 조건을 쓴다."""
    width, height = float(m.source_width), float(m.source_height)
    if width <= 0 or height <= 0:
        return False, []
    sx, sy = m.centerline_bev_width_m / width, m.centerline_bev_height_m / height
    pts, sup = m.centerline_points, m.centerline_support
    count = len(pts)
    if (not m.centerline_valid or m.centerline_sample_limit_reached or not 1 <= m.state <= 3 or
            m.header.frame_id != rules.frame_id or not (math.isfinite(sx) and math.isfinite(sy)) or sx <= 0 or sy <= 0 or
            not _close(sx, rules.mpp) or not _close(sy, rules.mpp) or not _close(width * sx, 2 * rules.y_max) or
            not _close(height * sy, rules.x_max) or count < 2 or count > 10000 or count != len(sup)):
        return False, []
    limit_x = width + m.padding_left + m.padding_right
    raw = []
    for p, s in zip(pts, sup):
        if not 1 <= s <= 4 or not all(math.isfinite(v) for v in (p.x, p.y, p.z)) or abs(p.z) > 1e-6 or \
                p.x < 0 or p.x >= limit_x or p.y < 0 or p.y >= height:
            return False, []
        raw.append((rules.x_max - (p.y + .5) * sy, rules.y_max - (p.x - m.padding_left + .5) * sx))
    path, span = [], 0.
    for x, y in raw:
        if not rules.minimum_x <= x <= rules.maximum_x:
            if path:
                break
            continue
        if path:
            gap = math.hypot(x - path[-1][0], y - path[-1][1])
            if gap < 1e-5:
                continue
            if gap > rules.maximum_gap:
                break
            span += gap
        path.append((x, y))
    return len(path) >= rules.minimum_points and span >= rules.minimum_span, path


def boundary_y(m, points, x0, rules=PathRules, tolerance=.03):
    """차선 경계 점들(BEV 픽셀) 중 전방 x0에 가장 가까운 점의 y (m), 3 cm 안에 없으면 None."""
    width, height = float(m.source_width), float(m.source_height)
    if width <= 0 or height <= 0 or not points:
        return None
    sx, sy = m.centerline_bev_width_m / width, m.centerline_bev_height_m / height
    best = None
    for p in points:
        x = rules.x_max - (p.y + .5) * sy
        if abs(x - x0) <= tolerance and (best is None or abs(x - x0) < best[0]):
            best = (abs(x - x0), rules.y_max - (p.x - m.padding_left + .5) * sx)
    return None if best is None else best[1]


def y_at(path, x0):
    for (xa, ya), (xb, yb) in zip(path, path[1:]):
        if (xa - x0) * (xb - x0) <= 0 and xa != xb:
            return ya + (yb - ya) * (x0 - xa) / (xb - xa)
    return None


# ---------------------------------------------------------------- 수집
class Recorder:
    """모든 관측을 수신 시각(monotonic)과 함께 보관. 스레드 안전. lane_stream.csv는 바로 기록."""

    def __init__(self, out):
        self.lock = threading.Lock()
        self.lanes = {k: [] for k in LANE_TOPICS}   # key -> [(t, ready, y05, y10, far_x)]
        self.events = []     # (t, kind, detail)  kind: tunnel_state / selected_source / compute_source / override / config
        self.tcn = []        # (t, state, status, entry, exit, event_type, forced, override)
        self.handovers = []  # (t, target, reason, total_ms)
        self.gpu = []        # (t, gr3d, cpu_avg, ram_mb)
        self.rosout = []
        self.runtime = []    # (t, node, stage, fps, mean_ms, p95_ms)  /auto/runtime_metrics (가만히 두는 구간)
        self.steady = []     # dict(config, t0, t1, threads, superseded, ...)
        self.telemetry, self.telemetry_t = None, None
        self.config = ''
        self.lane_file = open(os.path.join(out, 'lane_stream.csv'), 'w', newline='')
        self.lane_csv = csv.writer(self.lane_file)
        self.lane_csv.writerow(['t', 'config', 'topic', 'stamp', 'centerline_valid', 'path_ready', 'points',
                                'far_x_m', 'y_at_0.5m', 'y_at_1.0m', 'left_y_at_0.5m', 'right_y_at_0.5m'])

    def lane(self, key, m):
        t = now()
        ready, path = lane_path(m)
        y05, y10 = (y_at(path, .5), y_at(path, 1.)) if ready else (None, None)
        far = max(x for x, _ in path) if path else None
        left = boundary_y(m, getattr(m, 'left_points', ()), .5)
        right = boundary_y(m, getattr(m, 'right_points', ()), .5)
        with self.lock:
            self.lanes[key].append((t, ready, y05, y10, far, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                    left, right))
            self.lane_csv.writerow(['%.4f' % t, self.config, key, '%d.%09d' % (m.header.stamp.sec, m.header.stamp.nanosec),
                                    int(m.centerline_valid), int(ready), len(m.centerline_points), r3(far), r3(y05), r3(y10),
                                    r3(left), r3(right)])

    def event(self, kind, detail):
        with self.lock:
            self.events.append((now(), kind, detail))

    def on_tcn(self, text):
        t = now()
        try:
            report = json.loads(text)
        except ValueError:
            return
        scores = report.get('scores') or {}
        event = report.get('event') or {}
        with self.lock:
            self.tcn.append((t, report.get('state'), report.get('status'), scores.get('entry'), scores.get('exit'),
                             event.get('type'), event.get('forced'), report.get('state_override')))

    def on_rosout(self, name, text):
        t = now()
        with self.lock:
            self.rosout.append('%.3f [%s] %s' % (t, name, text))
            match = HANDOVER_RE.search(text)
            if match:
                try:
                    h = json.loads(match.group(1))
                    self.handovers.append((t, h.get('target'), h.get('reason'), h.get('total_ms')))
                except ValueError:
                    pass

    def on_runtime(self, text):
        try:
            r = json.loads(text)
        except ValueError:
            return
        with self.lock:
            self.runtime.append((now(), r.get('node'), r.get('stage'), r.get('fps'), r.get('mean_ms'), r.get('p95_ms')))

    def on_tegrastats(self, line):
        t = now()
        gr3d = GR3D_RE.search(line)
        cpu = CPU_RE.search(line)
        ram = RAM_RE.search(line)
        cpu_values = [int(v) for v in re.findall(r'(\d+)%@', cpu.group(1))] if cpu else []
        with self.lock:
            self.gpu.append((t, int(gr3d.group(1)) if gr3d else None,
                             statistics.mean(cpu_values) if cpu_values else None, int(ram.group(1)) if ram else None))

    def on_telemetry(self, data):
        with self.lock:
            self.telemetry, self.telemetry_t = data, now()

    def snapshot(self):
        with self.lock:
            return self.telemetry or {}, self.telemetry_t

    def flush(self):
        with self.lock:
            self.lane_file.flush()


def r3(v):
    return '' if v is None else '%.3f' % v


class Web:
    """auto_drive 웹 API를 같은 차에서 읽기만 한다 (화면 불필요). heartbeat가 있어야 텔레메트리가 나온다."""

    def __init__(self, port, rec):
        self.base = 'http://127.0.0.1:%d' % port
        self.rec = rec
        self.stop = threading.Event()

    def post(self, path, body=None):
        data = json.dumps(dict(body or {}, client='tunnel_switch_probe')).encode()
        request = urllib.request.Request(self.base + path, data=data, headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=3) as response:
                return json.loads(response.read().decode() or '{}')
        except Exception:   # noqa: BLE001
            return None

    def alive(self):
        return self.post('/api/heartbeat') is not None

    def start(self):
        threading.Thread(target=self._heartbeat, daemon=True).start()
        threading.Thread(target=self._events, daemon=True).start()

    def _heartbeat(self):
        while not self.stop.is_set():
            self.post('/api/view', {'preview': False, 'bev': False, 'camera': False})
            self.post('/api/heartbeat')
            self.stop.wait(0.3)

    def _events(self):
        while not self.stop.is_set():
            try:
                with urllib.request.urlopen(self.base + '/api/events', timeout=5) as stream:
                    for raw in stream:
                        if self.stop.is_set():
                            return
                        line = raw.decode('utf-8', 'replace').strip()
                        if line.startswith('data: '):
                            try:
                                self.rec.on_telemetry(json.loads(line[6:]))
                            except ValueError:
                                pass
            except Exception:   # noqa: BLE001 - launch 재시작 중에는 끊긴다
                self.stop.wait(0.5)


class Ros:
    def __init__(self, rec, rgb_topic):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
        from rcl_interfaces.msg import Log
        from line_detactor_msgs.msg import LaneResult
        self.rclpy, self.String = rclpy, String
        rclpy.init()
        self.node = Node('tunnel_switch_probe')
        sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                            history=HistoryPolicy.KEEP_LAST)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST)
        topics = dict(LANE_TOPICS, rgb_raw=rgb_topic)
        self.subs = [self.node.create_subscription(LaneResult, topic, (lambda key: lambda m: rec.lane(key, m))(key), sensor)
                     for key, topic in topics.items()]
        for key in ('state', 'selected_source', 'compute_source'):
            self.subs.append(self.node.create_subscription(
                String, '/tunnel/' + key, (lambda k: lambda m: rec.event(k, m.data))(key), latched))
        self.subs.append(self.node.create_subscription(String, '/tunnel_tcn/result', lambda m: rec.on_tcn(m.data), reliable))
        self.subs.append(self.node.create_subscription(
            Log, '/rosout', lambda m: rec.on_rosout(m.name, m.msg) if any(k in m.msg for k in ROSOUT_KEYS) else None,
            QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST)))
        # TCN 노드와 같은 QoS (선택기의 강제 IR 버튼과 같은 토픽)
        self.override = self.node.create_publisher(String, '/tunnel_tcn/state_override', latched)
        # 단계별 런타임 계측 (웹 GUI와 같은 토픽: 켜기 명령이 2초 안에 다시 와야 계속 켜져 있음)
        from std_msgs.msg import Bool
        self.Bool = Bool
        self.metrics_enable = self.node.create_publisher(Bool, '/auto/runtime_metrics/enabled', latched)
        self.subs.append(self.node.create_subscription(String, '/auto/runtime_metrics', lambda m: rec.on_runtime(m.data),
                                                       QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                                                                  durability=DurabilityPolicy.VOLATILE,
                                                                  history=HistoryPolicy.KEEP_LAST)))
        self.rec = rec
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def send_override(self, command):
        message = self.String()
        message.data = command
        self.override.publish(message)
        self.rec.event('override', command)

    def runtime_metrics(self, enabled):
        message = self.Bool()
        message.data = enabled
        self.metrics_enable.publish(message)

    def close(self):
        try:
            self.node.destroy_node()
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:   # noqa: BLE001
            pass


class Tegrastats:
    def __init__(self, rec, out, interval_ms=500):
        self.proc = None
        if not shutil.which('tegrastats'):
            print('  ! tegrastats 없음: GPU 부하는 기록하지 않음')
            return
        self.log = open(os.path.join(out, 'tegrastats.log'), 'w')
        try:
            self.proc = subprocess.Popen(['tegrastats', '--interval', str(interval_ms)], stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, universal_newlines=True, start_new_session=True)
        except OSError as error:
            print('  ! tegrastats 실행 실패 (%s): GPU 부하는 기록하지 않음' % error)
            return

        def pump():
            for line in self.proc.stdout:
                t = now()
                self.log.write('%.3f %s' % (t, line))
                rec.on_tegrastats(line)
        threading.Thread(target=pump, daemon=True).start()

    def close(self):
        if self.proc and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except OSError:
                pass


def thread_ticks():
    """{tid: (pid, 프로세스 이름, 스레드 이름, utime+stime 틱)} — 모든 프로세스의 모든 스레드."""
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open('/proc/%s/comm' % pid) as stream:
                process = stream.read().strip()
            tasks = os.listdir('/proc/%s/task' % pid)
        except OSError:
            continue
        for tid in tasks:
            try:
                with open('/proc/%s/task/%s/stat' % (pid, tid)) as stream:
                    stat = stream.read()
            except OSError:
                continue
            name = stat[stat.find('(') + 1:stat.rfind(')')]
            fields = stat[stat.rfind(')') + 2:].split()
            out[int(tid)] = (int(pid), process, name, int(fields[11]) + int(fields[12]))
    return out


def thread_cpu(start, end, seconds):
    """구간 동안 스레드별 CPU % (100 = 코어 하나)."""
    hz = os.sysconf('SC_CLK_TCK')
    rows = []
    for tid, (pid, process, name, ticks) in end.items():
        before = start.get(tid)
        used = ticks - (before[3] if before and before[0] == pid else 0)
        if used > 0:
            rows.append((100. * used / hz / seconds, pid, process, name, tid))
    return sorted(rows, reverse=True)


class Aborted(Exception):
    pass


# ---------------------------------------------------------------- 실행
class Runner:
    def __init__(self, args, rec, ros, web, out):
        self.args, self.rec, self.ros, self.web, self.out = args, rec, ros, web, out
        self.proc = None
        self.trials = []   # dict(config, trial, t_in, t_out, t_next)
        self.ir_profile = None   # 측정용 IR(터널 안) 노출: 첫 설정에서 정하고 이후 설정에 그대로 씀
        self.sweep = []          # (exposure_us, iso, flood, IR 결과 수, 유효율)

    def log(self, text):
        line = '[%s] %s' % (time.strftime('%H:%M:%S'), text)
        print(line, flush=True)
        with open(os.path.join(self.out, 'progress.log'), 'a') as stream:
            stream.write(line + '\n')

    def check_launch(self):
        if self.proc and self.proc.poll() is not None:
            raise Aborted('auto_drive launch가 종료됨 (exit %s): launch_%s.log 확인' % (self.proc.returncode, self.rec.config))

    def check_safe(self):
        self.check_launch()
        data, t = self.rec.snapshot()
        if t is None:
            return
        if data.get('state') in ('DRIVING', 'ARMING', 'STOPPING'):
            raise Aborted('상태 %s: 측정 중에는 자동 주행하지 않아야 함' % data.get('state'))
        speed = (data.get('vehicle') or {}).get('speed')
        if speed is not None and abs(speed) > self.args.max_speed:
            raise Aborted('속도 %.2f m/s: 차가 움직임. 정지시킨 뒤 다시 실행' % speed)

    def sleep(self, seconds):
        end = now() + seconds
        while now() < end:
            self.check_safe()
            time.sleep(min(.05, max(0., end - now())))

    def wait(self, predicate, timeout, what):
        end = now() + timeout
        while now() < end:
            self.check_safe()
            if predicate():
                return
            time.sleep(.1)
        raise Aborted('%s: %.0f s 안에 준비되지 않음' % (what, timeout))

    def start_launch(self, name, extra):
        cmd = BASE_LAUNCH + extra + self.args.launch_arg
        self.log('%s 실행: %s' % (name, ' '.join(cmd)))
        self.rec.config = name
        self.rec.event('config', name)
        self.launch_log = open(os.path.join(self.out, 'launch_%s.log' % name), 'w')
        self.proc = subprocess.Popen(cmd, stdout=self.launch_log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop_launch(self):
        if not self.proc:
            return
        if self.proc.poll() is None:
            self.log('auto_drive 종료 중...')
            for sig, wait in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(self.proc.pid, sig)
                except OSError:
                    break
                try:
                    self.proc.wait(wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        self.proc = None
        self.launch_log.close()
        end = now() + 20   # 웹 포트가 닫히고 OAK 장치가 풀릴 때까지
        while now() < end and self.web.alive():
            time.sleep(.5)
        time.sleep(self.args.device_release_sec)

    def wait_ready(self):
        self.wait(lambda: self.rec.snapshot()[1] is not None and now() - self.rec.snapshot()[1] < 2, 180, '웹 텔레메트리')
        data = self.rec.snapshot()[0]
        if not (data.get('tunnel') or {}).get('enabled'):
            raise Aborted('터널 기능이 꺼진 채로 실행됨')
        if data.get('mode') != 'detect':
            raise Aborted('mode=%s: mode:=detect가 아님' % data.get('mode'))
        self.log('  모델 READY · 카메라 자세 · IMU 안정화 보정 대기 (차를 움직이지 마세요)')

        def ready():
            r = self.rec.snapshot()[0].get('readiness') or {}
            return r.get('lane_model_ready') and r.get('attitude_ok') and r.get('ir_model_ready', True) and \
                r.get('imu_calibrated', True)
        self.wait(ready, self.args.ready_timeout, '모델·자세·IMU 보정')
        start = now()
        self.wait(lambda: any(t >= start for t, *_ in self.rec.lanes['rgb_raw'][-5:]), 30, 'RGB 차선 결과')
        self.wait(lambda: any(t >= start and s and s.startswith('LIVE') for t, _, s, *_ in self.rec.tcn[-5:]), 30,
                  'TCN LIVE')
        self.wait(lambda: self.state() == 'OUTSIDE', 10, '터널 상태 OUTSIDE')
        self.sleep(2)

    # ---- 측정용 IR 노출 (밝은 실내에서 터널용 20 ms·ISO500·플러드는 포화) ----
    def apply_ir_profile(self, profile):
        exposure, iso, flood = profile
        reply = self.web.post('/api/params', {'changes': {
            'ir_cam.inside_exposure_us': float(exposure), 'ir_cam.inside_iso': float(iso),
            'ir_cam.inside_flood': float(flood), 'ir_cam.inside_dot': 0.0}})
        if not reply or not reply.get('ok', False):
            raise Aborted('IR 노출 설정 실패: %s' % (reply or {}).get('reason', '응답 없음'))
        self.rec.event('ir_profile', '%d/%d/%.2f' % (exposure, iso, flood))
        self.sleep(.5)

    def inside_window(self, seconds):
        """측정하지 않는 진입 → seconds 유지 → 탈출. 터널 안 마지막 1.5초의 IR (결과 수, 유효율)."""
        self.ros.send_override('inside')
        self.sleep(seconds)
        end = now()
        with self.rec.lock:
            ir = window(self.rec.lanes['ir_raw'], end - 1.5, end)
        self.ros.send_override('outside')
        self.sleep(1.5)
        return len(ir), (sum(1 for r in ir if r[1]) / len(ir) if ir else 0.)

    def choose_ir_exposure(self):
        if self.args.ir_exposure_us:
            return (self.args.ir_exposure_us, self.args.ir_iso, self.args.ir_flood)
        self.log('  IR 노출 자동 선택: %s us (ISO %d, 플러드 %.1f)' % (
            '/'.join(str(e) for e in self.args.ir_sweep), self.args.ir_iso, self.args.ir_flood))
        best = None
        for exposure in self.args.ir_sweep:
            profile = (exposure, self.args.ir_iso, self.args.ir_flood)
            self.apply_ir_profile(profile)
            count, valid = self.inside_window(3.0)
            self.sweep.append((exposure, self.args.ir_iso, self.args.ir_flood, count, round(valid, 2)))
            self.log('    %5d us: IR 결과 %d개, 유효 %.0f%%' % (exposure, count, valid * 100))
            if best is None or valid > best[0] + 1e-9:
                best = (valid, profile)
        if best[0] <= 0:   # 모두 무효면 차이가 없으므로 중간값 (2000 µs에 가장 가까운 후보)
            best = (0., (min(self.args.ir_sweep, key=lambda e: abs(e - 2000)), self.args.ir_iso, self.args.ir_flood))
        self.log('  → %d us 사용 (유효 %.0f%%)%s' % (best[1][0], best[0] * 100,
                 '  ! 모든 노출에서 IR 무효: "IR 유효 가정" 지표로 판단' if best[0] <= 0 else ''))
        return best[1]

    def steady_window(self, name):
        """터널 밖에서 가만히 두고 스레드별 CPU·단계별 런타임·카메라 덮어쓰기·RGB 프레임 손실을 잰다."""
        seconds = self.args.steady_sec
        self.log('  터널 밖 정상 상태 %.0f s 측정 (스레드 CPU · 단계별 처리 시간 · 프레임 손실)' % seconds)
        self.ros.runtime_metrics(True)
        self.sleep(1.5)   # 첫 1초 묶음은 버린다
        t0, start = now(), thread_ticks()
        end_at = t0 + seconds
        while now() < end_at:
            self.ros.runtime_metrics(True)
            self.sleep(min(1., max(0., end_at - now())))
        t1, end = now(), thread_ticks()
        self.ros.runtime_metrics(False)
        threads = thread_cpu(start, end, t1 - t0)
        self.rec.steady.append(dict(config=name, t0=t0, t1=t1, threads=threads))
        top = ', '.join('%s/%s %.0f%%' % (r[2], r[3], r[0]) for r in threads[:5])
        self.log('    CPU 상위 스레드: %s' % top)

    def warm_up(self):
        """측정 전 한 번 진입·탈출 (IR 첫 기동 지연이 측정 1회에 섞이지 않게)."""
        self.inside_window(2.0)

    def state(self):
        with self.rec.lock:
            states = [d for _, k, d in self.rec.events if k == 'state']
        return states[-1] if states else None

    def run_config(self, name):
        title, extra = CONFIGS[name]
        self.start_launch(name, extra)
        try:
            self.wait_ready()
            if self.ir_profile is None:
                self.ir_profile = self.choose_ir_exposure()
            self.apply_ir_profile(self.ir_profile)
            if self.args.steady_sec > 0 and name == self.args.steady_config:
                self.steady_window(name)
            self.warm_up()
            self.log('  %s (%s): 진입·탈출 %d회 (밖 %.0f s / 안 %.0f s)' % (
                name, title, self.args.trials, self.args.outside_sec, self.args.inside_sec))
            for index in range(1, self.args.trials + 1):
                self.sleep(self.args.outside_sec)
                t_in = now()
                self.ros.send_override('inside')
                self.sleep(self.args.inside_sec)
                t_out = now()
                self.ros.send_override('outside')
                if self.trials and self.trials[-1]['config'] == name:
                    self.trials[-1]['t_next'] = t_in
                self.trials.append(dict(config=name, trial=index, t_in=t_in, t_out=t_out, t_next=None))
                self.log('    #%d 완료' % index)
                self.rec.flush()
            self.sleep(self.args.outside_sec)
            self.trials[-1]['t_next'] = now()
        finally:
            last = self.trials[-1] if self.trials and self.trials[-1]['config'] == name else None
            if last and last['t_next'] is None:   # 중간에 멈춰도 마지막 탈출까지 분석
                last['t_next'] = now()
            self.ros.send_override('resume_outside')
            time.sleep(1)
            self.stop_launch()


# ---------------------------------------------------------------- 분석
def window(rows, start, end):
    times = [r[0] for r in rows]
    return rows[bisect.bisect_left(times, start):bisect.bisect_right(times, end)]


def max_gap(times, start, end):
    """[start, end] 동안 가장 긴 공백 (양 끝 포함). times는 정렬됨."""
    points = [start] + [t for t in times if start <= t <= end] + [end]
    return max(b - a for a, b in zip(points, points[1:]))


def fps(rows, start, end):
    count = len(window(rows, start, end))
    return count / (end - start) if end > start else None


def analyze_transition(rec, trial, kind):
    """kind = entry(t_in, 목표 IR) / exit(t_out, 목표 RGB)."""
    t_cmd = trial['t_in'] if kind == 'entry' else trial['t_out']
    t_end = trial['t_out'] if kind == 'entry' else (trial['t_next'] or t_cmd + 5)
    target = 'ir' if kind == 'entry' else 'rgb'
    rel = lambda t: None if t is None else round((t - t_cmd) * 1000)   # noqa: E731 - ms
    first = lambda seq: seq[0] if seq else None   # noqa: E731
    with rec.lock:
        tcn = [r for r in rec.tcn if t_cmd <= r[0] <= t_end]
        events = [e for e in rec.events if t_cmd <= e[0] <= t_end]
        handover = [h for h in rec.handovers if t_cmd <= h[0] <= t_end and h[1] == target.upper()]
        raw = window(rec.lanes[target + '_raw'], t_cmd, t_end)
        fwd = window(rec.lanes[target + '_fwd'], t_cmd, t_end)
        both_fwd = sorted(window(rec.lanes['rgb_fwd'], t_cmd - 1, t_end) + window(rec.lanes['ir_fwd'], t_cmd - 1, t_end))
        old_valid_fwd = [r[0] for r in window(rec.lanes[('rgb' if target == 'ir' else 'ir') + '_fwd'], t_cmd, t_end) if r[1]]
    tcn_event = first([r[0] for r in tcn if r[5] == kind])
    states = [d for t, k, d in events if k == 'state']
    selected = first([t for t, k, d in events if k == 'selected_source' and d == target.upper()])
    valid_fwd = [r[0] for r in both_fwd if r[1]]
    horizon = min(t_end, t_cmd + 3)
    return {
        'tcn_event_ms': rel(tcn_event),
        'state_path': '>'.join(states),
        'selected_ms': rel(selected),
        'first_target_raw_ms': rel(first([r[0] for r in raw])),
        'first_target_valid_raw_ms': rel(first([r[0] for r in raw if r[1]])),
        'first_target_fwd_ms': rel(first([r[0] for r in fwd])),
        'first_target_valid_fwd_ms': rel(first([r[0] for r in fwd if r[1]])),
        'handover_reason': handover[0][2] if handover else '',
        'handover_total_ms': handover[0][3] if handover else None,
        # 제어기 기준: 유효 경로가 안 들어온 가장 긴 시간. 전환 전 1초(평상시 기준) vs 전환 후 3초
        'steady_gap_ms': round(max_gap(valid_fwd, t_cmd - 1, t_cmd) * 1000),
        'blind_ms': round(max_gap(valid_fwd, t_cmd, horizon) * 1000),
        'any_fwd_gap_ms': round(max_gap([r[0] for r in both_fwd], t_cmd, horizon) * 1000),
        # 새 출처 결과가 유효였다고 가정: 옛 출처 유효 전달이 끊긴 뒤 새 출처 결과가 처음 도착하기까지
        'assumed_blind_ms': round(max_gap(sorted(old_valid_fwd + [r[0] for r in raw]), t_cmd, horizon) * 1000),
    }


def frame_loss(rows, period=1 / 60.):
    """촬영 시각 간격으로 빠진 프레임 비율(%), 수신 간격 p90(ms)."""
    stamps = [r[5] for r in rows]
    gaps = [b - a for a, b in zip(stamps, stamps[1:]) if b > a]
    if not gaps:
        return None, None
    slots = [max(1, round(g / period)) for g in gaps]
    recv = sorted((b[0] - a[0]) * 1000 for a, b in zip(rows, rows[1:]))
    return round(100. * sum(n - 1 for n in slots) / sum(slots), 1), round(recv[int(len(recv) * .9)], 1)


def analyze_phase(rec, trial):
    """터널 안(진입 1 s 뒤 ~ 탈출) / 밖(탈출 1 s 뒤 ~ 다음 진입) 처리 빈도·유효율·RGB↔IR 중앙선 차이·GPU."""
    t_in, t_out, t_next = trial['t_in'], trial['t_out'], trial['t_next'] or trial['t_out'] + 5
    a, b = t_in + 1, t_out
    with rec.lock:
        ir = window(rec.lanes['ir_raw'], a, b)
        rgb_in = window(rec.lanes['rgb_raw'], a, b)
        rgb_out = window(rec.lanes['rgb_raw'], t_out + 1, t_next)
        gpu_in = [g for g in window(rec.gpu, a, b) if g[1] is not None]
        gpu_out = [g for g in window(rec.gpu, t_out + 1, t_next) if g[1] is not None]
    rgb_times = [r[0] for r in rgb_in]
    d05, d10, dl, dr = [], [], [], []
    for t, ready, y05, y10, *_ in ir:   # 수신 시각이 가장 가까운 RGB (50 ms 안)와 비교: IR - RGB (+ = IR이 왼쪽)
        if not ready:
            continue
        i = bisect.bisect_left(rgb_times, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(rgb_in) and abs(rgb_in[j][0] - t) <= .05 and rgb_in[j][1]]
        if not near:
            continue
        r = rgb_in[min(near, key=lambda j: abs(rgb_in[j][0] - t))]
        if y05 is not None and r[2] is not None:
            d05.append(y05 - r[2])
        if y10 is not None and r[3] is not None:
            d10.append(y10 - r[3])
        own = ir[[x[0] for x in ir].index(t)]
        if own[6] is not None and r[6] is not None:
            dl.append(own[6] - r[6])
        if own[7] is not None and r[7] is not None:
            dr.append(own[7] - r[7])
    ratio = lambda rows: round(sum(1 for r in rows if r[1]) / len(rows), 2) if rows else None   # noqa: E731
    mean = lambda vs: round(statistics.mean(vs), 1) if vs else None   # noqa: E731
    return {
        'inside_ir_fps': rnd(fps(ir, a, b)), 'inside_ir_valid': ratio(ir),
        'inside_rgb_fps': rnd(fps(rgb_in, a, b)), 'inside_rgb_valid': ratio(rgb_in),
        'outside_rgb_fps': rnd(fps(rgb_out, t_out + 1, t_next)), 'outside_rgb_valid': ratio(rgb_out),
        'outside_rgb_loss_pct': frame_loss(rgb_out)[0], 'outside_rgb_recv_p90_ms': frame_loss(rgb_out)[1],
        'ir_minus_rgb_y05_cm': rnd(statistics.median(d05) * 100 if d05 else None),
        'ir_minus_rgb_y10_cm': rnd(statistics.median(d10) * 100 if d10 else None),
        'offset_pairs': len(d10), 'offset_pairs_05': len(d05),
        'ir_minus_rgb_left05_cm': rnd(statistics.median(dl) * 100 if dl else None),
        'ir_minus_rgb_right05_cm': rnd(statistics.median(dr) * 100 if dr else None),
        'gpu_inside_pct': mean([g[1] for g in gpu_in]), 'gpu_outside_pct': mean([g[1] for g in gpu_out]),
        'cpu_inside_pct': mean([g[2] for g in gpu_in if g[2] is not None]),
    }


def rnd(v, digits=1):
    return None if v is None else round(v, digits)


def build_rows(rec, trials):
    rows = []
    for trial in trials:
        if trial['t_next'] is None:
            continue
        row = dict(config=trial['config'], trial=trial['trial'])
        for kind in ('entry', 'exit'):
            row.update({kind + '_' + k: v for k, v in analyze_transition(rec, trial, kind).items()})
        row.update(analyze_phase(rec, trial))
        rows.append(row)
    return rows


def stat_text(values, unit='ms'):
    values = [v for v in values if v is not None]
    if not values:
        return '-'
    return '중앙 %s%s / 최대 %s%s (n=%d)' % (fmt(statistics.median(values)), unit, fmt(max(values)), unit, len(values))


def fmt(v):
    return ('%.0f' % v) if abs(v) >= 10 else ('%.1f' % v)


SUPERSEDED_RE = re.compile(r'\[camera_driver\] FPS: capture=([\d.]+)/.*dropped=(\d+), superseded=(\d+)')
DETECTOR_RE = re.compile(r'\[line_detactor\] FPS: input=([\d.]+), processed=([\d.]+).*skipped=(\d+)')


def steady_text(rec):
    lines = []
    for w in rec.steady:
        t0, t1 = w['t0'], w['t1']
        seconds = t1 - t0
        with rec.lock:
            rgb = window(rec.lanes['rgb_raw'], t0, t1)
            logs = [line for line in rec.rosout if t0 <= float(line.split(' ', 1)[0]) <= t1]
            runtime = [r for r in rec.runtime if t0 <= r[0] <= t1]
            gpu = [g for g in window(rec.gpu, t0, t1) if g[1] is not None]
        loss, recv90 = frame_loss(rgb)
        lines.append('[터널 밖 정상 상태] %s, %.0f s, 차량 정지' % (w['config'], seconds))
        lines.append('  RGB 차선 결과 %.1f FPS, 빠진 프레임 %s%% (촬영 시각 기준), 수신 간격 p90 %s ms' % (
            len(rgb) / seconds, loss, recv90))
        sup = [SUPERSEDED_RE.search(line) for line in logs]
        sup = [(float(m.group(1)), int(m.group(3))) for m in sup if m]
        if len(sup) >= 2:
            lines.append('  카메라 수신 %.1f FPS, 처리 전에 덮어써진 프레임 %.1f장/s (camera_driver superseded)' % (
                statistics.mean(c for c, _ in sup), (sup[-1][1] - sup[0][1]) / max(1, len(sup) - 1)))
        else:
            lines.append('  카메라 superseded 로그 없음 (이번 빌드 전 camera_driver?)')
        det = [DETECTOR_RE.search(line) for line in logs]
        det = [(float(m.group(1)), float(m.group(2)), int(m.group(3))) for m in det if m]
        if len(det) >= 2:
            lines.append('  검출기 입력 %.1f / 처리 %.1f FPS, 처리 전에 덮어써진 입력 %.1f장/s' % (
                statistics.mean(d[0] for d in det), statistics.mean(d[1] for d in det),
                (det[-1][2] - det[0][2]) / max(1, len(det) - 1)))
        stages = {}
        for _, node, stage, f, mean_ms, p95 in runtime:
            stages.setdefault((node, stage), []).append((f, mean_ms, p95))
        for (node, stage), values in sorted(stages.items(), key=lambda kv: kv[0][1]):
            lines.append('  단계 %-20s %5.1f FPS  평균 %5.2f ms  p95 %5.2f ms  (%s)' % (
                stage, statistics.mean(v[0] for v in values), statistics.mean(v[1] for v in values),
                max(v[2] for v in values), node))
        if not stages:
            lines.append('  단계별 런타임 계측 없음')
        if gpu:
            lines.append('  GPU(GR3D) 평균 %.0f%% (최대 %d)  CPU 코어 평균 %.0f%%' % (
                statistics.mean(g[1] for g in gpu), max(g[1] for g in gpu),
                statistics.mean(g[2] for g in gpu if g[2] is not None)))
        processes = {}
        for cpu, pid, process, name, tid in w['threads']:
            processes[(pid, process)] = processes.get((pid, process), 0) + cpu
        lines.append('  프로세스 CPU (100% = 코어 1개): ' + ', '.join(
            '%s %.0f%%' % (p[1], c) for p, c in sorted(processes.items(), key=lambda kv: -kv[1])[:8]))
        lines.append('  스레드 CPU 상위:')
        for cpu, pid, process, name, tid in w['threads'][:15]:
            lines.append('    %5.1f%%  %-18s %-18s tid %d' % (cpu, process, name, tid))
        lines.append('')
    return lines


def summarize(rows, options, sweep=(), profile=None, steady=()):
    lines = ['RGB <-> IR 차선 전환 측정 요약 (터널 없이 TCN 강제 판정, 정지 상태)',
             '맹목 = 제어기에 유효 경로가 안 들어온 가장 긴 시간 (전환 뒤 3초). 평상시 = 전환 전 1초 동안 같은 값',
             '유효 가정 = 새 출처 결과가 도착하기만 하면 유효로 본 값 (IR이 실내에서 무효일 때 이 값으로 판단)', '']
    for name in [c for c in CONFIGS if any(r['config'] == c for r in rows)]:
        group = [r for r in rows if r['config'] == name]
        lines.append('[%s] %s  (%d회, 예열 1회 뒤 측정)' % (name, CONFIGS[name][0], len(group)))
        for kind, label in (('entry', '진입 RGB→IR'), ('exit', '탈출 IR→RGB')):
            lines.append('  %s' % label)
            lines.append('    맹목                 %s' % stat_text([r[kind + '_blind_ms'] for r in group]))
            lines.append('    맹목 (새 출처 유효 가정) %s' % stat_text([r[kind + '_assumed_blind_ms'] for r in group]))
            lines.append('    평상시 최대 공백      %s' % stat_text([r[kind + '_steady_gap_ms'] for r in group]))
            lines.append('    TCN 이벤트            %s' % stat_text([r[kind + '_tcn_event_ms'] for r in group]))
            lines.append('    선택 전환             %s' % stat_text([r[kind + '_selected_ms'] for r in group]))
            lines.append('    새 출처 첫 결과       %s' % stat_text([r[kind + '_first_target_raw_ms'] for r in group]))
            lines.append('    새 출처 첫 유효 결과  %s' % stat_text([r[kind + '_first_target_valid_raw_ms'] for r in group]))
            lines.append('    제어기에 첫 유효 전달 %s' % stat_text([r[kind + '_first_target_valid_fwd_ms'] for r in group]))
            reasons = {}
            for r in group:
                reasons[r[kind + '_handover_reason'] or '(로그 없음)'] = reasons.get(r[kind + '_handover_reason'] or '(로그 없음)', 0) + 1
            lines.append('    handover 사유         %s' % ', '.join('%s %d' % kv for kv in sorted(reasons.items())))
        lines.append('  터널 안: IR %s FPS (유효 %s) / RGB %s FPS (유효 %s) | 밖: RGB %s FPS' % (
            med(group, 'inside_ir_fps'), med(group, 'inside_ir_valid'), med(group, 'inside_rgb_fps'),
            med(group, 'inside_rgb_valid'), med(group, 'outside_rgb_fps')))
        lines.append('  밖 RGB 프레임 손실 %s%% (촬영 시각 기준) / 수신 간격 p90 %s ms' % (
            med(group, 'outside_rgb_loss_pct'), med(group, 'outside_rgb_recv_p90_ms')))
        lines.append('  GPU(GR3D): 안 %s%% / 밖 %s%%   CPU 평균(안) %s%%' % (
            med(group, 'gpu_inside_pct'), med(group, 'gpu_outside_pct'), med(group, 'cpu_inside_pct')))
        lines.append('  IR-RGB 중앙선 좌우 차이: 0.5 m %s cm (짝 %s개) / 1.0 m %s cm (짝 %s개)' % (
            med(group, 'ir_minus_rgb_y05_cm'), sum(r['offset_pairs_05'] for r in group),
            med(group, 'ir_minus_rgb_y10_cm'), sum(r['offset_pairs'] for r in group)))
        lines.append('  IR-RGB 경계 차이 (0.5 m): 왼쪽 %s cm / 오른쪽 %s cm  (둘이 같으면 카메라 보정, 다르면 차선 인식 차이)' % (
            med(group, 'ir_minus_rgb_left05_cm'), med(group, 'ir_minus_rgb_right05_cm')))
        ir_valid = med(group, 'inside_ir_valid')
        if ir_valid != '-' and ir_valid < .5:
            lines.append('  ! IR 유효율이 낮음: 컬러 차선이 IR에 잘 안 보이는 환경. valid handover 결과는 대기 상한(0.5 s) 영향을 받음')
        lines.append('')
    lines += list(steady)
    if sweep:
        lines.append('IR 노출 자동 선택 (ISO·플러드 고정, 터널 안 1.5초 기준): ' + ', '.join(
            '%d us 유효 %.0f%% (%d개)' % (e, v * 100, c) for e, _, _, c, v in sweep))
    if profile:
        lines.append('측정에 쓴 IR 노출: %d us / ISO %d / 플러드 %.1f / 점 투사 0 (저장 안 함, 이번 실행에만)' % profile)
    lines.append('실행 옵션: %s' % options)
    return '\n'.join(lines) + '\n'


def med(group, key):
    values = [r[key] for r in group if r.get(key) is not None]
    return '-' if not values else round(statistics.median(values), 2)


def write_results(rec, trials, out, args, sweep=(), profile=None):
    """원본 기록을 먼저 쓰고, 분석(요약)은 실패해도 원본이 남게 한다."""
    write_raw(rec, trials, out, sweep)
    try:
        return write_summary(rec, trials, out, args, sweep, profile)
    except Exception:   # noqa: BLE001 - 측정 도구: 분석 오류는 기록하고 원본으로 다시 분석
        import traceback
        text = '요약 분석 중 오류 (원본 파일은 저장됨, 그대로 보내주세요)\n' + traceback.format_exc()
        with open(os.path.join(out, 'summary.txt'), 'w') as stream:
            stream.write(text)
        return text


def write_raw(rec, trials, out, sweep):
    with rec.lock:
        with open(os.path.join(out, 'events.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t', 'kind', 'detail'])
            writer.writerows([('%.4f' % t, k, d) for t, k, d in rec.events])
        with open(os.path.join(out, 'tcn.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t', 'state', 'status', 'entry', 'exit', 'event', 'forced', 'override'])
            writer.writerows([('%.4f' % r[0],) + tuple(r[1:]) for r in rec.tcn])
        with open(os.path.join(out, 'handover.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t', 'target', 'reason', 'total_ms'])
            writer.writerows([('%.4f' % r[0],) + tuple(r[1:]) for r in rec.handovers])
        with open(os.path.join(out, 'rosout.log'), 'w') as stream:
            stream.write('\n'.join(rec.rosout) + '\n')
    with open(os.path.join(out, 'trial_windows.json'), 'w') as stream:
        json.dump(trials, stream, indent=1)
    if sweep:
        with open(os.path.join(out, 'ir_exposure_sweep.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['exposure_us', 'iso', 'flood', 'ir_results', 'valid_ratio'])
            writer.writerows(sweep)
    if rec.steady:
        with open(os.path.join(out, 'threads.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['config', 'cpu_pct', 'pid', 'process', 'thread', 'tid'])
            for w in rec.steady:
                writer.writerows([(w['config'], '%.2f' % c, pid, p, n, tid) for c, pid, p, n, tid in w['threads']])
        with open(os.path.join(out, 'runtime_metrics.csv'), 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t', 'node', 'stage', 'fps', 'mean_ms', 'p95_ms'])
            writer.writerows(rec.runtime)


def write_summary(rec, trials, out, args, sweep, profile):
    rows = build_rows(rec, trials)
    if rows:
        with open(os.path.join(out, 'trials.csv'), 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
    steady = steady_text(rec)
    text = summarize(rows, vars(args), sweep, profile, steady) if rows else \
        '측정된 전환 없음 (progress.log, launch_*.log 확인)\n\n' + '\n'.join(steady) + '\n'
    with open(os.path.join(out, 'summary.txt'), 'w') as stream:
        stream.write(text)
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--configs', default='S1,S2,S3,S4', help='쉼표로 (기본 S1,S2,S3,S4)')
    parser.add_argument('--trials', type=int, default=1, help='설정당 측정 진입·탈출 횟수 (기본 1, 예열 1회는 따로)')
    parser.add_argument('--outside-sec', type=float, default=3.0)
    parser.add_argument('--inside-sec', type=float, default=4.0)
    parser.add_argument('--ready-timeout', type=float, default=600.0, help='모델(TensorRT 첫 빌드)·IMU 보정 대기 상한 s')
    parser.add_argument('--device-release-sec', type=float, default=5.0, help='launch 종료 뒤 OAK 장치 해제 대기 s')
    parser.add_argument('--max-speed', type=float, default=0.10, help='이보다 빠르면 중단 (m/s)')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--rgb-topic', default='/line_detactor/result')
    parser.add_argument('--launch-arg', action='append', default=[], help='모든 설정에 덧붙일 launch 인자 (반복 가능)')
    parser.add_argument('--ir-exposure-us', type=int, default=0,
                        help='측정용 IR(터널 안) 노출 µs 고정 (0 = --ir-sweep에서 유효율이 가장 높은 값 자동 선택)')
    parser.add_argument('--ir-sweep', default='1000,2000,4000,8000', help='자동 선택할 노출 후보 µs')
    parser.add_argument('--ir-iso', type=int, default=100)
    parser.add_argument('--ir-flood', type=float, default=0.0)
    parser.add_argument('--steady-sec', type=float, default=15.0,
                        help='터널 밖 정상 상태 측정 시간 s (스레드 CPU·단계별 처리·프레임 손실, 0 = 끔)')
    parser.add_argument('--steady-config', default='S1', help='정상 상태를 잴 설정 (기본 S1)')
    parser.add_argument('--out', default='')
    args = parser.parse_args()
    args.steady_config = args.steady_config.strip().upper()
    args.ir_sweep = [int(v) for v in args.ir_sweep.split(',') if v.strip()]
    if not args.ir_exposure_us and not args.ir_sweep:
        parser.error('--ir-exposure-us 또는 --ir-sweep 필요')
    for value in [args.ir_exposure_us] * bool(args.ir_exposure_us) + args.ir_sweep:
        if not 1000 <= value <= 33000:
            parser.error('IR 노출은 1000~33000 µs')
    if not 100 <= args.ir_iso <= 1600 or not 0 <= args.ir_flood <= 1:
        parser.error('ISO 100~1600, 플러드 0~1')
    configs = [c.strip().upper() for c in args.configs.split(',') if c.strip()]
    unknown = [c for c in configs if c not in CONFIGS]
    if unknown:
        parser.error('알 수 없는 설정: %s' % ', '.join(unknown))
    if any(a.split(':=')[0] == 'mode' for a in args.launch_arg):
        parser.error('mode는 detect로 고정 (바꿀 수 없음)')

    out = os.path.abspath(args.out or os.path.expanduser('~/tunnel_switch_probe_%s' % time.strftime('%Y%m%d_%H%M%S')))
    os.makedirs(out, exist_ok=True)
    rec = Recorder(out)
    web = Web(args.port, rec)
    if web.alive():
        print('auto_drive가 이미 실행 중입니다 (포트 %d). 다른 launch를 모두 끈 뒤 다시 실행하세요.' % args.port)
        return 1
    def on_sigterm(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, on_sigterm)
    ros = Ros(rec, args.rgb_topic)
    gpu = Tegrastats(rec, out)
    web.start()
    runner = Runner(args, rec, ros, web, out)
    estimate = (args.steady_sec + 2 + len(configs) * (90 + 8 + args.trials * (args.outside_sec + args.inside_sec) + args.outside_sec + 25) +
                (0 if args.ir_exposure_us else len(args.ir_sweep) * 5.5)) / 60
    runner.log('결과 폴더: %s' % out)
    runner.log('설정 %s × %d회, 예상 약 %.0f분 (첫 TensorRT 빌드가 있으면 더 걸림). 끝날 때까지 차를 움직이지 마세요.' % (
        ','.join(configs), args.trials, estimate))
    status = 0
    try:
        for name in configs:
            try:
                runner.run_config(name)
            except Aborted as error:
                runner.log('  %s 중단: %s' % (name, error))
                if '속도' in str(error) or '상태' in str(error):
                    raise
                status = 1
    except Aborted as error:
        runner.log('측정 중단: %s' % error)
        status = 1
    except KeyboardInterrupt:
        runner.log('사용자 중단 (Ctrl+C): 정리 중...')
        status = 1
    finally:
        try:
            ros.send_override('resume_outside')
        except Exception:   # noqa: BLE001
            pass
        runner.stop_launch()
        web.stop.set()
        gpu.close()
        rec.flush()
        text = write_results(rec, runner.trials, out, args, runner.sweep, runner.ir_profile)
        ros.close()
        archive = shutil.make_archive(out, 'zip', os.path.dirname(out), os.path.basename(out))
        print('\n' + text)
        runner.log('끝. 이 파일을 보내주세요: %s' % archive)
    return status


if __name__ == '__main__':
    sys.exit(main())

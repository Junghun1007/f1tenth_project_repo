"""ROS RGB input, TensorRT inference and a main-thread OpenCV preview."""
from .loading_status import LoadingStatus
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory
from .features import FeatureStream, EventDecoder, sigmoid, FRAME_STATS
from .backend import TensorRTBackend
from .display import footer, mono_image

WINDOW = 'Tunnel TCN - RGB FP32'


class TunnelNode(Node):
    stats_input = False   # True: camera_driver 프레임 통계(stats_topic)를 받음
    manual_state = None
    pending_manual_event = None
    rearm_on_next_score = False
    def __init__(self):
        super().__init__('tunnel_tcn_test')
        cv2.setNumThreads(1)
        share = Path(get_package_share_directory('tunnel_tcn_test'))
        def parameter(name, default):
            return self.declare_parameter(name, default).value
        model_path = parameter('model_path', str(share / 'models/rgb_point_events_fp32.onnx'))
        cache_dir = parameter('engine_cache_dir', '~/.cache/tunnel_tcn_test')
        self.fps = float(parameter('camera_fps', 30.0))
        self.max_age = float(parameter('max_image_age_seconds', .25))
        provenance = json.loads((share / 'models/provenance.json').read_text())
        config_bytes = (share / 'models/inference_config.json').read_bytes()
        if hashlib.sha256(config_bytes).hexdigest() != provenance['config_sha256']:
            raise RuntimeError('Packaged inference config hash mismatch')
        config = json.loads(config_bytes)
        self.model_id = provenance['model_id']
        self.stream = FeatureStream(float(parameter('warmup_seconds', 2.5)), float(parameter('max_gap_seconds', .5)), config['mean'], config['std'])
        self.decoder = EventDecoder(float(parameter('threshold', .5)), float(parameter('cooldown_seconds', 1.)), parameter('initial_state', 'unknown'))
        if self.fps != 30 or not 0 <= self.decoder.threshold <= 1 or self.decoder.cooldown < 0:
            raise ValueError('This launch uses 30 FPS; invalid detector settings')
        self.get_logger().info('Loading RGB FP32 TensorRT model; first engine build can take several minutes.')
        self.model_status = self.create_publisher(String, '~/model_status', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        loading = LoadingStatus(lambda text: self.model_status.publish(String(data=text)))
        loading.stage(f'model={model_path}')
        try:
            self.backend = TensorRTBackend(model_path, cache_dir, provenance['onnx_sha256'], progress=loading.stage)
            # Includes engine load/build, buffer allocation and finite output check.
            logits = self.backend.infer(np.zeros((1, 17, 32), dtype=np.float32))
            if logits.shape != (1, 2) or not np.isfinite(logits).all():
                raise RuntimeError('Invalid TCN trial inference output')
        except Exception as error:
            loading.update(f'FAILED | {error}')
            self.get_logger().error(f'[MODEL CHECK] FAIL TCN: {error}')
            raise
        else:
            loading.update(f'READY | model={model_path} | trial inference=PASS')
        finally:
            loading.close()
        self.get_logger().info(f'[MODEL CHECK] PASS TCN | model={model_path}')
        self.get_logger().info(f'TensorRT ready: {self.backend.engine_path}')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # 통합 주행(auto_drive tunnel_enabled)에서는 camera_driver가 프레임 통계만 보낸다 (stats_topic).
        # 단독 실행은 지금처럼 영상(image_topic)을 받아 여기서 통계를 계산한다
        stats_topic = parameter('stats_topic', '')
        self.stats_input = bool(stats_topic)
        self.accept_frames_after_ns = None
        if self.stats_input and self.decoder.initial_state == 'outside':
            self.reset_service = self.create_service(Trigger, '/tunnel_tcn/reset_outside', self.reset_outside)
        if self.stats_input:
            from camera_driver.msg import TunnelFrameStats
            self.subscription = self.create_subscription(TunnelFrameStats, stats_topic, self.on_image, qos)
        else:
            self.subscription = self.create_subscription(Image, parameter('image_topic', '/camera/image_rect'), self.on_image, qos)
        self.result = self.create_publisher(String, '/tunnel_tcn/result', 10)
        self.pending = None
        self.settings = 'CAM_A RGB / auto exposure'
        self.origin_ns = None
        self.next_inference = 0.
        self.last_stamp = None
        self.last_received = None
        self.times = deque(maxlen=60)
        self.dropped = 0
        self.frame = np.zeros((400, 640), np.uint8)
        self.probabilities = np.zeros(2)
        self.last_event = None
        self.status = 'WAITING FOR CAMERA'
        self.infer_ms = self.total_ms = 0.
        self.measured_fps = 0.
        tuning_topic = parameter('tuning_topic', '')
        if tuning_topic:
            self.tuning_sub = self.create_subscription(String, tuning_topic, self.on_tuning, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.stats_input:
            self.state_override_sub = self.create_subscription(
                String, '/tunnel_tcn/state_override', self.on_state_override, QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_image(self, message):
        self.pending = message

    def on_state_override(self, message):
        command = message.data
        if command == 'reset_outside':
            self.manual_state = self.pending_manual_event = None
            self.rearm_on_next_score = False
            self.reset_drive_history()
            return
        if command == 'auto':
            self.rearm_on_next_score = self.manual_state is not None
            self.manual_state = self.pending_manual_event = None
            return
        if command not in ('inside', 'outside', 'resume_outside'):
            return
        state = 'inside' if command == 'inside' else 'outside'
        if command != 'resume_outside' or self.decoder.state != 'outside':
            self.pending_manual_event = 'entry' if state == 'inside' else 'exit'
        self.decoder.state = state
        self.manual_state = state if command != 'resume_outside' else None
        self.rearm_on_next_score = self.manual_state is None

    def on_tuning(self, message):
        try:
            tuning = json.loads(message.data)
            threshold = tuning['threshold']
            cooldown = tuning['cooldown_seconds']
            warmup = tuning['warmup_seconds']
            max_gap = tuning['max_gap_seconds']
            max_age = tuning['max_image_age_seconds']
            values = (threshold, cooldown, warmup, max_gap, max_age)
            if not all(type(value) in (int, float) and math.isfinite(value) for value in values):
                raise ValueError('expected finite numbers')
            if not (0 <= threshold <= 1 and cooldown >= 0 and warmup >= 0 and max_gap > 0 and max_age >= 0):
                raise ValueError('parameter out of range')
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self.get_logger().warning(f'Ignoring tunnel TCN tuning: {error}')
            return
        if threshold != self.decoder.threshold and self.status.startswith('LIVE'):
            # Use the last scores as the crossing baseline and keep the tunnel state and cooldown history.
            self.decoder.active = self.probabilities >= threshold
        self.decoder.threshold = threshold
        self.decoder.cooldown = cooldown
        self.stream.warmup_seconds = warmup
        self.stream.max_gap_seconds = max_gap
        self.max_age = max_age

    def clear_history(self, new_drive=False):
        self.stream.reset()
        self.decoder.reset() if new_drive else self.decoder.pause()
        self.origin_ns = self.last_stamp = None
        self.next_inference = 0.
        self.times.clear()
        self.probabilities = np.zeros(2)
        self.status = f'WARMUP {self.stream.warmup_seconds:.1f}s'
        if new_drive:
            self.last_event = None

    def reset_outside(self, _request, response):
        if self.manual_state is not None:
            response.success = False
            response.message = 'Tunnel state is held by the lane selector'
            return response
        self.reset_drive_history()
        response.success = True
        return response

    def reset_drive_history(self):
        self.accept_frames_after_ns = self.get_clock().now().nanoseconds
        self.pending = self.last_received = None
        self.measured_fps = 0.
        self.dropped = 0
        self.clear_history(new_drive=True)

    def process(self):
        if self.pending is None:
            if self.last_received is not None and time.monotonic() - self.last_received > .5:
                self.status = 'STALE / CAMERA STOPPED'
                self.probabilities = np.zeros(2)
            return
        message, self.pending = self.pending, None
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.accept_frames_after_ns is not None and stamp <= self.accept_frames_after_ns:
            return
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if age > self.max_age or age < -.1:
            self.status = 'STALE IMAGE / CHECK CAMERA CLOCK'
            self.stream.reset()
            self.decoder.pause()
            self.probabilities = np.zeros(2)
            return
        if self.last_stamp is not None and stamp == self.last_stamp:
            return
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.clear_history()
        started = time.perf_counter()
        if not self.stats_input:
            self.frame = mono_image(message)
        self.last_received = time.monotonic()
        if self.last_stamp is not None:
            self.dropped += max(0, round((stamp - self.last_stamp) * self.fps / 1e9) - 1)
        self.last_stamp = stamp
        if self.origin_ns is None:
            self.origin_ns = stamp
        timestamp = (stamp - self.origin_ns) / 1e9
        self.times.append(timestamp)
        self.measured_fps = (len(self.times) - 1) / (self.times[-1] - self.times[0]) if len(self.times) > 1 else 0.
        if self.stats_input:
            self.stream.push_stats({key: float(getattr(message, key)) for key in FRAME_STATS}, timestamp)
        else:
            self.stream.push(self.frame, timestamp)
        if self.stream.discontinuity:
            self.decoder.pause()
            self.next_inference = timestamp
        if timestamp+1e-7 < self.next_inference:
            return
        # Evaluate the most recent 10Hz grid point, using only frames at/before it.
        grid_time = self.stream.started + max(0, int(np.floor((timestamp-self.stream.started+1e-7)*10)))/10.
        self.next_inference = grid_time+.1
        inputs = self.stream._context_at(grid_time)
        start_infer = time.perf_counter()
        self.probabilities = sigmoid(self.backend.infer(inputs))
        self.infer_ms = (time.perf_counter() - start_infer) * 1000
        event = None
        if grid_time-self.stream.started >= self.stream.warmup_seconds-1e-7:
            self.status = 'LIVE' if self.measured_fps >= 27 else 'LIVE / LOW SOURCE FPS'
            if self.manual_state is None:
                if self.rearm_on_next_score:
                    self.decoder.active = self.probabilities >= self.decoder.threshold
                    self.rearm_on_next_score = False
                event = self.decoder.step(self.probabilities, grid_time)
        else:
            remaining = max(0, self.stream.warmup_seconds - (timestamp - self.stream.started))
            self.status = f'WARMUP {remaining:.1f}s (events held)'
        if self.pending_manual_event:
            kind = self.pending_manual_event
            self.pending_manual_event = None
            event = {'type': kind, 'score': float(self.probabilities[0 if kind == 'entry' else 1]),
                     'time_s': grid_time, 'forced': True}
        if event:
            self.last_event = (event, time.monotonic())
            marker = ' (manual)' if event.get('forced') else ''
            self.get_logger().info(f"{event['type'].upper()}{marker} score={event['score']:.3f}")
        self.total_ms = (time.perf_counter() - started) * 1000
        report = {'source_stamp_ns': stamp, 'scores': dict(zip(('entry', 'exit'), self.probabilities.tolist())),
                  'model_id': self.model_id,
                  'state': self.decoder.state, 'status': self.status, 'event': event, 'threshold': self.decoder.threshold,
                  'state_override': self.manual_state,
                  'inference_time_s': grid_time, 'source_fps': self.measured_fps, 'estimated_missed_frames': self.dropped,
                  'inference_wall_ms': self.infer_ms, 'processing_ms': self.total_ms,
                  'source_age_at_receive_ms': age * 1000}
        output = String()
        output.data = json.dumps(report, allow_nan=False)
        self.result.publish(output)

    def image(self):
        last = '--'
        if self.last_event:
            event, emitted = self.last_event
            last = f"{event['type'].upper()} {event['score']:.3f} ({time.monotonic() - emitted:.1f}s ago)"
        return footer(self.frame, self.probabilities, self.decoder.state, last, self.status,
                      self.measured_fps, self.infer_ms, self.total_ms, self.dropped, self.settings)


def main(args=None):
    rclpy.init(args=args)
    node = None
    preview = False
    try:
        node = TunnelNode()
        preview = node.declare_parameter('preview_enabled', True).value
        if preview and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('A Jetson desktop display is required for the RGB preview')
        if preview:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WINDOW, 960, 760)
        last_draw = 0.
        # 메시지가 오면 spin_once는 대기 시간과 관계없이 바로 돌아오므로 추론 지연은 같다.
        # 프리뷰가 없을 때 1 ms로 돌면 입력이 없어도 초당 약 1000번 돌아 CPU 코어 절반을 쓴다 (실측 51%).
        idle_wait = .001 if preview else .02
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=idle_wait)
            node.process()
            if not preview:
                continue
            if time.monotonic() - last_draw >= 1 / 30.:
                cv2.imshow(WINDOW, node.image())
                last_draw = time.monotonic()
            key = cv2.waitKey(1) & 0xff
            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord('r'), ord('R')):
                node.clear_history(new_drive=True)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.backend.close()
            node.destroy_node()
        if preview:
            cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()

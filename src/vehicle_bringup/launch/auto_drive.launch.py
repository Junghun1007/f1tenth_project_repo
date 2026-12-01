"""auto_control 자동 주행 (cone_drive_test 주행부 통합).

    ros2 launch vehicle_bringup auto_drive.launch.py                    # 자동 주행 모드: 점검이 끝나면 브라우저 [주행 시작]
    ros2 launch vehicle_bringup auto_drive.launch.py mode:=detect       # 검출 테스트: 자동 명령 없음, 조이스틱 수동 주행
    ros2 launch vehicle_bringup auto_drive.launch.py tunnel_enabled:=true
    브라우저: http://<jetson-ip>:8765

한 컨테이너(bev_processor_container)에서 camera_driver → bev_processor → line_detactor(차선) → auto_control::AutoDriveNode
(YOLO 신호등·콘·차량, 콘 기억·회피, 신호등 정지, 앞차 추종, duty-only, 웹)가 영상·깊이·차선 결과를 복사 없이 주고받는다.
vesc/*는 safety_node만 발행한다 (MANUAL로 시작, [주행 시작] 승인 시 AUTO, X = 언제든 정지 후 MANUAL).
"""
import json
import math
import os
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


_PARAMETER_FILE_DEFAULT = "__PARAMETER_FILE_DEFAULT__"

# 생략하면 line_detactor YAML 값을 쓴다
_DETECTOR_POSTPROCESS_OVERRIDES = {
    "connection_ccl_serial_enabled": bool,
    "stop_line_mask_threshold": float,
    "stop_line_min_present_pixels": int,
    "stop_line_distance_enabled": bool,
    "stop_line_min_pixels": int,
    "stop_line_max_fit_samples": int,
    "stop_line_support_trim_quantile": float,
    "stop_line_support_margin_px": float,
    "stop_line_near_edge_quantile": float,
    "stop_line_min_crossing_alignment": float,
    "stop_line_fit_distance_tolerance_px": float,
    "stop_line_fit_angle_tolerance_rad": float,
}

# VESC 브리지·차량 동역학·안전 전환이 같이 쓰는 토픽 (루트)
_VESC = {
    "duty_topic": "/vesc/duty",
    "brake_current_topic": "/vesc/brake_current",
    "servo_position_topic": "/vesc/servo_position",
    "measured_erpm_topic": "/vesc/measured_erpm",
    "connection_status_topic": "/vesc/connected",
}
# 주행 컴포넌트 ↔ 안전 전환
_HANDOVER = {
    "auto_duty": "/auto_drive/auto/duty",
    "auto_brake_current": "/auto_drive/auto/brake_current",
    "auto_servo_position": "/auto_drive/auto/servo_position",
    "handover_mode": "/auto_drive/handover/mode",
    "handover_request": "/auto_drive/handover/request",
}


def _ros_parameters(config_path, node_name):
    with open(config_path, encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file) or {}
    for key in (node_name, "/" + node_name, "/**/" + node_name):
        if isinstance(config.get(key), dict):
            return dict(config[key].get("ros__parameters") or {})
    return {}


def _number_override(value, name, low, high):
    """launch 인자 문자열 → 숫자 (inherit 면 None). 범위 밖이면 실행 전에 멈춘다."""
    value = value.strip().lower()
    if value in ("", "inherit"):
        return None
    try:
        number = float(value)
    except ValueError:
        raise RuntimeError(f"{name} must be a number or inherit (got {value!r})") from None
    if not math.isfinite(number) or not low <= number <= high:
        raise RuntimeError(f"{name} must be within {low}..{high} (got {number})")
    return number


def _merged_parameters(base_path, selected_path, node_name):
    parameters = _ros_parameters(base_path, node_name)
    selected_path = os.path.abspath(os.path.expanduser(selected_path))
    if not os.path.isfile(selected_path):
        raise RuntimeError(f"parameter file not found: {selected_path}")
    if selected_path != os.path.abspath(base_path):
        parameters.update(_ros_parameters(selected_path, node_name))
    return parameters


# 새 ERPM 경로 (erpm_source:=can): vesc_can_odometry가 vehicle_dynamics.yaml의 같은 차량 값을 쓴다
_CAN_ESTIMATOR_KEYS = (
    "wheel_diameter_m", "motor_pole_pairs", "motor_pinion_teeth", "spur_gear_teeth", "differential_pinion_teeth",
    "differential_ring_teeth", "erpm_direction_sign", "speed_scale_correction", "speed_deadband_mps",
    "speed_filter_time_constant_sec", "acceleration_filter_time_constant_sec", "maximum_speed_mps",
    "maximum_longitudinal_acceleration_mps2", "maximum_lateral_acceleration_mps2", "maximum_yaw_rate_radps",
    "maximum_sample_interval_sec", "sample_timeout_sec", "imu_timeout_sec", "imu_topic", "imu_yaw_axis",
    "imu_yaw_rate_sign", "imu_yaw_rate_bias_radps", "vehicle_frame_id", "acceleration_topic", "speed_topic",
)


def _can_controller_id(context):
    """can_controller_id: auto(기본) → -1 = 처음 STATUS 1을 보낸 VESC 번호로 자동 고정, 또는 0~255."""
    text = LaunchConfiguration("can_controller_id").perform(context).strip().lower()
    if text == "auto":
        return -1
    try:
        value = int(text)
    except ValueError:
        raise RuntimeError("can_controller_id must be auto or 0..255") from None
    if not 0 <= value <= 255:
        raise RuntimeError("can_controller_id must be auto or 0..255")
    return value


def _can_odometry_node(context):
    """VESC CAN 상태 메시지 → 시각이 찍힌 ERPM(auto_drive) + 차량 가속도(카메라 안정화). 같은 컨테이너에 올린다."""
    backend = LaunchConfiguration("can_backend").perform(context)
    if backend not in ("slcan", "socketcan"):
        raise RuntimeError("can_backend must be slcan or socketcan")
    path = os.path.join(get_package_share_directory("vehicle_dynamics_monitor"), "config", "vehicle_dynamics.yaml")
    with open(path) as stream:
        dynamics = (yaml.safe_load(stream) or {}).get("/**", {}).get("ros__parameters", {})
    parameters = {key: dynamics[key] for key in _CAN_ESTIMATOR_KEYS if key in dynamics}
    parameters.update({
        "backend": backend,
        "can_interface": LaunchConfiguration("can_interface").perform(context),
        "slcan_channel": LaunchConfiguration("slcan_channel").perform(context),
        "slcan_bitrate": int(LaunchConfiguration("slcan_bitrate").perform(context)),
        "can_controller_id": _can_controller_id(context),
        "erpm_stamped_topic": "/vesc/can/erpm_stamped",
        "erpm_topic": "/vesc/can/measured_erpm",
    })
    return ComposableNode(package="vesc_can_odometry", plugin="vesc_can_odometry::VescCanOdometryNode",
                          name="vesc_can_odometry", parameters=[parameters])


def _bool_arg(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise RuntimeError(f"{name} must be true or false")
    return value == "true"


def _lane_web_overrides(explicit, detector):
    """Keep explicitly supplied detector tuning effective once web hints arrive."""
    overrides = {}
    special = {
        "centerline_enabled": "centerline_enabled",
        "centerline_use_bridges": "bridge_centerline",
        "centerline_line_width_px": "centerline_line_width_px",
        "centerline_corner_entry_full_offset_distance_m": "corner_entry_full_offset_m",
        "result_line_width_px": "connection_line_width_px",
        "lane_side_tracking_enabled": "side_tracking",
        "overlay_alpha": "overlay_alpha",
    }
    fixed = {"connection_ccl_serial_enabled", "centerline_bev_width_m", "centerline_bev_height_m"}
    for name, value in explicit.items():
        if name in fixed:
            continue
        key = special.get(name)
        if key is None and name.startswith("centerline_"):
            key = name.removeprefix("centerline_")
        if key is None and name.startswith(("connection_", "stop_line_")):
            key = name
        if key is not None:
            overrides["lane." + key] = float(value)
    if "mask_threshold" in explicit:
        threshold = float(explicit["mask_threshold"])
        overrides.update({"lane.left_mask_threshold": threshold, "lane.right_mask_threshold": threshold})
    if ("stop_line_mask_threshold" in explicit or "mask_threshold" in explicit) and \
            float(detector.get("stop_line_mask_threshold", -1)) == -1:
        overrides["lane.stop_line_mask_threshold"] = float(detector["mask_threshold"])
    return overrides


def _select_rgb_lane_model(detector, choice):
    """lane.model (웹 "차선 모델 (RGB·IR 공통)"): RGB 검출기의 시작 모델을 정하고, 실행 중 교체에 쓸 경로를 auto_drive에 넘긴다.

    번호표는 auto_control_tunnel/launch_support.py LANE_MODELS (IR 검출기는 integrated_nodes가 같은 표로 정한다).
    """
    from auto_control_tunnel.launch_support import LANE_MODELS, bundled_model
    baseline = str(detector["model_path"])
    if not os.path.dirname(baseline):
        baseline = os.path.join(get_package_share_directory("line_detactor"), "models", baseline)
    models = os.path.join(get_package_share_directory("auto_control"), "models")
    path = {name: str(bundled_model(os.path.join(models, name)))
            for name in {m[0] for m, _ in LANE_MODELS.values() if m != "baseline"}}
    overrides = {
        "model.lane_baseline_path": baseline,
        "model.lane_baseline_precision": str(detector["engine_precision"]),
        "model.lane_v5_path": path[LANE_MODELS[1][0][0]],
        "model.lane_c3_int8_path": path[LANE_MODELS[2][0][0]],
        "model.lane_c3_fp32_path": path[LANE_MODELS[3][0][0]],
    }
    rgb = LANE_MODELS[choice][0]
    if rgb != "baseline":
        detector.update(model_path=path[rgb[0]], engine_precision=rgb[1], engine_cache_path="")
    return overrides


def _lane_padding(value):
    if not isinstance(value, (int, float)) or not math.isfinite(value) or value != int(value) or not -1 <= value <= 300:
        raise RuntimeError("lane result_padding_px must be -1 or a whole number from 0 to 300")
    return int(value)

def _tunnel_validation_mode(context, drive_tuning):
    if LaunchConfiguration("tunnel_validation_mode").perform(context).lower() != "inherit":
        return _bool_arg(context, "tunnel_validation_mode")
    value = drive_tuning.get("tunnel.validation_mode", True)
    if value not in (0, 1):
        raise RuntimeError("tunnel.validation_mode must be true/false or 1/0")
    return bool(value)


def _setup(context, *, bev_config, line_detactor_config, bev_launch, reset_session=None, resumed=False):
    bev = _merged_parameters(bev_config, LaunchConfiguration("bev_params_file").perform(context), "bev_processor")
    detector = _merged_parameters(line_detactor_config, LaunchConfiguration("line_detactor_params_file").perform(context),
                                  "line_detactor")
    # 없는 YAML을 주면 카메라 측정·노드가 다 뜬 뒤에야 실패하므로, 아무것도 띄우기 전에 알려 주고 멈춘다
    for argument in ("drive_params_file", "perception_params_file", "bev_params_file",
                     "camera_params_file", "line_detactor_params_file"):
        path = os.path.expanduser(LaunchConfiguration(argument).perform(context))
        if not os.path.isfile(path):
            hint = (" (웹 파라미터 창에서 [YAML 저장]을 눌러야 생기는 파일입니다. 처음에는 이 인자 없이 실행하세요)"
                    if argument == "drive_params_file" else "")
            raise RuntimeError(f"{argument} 파일이 없습니다: {path}{hint}")
    drive_path = os.path.expanduser(LaunchConfiguration("drive_params_file").perform(context))
    drive_tuning = _ros_parameters(drive_path, "auto_drive")
    if reset_session is None:
        reset_session = TemporaryDirectory(prefix="auto-drive-camera-")
    reset_request = os.path.join(reset_session.name, "request.yaml")
    reset_settings = os.path.join(reset_session.name, "active.yaml")
    if resumed:
        drive_tuning.update(_ros_parameters(reset_settings, "auto_drive"))
    detector_path = os.path.abspath(os.path.expanduser(
        LaunchConfiguration("line_detactor_params_file").perform(context)))
    detector_custom = (_ros_parameters(detector_path, "line_detactor")
                       if detector_path != os.path.abspath(line_detactor_config) else {})
    from auto_control_tunnel.launch_support import lane_model
    lane_model_choice = lane_model(drive_tuning)
    long_range = _bool_arg(context, "long_range_mode")
    # Use the offline-tested v5 INT8 for RGB in this mode. Tunnel IR still follows lane.model.
    lane_model_overrides = _select_rgb_lane_model(detector, 1 if long_range else lane_model_choice)
    rgb_padding = _lane_padding(drive_tuning.get("lane.result_padding_px", -1))
    ir_padding = _lane_padding(drive_tuning.get("ir_lane.result_padding_px", -1))
    if rgb_padding >= 0:
        detector["result_padding_px"] = rgb_padding
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("drive", "detect"):
        raise RuntimeError("mode must be drive or detect")
    tunnel = _bool_arg(context, "tunnel_enabled")
    erpm_source = LaunchConfiguration("erpm_source").perform(context)
    if erpm_source not in ("uart", "can"):
        raise RuntimeError("erpm_source must be uart or can")
    inside_rgb_fps = LaunchConfiguration("tunnel_inside_rgb_fps").perform(context)
    try:
        inside_rgb_fps_value = float(inside_rgb_fps)
    except ValueError:
        raise RuntimeError("tunnel_inside_rgb_fps must be a number") from None
    if not (math.isfinite(inside_rgb_fps_value) and 0 < inside_rgb_fps_value <= 30):   # 카메라가 터널 안에서 약 30 FPS로 솎음
        raise RuntimeError(f"tunnel_inside_rgb_fps ({inside_rgb_fps}) must be in (0, 30]")
    validation_mode = bool(drive_tuning["tunnel.validation_mode"]) if resumed else _tunnel_validation_mode(context, drive_tuning)
    context.launch_configurations["tunnel_validation_mode"] = str(validation_mode).lower()
    preview = _bool_arg(context, "preview_enabled")
    namespace = LaunchConfiguration("vehicle_namespace").perform(context).strip("/")
    prefix = f"/{namespace}" if namespace else ""

    bev_geometry_overrides = {}
    if long_range:
        bev_geometry_overrides = dict(x_min_m=0.0, x_max_m=3.5, y_min_m=-0.9, y_max_m=0.9,
                                      meter_per_pixel=0.01, output_width=180, output_height=350,
                                      direct_validity_enabled=True)
        bev.update(bev_geometry_overrides)

    # The detector receives the front-axle BEV. Long range crops it to the static model input.
    x_min, x_max = float(bev["x_min_m"]), float(bev["x_max_m"])
    y_min, y_max = float(bev["y_min_m"]), float(bev["y_max_m"])
    mpp = float(bev["meter_per_pixel"])
    if not all(math.isfinite(v) for v in (x_min, x_max, y_min, y_max, mpp)) or mpp <= 0:
        raise RuntimeError("BEV geometry must be finite with positive meter_per_pixel")
    if abs(x_min) > 1e-6 or not math.isclose(y_min, -y_max, abs_tol=1e-6) or min(x_max, y_max) <= 0:
        raise RuntimeError("auto drive requires front-axle BEV: x_min=0, symmetric +/-Y")
    width, height = int(bev["output_width"]), int(bev["output_height"])
    if width != round((y_max - y_min) / mpp) or height != round((x_max - x_min) / mpp):
        raise RuntimeError("BEV output size and metric extent disagree")
    model_size = (int(detector["model_input_width"]), int(detector["model_input_height"]))
    if model_size != ((120, 300) if long_range else (width, height)):
        raise RuntimeError("BEV output size must match the static line_detactor model input")
    for required in ("connection_enabled", "centerline_enabled", "result_publish_enabled"):
        if detector.get(required) is not True:
            raise RuntimeError(f"auto drive requires line_detactor {required}: true")
    detector.update({
        "input_topic": str(bev["output_topic"]),
        "direct_bev_input_enabled": True,
        "long_range_mode": long_range,
        "centerline_bev_width_m": y_max - y_min,
        "centerline_bev_height_m": x_max - x_min,
        # 화면은 브라우저가 그린다. preview_enabled:=true면 기존 Jetson 차선 창도 띄움
        "preview_enabled": preview,
        "preview_result_only_enabled": True,
        "bev_theme_enable": False,
        "obstacles.overlay_enabled": False,
    })
    detector_cli = {}
    for name, value_type in _DETECTOR_POSTPROCESS_OVERRIDES.items():
        value = LaunchConfiguration(name).perform(context)
        if value == _PARAMETER_FILE_DEFAULT:
            continue
        if value_type is bool:
            if value.lower() not in ("true", "false"):
                raise RuntimeError(f"{name} must be true or false")
            detector[name] = value.lower() == "true"
        else:
            detector[name] = value_type(value)
        detector_cli[name] = detector[name]
    context.launch_configurations["direct_host_copy_enabled"] = "true" if preview else "false"
    context.launch_configurations["ml_lane_frame_id"] = str(bev["output_frame_id"])
    context.launch_configurations["ml_bev_x_max_m"] = str(x_max)
    context.launch_configurations["ml_bev_y_max_m"] = str(y_max)
    context.launch_configurations["ml_bev_meter_per_pixel"] = str(mpp)
    lane_topic = str(detector["result_topic"])

    nodes = [ComposableNode(
        package="line_detactor", plugin="line_detactor::LineDetactorNode",
        name="line_detactor", parameters=[detector],
        extra_arguments=[{"use_intra_process_comms": True}],
    )]
    tunnel_actions = []
    tunnel_overrides = {}
    if tunnel:
        tunnel_geometry = (180, 350, 3.5, .9) if long_range else (120, 300, 3., .6)
        if (width, height) != tunnel_geometry[:2] or not (
            math.isclose(x_max, tunnel_geometry[2]) and math.isclose(y_max, tunnel_geometry[3])
            and math.isclose(mpp, .01) and bev["output_frame_id"] == "front_axle_bev"
        ):
            raise RuntimeError("Tunnel requires front-axle BEV at 1cm/pixel for the selected mode")
        from auto_control_tunnel.launch_support import integrated_nodes
        components, tunnel_actions, tunnel_overrides = integrated_nodes(detector, {
            **{key: value for key, value in drive_tuning.items() if key.startswith(("tcn.", "tunnel."))},
            "lane.model": lane_model_choice,
            "ir_lane.result_padding_px": ir_padding,
        }, context)
        # RGB 검출기 설명을 다시 만든다 (ComposableNode는 파라미터를 복사해 둔다)
        nodes[0] = ComposableNode(
            package="line_detactor", plugin="line_detactor::LineDetactorNode",
            name="line_detactor", parameters=[detector],
            extra_arguments=[{"use_intra_process_comms": True}])
        nodes.extend(components)
        lane_topic = "/tunnel/lane_result"   # 선택기가 /rgb, /ir로 나눠 낸다

    camera = _ros_parameters(os.path.expanduser(LaunchConfiguration("camera_params_file").perform(context)), "camera_driver")
    perception = _ros_parameters(os.path.expanduser(LaunchConfiguration("perception_params_file").perform(context)), "camera_driver")
    drive_overrides = {
        "mode": mode,
        # BEV용 가상 확대 배율: auto_drive가 공유 fx·fy를 원본 영상 기준으로 되돌리는 데 씀
        "camera.fixed_view_zoom": float(camera.get("fixed_view_zoom", 1.25)),
        # 웹 단계별 연산의 목표 FPS (터널 켬이면 camera_driver가 스테레오를 30 FPS로 고정)
        "camera.sensor_fps": float(camera.get("sensor_fps", 60.0)),
        "camera.imu_rate_hz": float(camera.get("imu_rate_hz", 200.0)),
        "camera.depth_fps": 30.0 if tunnel else float(perception.get("obstacles.camera.fps", 30.0)),
        "tunnel.enabled": tunnel,
        "tunnel.validation_mode": float(validation_mode),
        "lane_long_range_mode": long_range,
        **lane_model_overrides,
        "camera_reset_path": reset_request,
        "camera_reset_vesc_required": _bool_arg(context, "vesc_enabled"),
        **tunnel_overrides,
        "web.port": int(LaunchConfiguration("web_port").perform(context)),
        "web.bev_x_max_m": x_max,
        "web.bev_y_half_m": y_max,
        "topics.lane_result": lane_topic,
        "topics.measured_erpm": _VESC["measured_erpm_topic"],
        "topics.vesc_connected": _VESC["connection_status_topic"],
        "topics.joy": prefix + "/joy",
        "topics.imu": "/camera/imu",
        "topics.startup_status": "/bev_processor/startup_status",
        **{"topics." + key: value for key, value in _HANDOVER.items()},
    }
    drive_overrides.update({
        key: value for key, value in _lane_web_overrides(detector_custom, detector).items()
        if key not in drive_tuning
    })
    if not resumed:
        drive_overrides.update(_lane_web_overrides(detector_cli, detector))
    speed = LaunchConfiguration("speed_mps").perform(context)
    if not resumed and speed != "inherit":
        speed = float(speed)
        if not math.isfinite(speed) or speed <= 0:
            raise RuntimeError("speed_mps must be a positive number or inherit")
        drive_overrides["drive.maximum_speed_mps"] = speed
        # 최소 속도(코너)는 최대보다 작아야 한다 (같거나 크면 auto_drive가 시작 검사에서 죽고 웹도 안 열린다)
        minimum = float(drive_tuning.get("drive.minimum_speed_mps", 1.1))
        if minimum >= speed:
            drive_overrides["drive.minimum_speed_mps"] = round(max(0.0, speed - 0.1), 3)
    # 코너 경로 계획 (실험): corner_plan:=true 면 새 계획, false 면 기존 코너 오프셋, inherit 면 YAML 값
    corner_plan = LaunchConfiguration("corner_plan").perform(context).strip().lower()
    if not resumed and corner_plan != "inherit":
        if corner_plan not in ("true", "false", "1", "0"):
            raise RuntimeError("corner_plan must be true, false or inherit")
        drive_overrides["corner_plan.enabled"] = 1.0 if corner_plan in ("true", "1") else 0.0
    # 실행 명령에서 바로 조절: 코너 여유·V₀, 코너 최소 속도 (inherit = YAML 값)
    if not resumed:
        for argument, key, low, high in (("corner_outer_margin", "corner_plan.outer_margin_m", 0.0, 0.15),
                                          ("corner_inner_margin", "corner_plan.inner_margin_m", 0.0, 0.15),
                                          ("corner_v0", "corner_plan.v0_mps", 0.3, 4.0),
                                          ("min_speed_mps", "drive.minimum_speed_mps", 0.0, 2.0)):
            number = _number_override(LaunchConfiguration(argument).perform(context), argument, low, high)
            if number is not None:
                drive_overrides[key] = number
        maximum = float(drive_overrides.get("drive.maximum_speed_mps", drive_tuning.get("drive.maximum_speed_mps", 1.3)))
        minimum = float(drive_overrides.get("drive.minimum_speed_mps", drive_tuning.get("drive.minimum_speed_mps", 1.1)))
        if minimum >= maximum:   # auto_drive 시작 검사에서 죽고 웹도 안 열리므로 실행 전에 알린다
            raise RuntimeError(f"min_speed_mps ({minimum}) must be below the maximum speed ({maximum})")
    if erpm_source == "can":   # 새 경로: CAN ERPM 우선, 끊기면 UART(vesc_bridge)로 자동 전환
        drive_overrides["topics.measured_erpm_stamped"] = "/vesc/can/erpm_stamped"
        nodes.append(_can_odometry_node(context))
    # 주행 컴포넌트(웹 화면 포함)는 카메라 시작 측정보다 먼저 컨테이너에 올린다
    # → 실행하자마자 브라우저가 열리고 점검 영역에서 카메라 자세 측정 진행을 볼 수 있다
    context.launch_configurations["first_composable_nodes_json"] = json.dumps([{
        "package": "auto_control", "plugin": "auto_control::AutoDriveNode", "name": "auto_drive",
        "parameters": [drive_path, *([reset_settings] if resumed else []), drive_overrides],
    }])

    perception = GroupAction(actions=[bev_launch(bev_geometry_overrides), LoadComposableNodes(
        target_container="/bev_processor_container",
        composable_node_descriptions=nodes,
    )])
    if resumed:
        return [perception]

    def restart_container(event, launch_context):
        if launch_context.is_shutdown or not os.path.isfile(reset_request):
            return []
        os.replace(reset_request, reset_settings)
        return [LogInfo(msg="Restarting camera and BEV startup calibration"),
                TimerAction(period=0.5, actions=[OpaqueFunction(function=_setup, kwargs={
                    "bev_config": bev_config, "line_detactor_config": line_detactor_config,
                    "bev_launch": bev_launch, "reset_session": reset_session, "resumed": True,
                })])]

    restart_handler = RegisterEventHandler(OnProcessExit(
        target_action=lambda action: isinstance(action, ComposableNodeContainer)
        and action.node_name.lstrip("/") == "bev_processor_container",
        on_exit=restart_container,
    ))
    safety = Node(
        package="auto_control", executable="safety_node", name="auto_drive_safety", namespace=namespace, output="screen",
        parameters=[os.path.join(get_package_share_directory("auto_control"), "config", "safety.yaml"), {
            "initial_mode": "MANUAL",
            "joy_topic": prefix + "/joy",
            **_VESC,
            "current_duty_topic": "/drive/current_duty",              # vehicle_dynamics_monitor가 받는 실제 명령 duty
            "current_brake_current_topic": "/drive/current_brake_current",
            "gear_state_topic": prefix + "/manual/gear",
            "auto_duty_topic": _HANDOVER["auto_duty"],
            "auto_brake_current_topic": _HANDOVER["auto_brake_current"],
            "auto_servo_position_topic": _HANDOVER["auto_servo_position"],
            "drive_mode_topic": _HANDOVER["handover_mode"],
            "handover_request_topic": _HANDOVER["handover_request"],
            "auto_enable_topic": "/auto_drive/auto_enabled",
        }],
    )
    # 웹 화면이 열리면 Jetson 바탕화면(NoMachine)에 접속 주소 알림창
    # (설치가 안 돼 있으면 launch 전체가 멈추지 않도록 경고만 하고 건너뛴다)
    notice_path = os.path.join(get_package_prefix("auto_control"), "lib", "auto_control", "web_ready_notice")
    if not os.path.isfile(notice_path):
        web_notice = LogInfo(msg="[auto drive] web_ready_notice 없음 (auto_control 다시 빌드 필요) → 접속 주소 알림창 생략")
    else:
        web_notice = Node(
            package="auto_control", executable="web_ready_notice", name="web_ready_notice", output="screen",
            arguments=[LaunchConfiguration("web_port").perform(context)],
            condition=IfCondition(LaunchConfiguration("web_notice")),
        )
    joy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("joy_initializer"), "launch", "joy.launch.py")),
        condition=IfCondition(LaunchConfiguration("joy_enabled")),
        launch_arguments={
            "vehicle_namespace": namespace,
            "device_name_contains": LaunchConfiguration("controller_name_contains").perform(context),
            "reconnect_interval_sec": "0.2",
        }.items(),
    )
    return [LogInfo(msg=(
        "[auto drive] mode=" + mode + " | tunnel=" + str(tunnel).lower() + " | erpm=" + erpm_source +
        " | long_range=" + str(long_range).lower() + f" | rgb_bev={width}x{height}" +
        " | lane=" + lane_topic + " | web=http://<jetson-ip>:" + LaunchConfiguration("web_port").perform(context) +
        " | drive_yaml=" + LaunchConfiguration("drive_params_file").perform(context) +
        " | detector_yaml=" + LaunchConfiguration("line_detactor_params_file").perform(context) +
        " | perception_yaml=" + LaunchConfiguration("perception_params_file").perform(context)
    )), restart_handler, safety, joy, *tunnel_actions, perception, web_notice]


def generate_launch_description():
    bev_share = get_package_share_directory("bev_processor")
    auto_control_share = get_package_share_directory("auto_control")
    bev_config = os.path.join(bev_share, "config", "bev_config.yaml")
    line_detactor_config = os.path.join(get_package_share_directory("line_detactor"), "config", "line_detactor.yaml")
    camera_config = os.path.join(get_package_share_directory("camera_driver"), "config", "camera_config.yaml")
    dynamics_config = os.path.join(get_package_share_directory("vehicle_dynamics_monitor"), "config", "vehicle_dynamics.yaml")
    vesc_config = os.path.join(get_package_share_directory("vehicle_bringup"), "config", "vesc_config.yaml")

    # 카메라·BEV: 시작 측정 → camera_driver(깊이 CAM_A 정렬, 장착값 공유). 점검 창은 띄우지 않는다 (브라우저 점검 영역)
    def bev_launch(geometry_overrides):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bev_share, "launch", "bev_processor.launch.py")),
            launch_arguments={
                "startup_inspection_enabled": "false",
                "startup_preview_image_enabled": "false",
                "depthai_library_dir": LaunchConfiguration("depthai_library_dir"),
                "bev_params_file": LaunchConfiguration("bev_params_file"),
                "camera_params_file": LaunchConfiguration("camera_params_file"),
                "obstacles_enabled": "true",
                "perception_params_file": LaunchConfiguration("perception_params_file"),
                "tunnel_enabled": LaunchConfiguration("tunnel_enabled"),
                "tunnel_validation_mode": LaunchConfiguration("tunnel_validation_mode"),
                "tunnel_ir_imu_enabled": LaunchConfiguration("tunnel_ir_imu_enabled"),
                "tunnel_inside_rgb_fps": LaunchConfiguration("tunnel_inside_rgb_fps"),
                "measured_erpm_topic": _VESC["measured_erpm_topic"],
                "vehicle_acceleration_topic": "/vehicle/dynamics/acceleration",
                "preview_enabled": "false",
                "publish_enabled": "false",
                "direct_output_enabled": "true",
                "direct_host_copy_enabled": LaunchConfiguration("direct_host_copy_enabled"),
                **{key: str(value).lower() for key, value in geometry_overrides.items()},
            }.items(),
        )

    vesc_bridge_node = Node(
        package="vesc_bridge", executable="vesc_bridge_node", name="vesc_bridge_node", output="screen",
        condition=IfCondition(LaunchConfiguration("vesc_enabled")),
        parameters=[vesc_config, {"port": LaunchConfiguration("vesc_port"), **_VESC}],
    )
    # 속도·가속도 (IMU 영상 안정화가 주행 중 차 가속도를 빼는 데 씀)
    dynamics_node = Node(
        package="vehicle_dynamics_monitor", executable="vehicle_dynamics_node", name="vehicle_dynamics_node", output="screen",
        # erpm_source:=can이면 vesc_can_odometry가 같은 가속도 토픽을 내므로 띄우지 않는다 (CAN 어댑터도 한 프로세스만 연다)
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("dynamics_enabled"), "' == 'true' and '",
                                                LaunchConfiguration("erpm_source"), "' != 'can'"])),
        parameters=[dynamics_config, {
            "input_mode": LaunchConfiguration("input_mode"),
            "can_interface": LaunchConfiguration("can_interface"),
            "slcan_channel": LaunchConfiguration("slcan_channel"),
            "slcan_bitrate": ParameterValue(LaunchConfiguration("slcan_bitrate"), value_type=int),
            # 기존 노드는 번호 자동 선택이 없다: auto면 예전 기본값 0
            "can_controller_id": ParameterValue(PythonExpression([
                "0 if '", LaunchConfiguration("can_controller_id"), "'.strip().lower() == 'auto' else int('",
                LaunchConfiguration("can_controller_id"), "')"]), value_type=int),
            "commanded_duty_topic": "/drive/current_duty",
            "measured_erpm_topic": _VESC["measured_erpm_topic"],
            "connection_status_topic": _VESC["connection_status_topic"],
            "servo_position_topic": _VESC["servo_position_topic"],
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="drive",
                              description="drive: 브라우저 [주행 시작]으로 자동 주행 | detect: 자동 명령 없음 (조이스틱 수동 주행)"),
        DeclareLaunchArgument("long_range_mode", default_value="false",
                              description="Experimental RGB v5 INT8, 180x350 BEV at 1cm/pixel via four 120x300 tiles."),
        DeclareLaunchArgument("drive_params_file", default_value=os.path.join(auto_control_share, "config", "auto_drive.yaml"),
                              description="주행 컴포넌트 YAML (브라우저 [YAML 저장] 파일을 그대로 넣을 수 있음)"),
        DeclareLaunchArgument("perception_params_file", default_value=os.path.join(auto_control_share, "config", "perception.yaml"),
                              description="camera_driver 깊이·IMU, bev_processor 공유 설정"),
        DeclareLaunchArgument("speed_mps", default_value="inherit",
                              description="최대 속도 m/s (drive.maximum_speed_mps). inherit = YAML 값"),
        DeclareLaunchArgument("corner_plan", default_value="inherit",
                              description="코너 경로 계획 (실험): true=새 계획, false=기존 코너 오프셋, inherit=auto_drive.yaml"),
        DeclareLaunchArgument("corner_outer_margin", default_value="inherit",
                              description="코너 경로 계획: 바깥 차선과 차체 여유 m (corner_plan.outer_margin_m)"),
        DeclareLaunchArgument("corner_inner_margin", default_value="inherit",
                              description="코너 경로 계획: 안쪽 차선과 차체 여유 m (corner_plan.inner_margin_m)"),
        DeclareLaunchArgument("corner_v0", default_value="inherit",
                              description="코너 경로 계획: 내륜차가 0이 되는 속도 m/s (corner_plan.v0_mps)"),
        DeclareLaunchArgument("min_speed_mps", default_value="inherit",
                              description="코너 최소 속도 m/s (drive.minimum_speed_mps). 최대 속도보다 작아야 함"),
        DeclareLaunchArgument("web_port", default_value="8765"),
        DeclareLaunchArgument("web_notice", default_value="true",
                              description="웹 화면이 열리면 바탕화면에 접속 주소 알림창 (false=끔)"),
        DeclareLaunchArgument("preview_enabled", default_value="false",
                              description="Jetson 화면에 line_detactor 차선 창도 띄움 (브라우저 화면은 항상 있음)"),
        DeclareLaunchArgument("vehicle_namespace", default_value="autopilot03"),
        DeclareLaunchArgument("vesc_enabled", default_value="true"),
        DeclareLaunchArgument("vesc_port", default_value="/dev/ttyTHS1"),
        DeclareLaunchArgument("joy_enabled", default_value="true"),
        DeclareLaunchArgument("controller_name_contains", default_value="8BitDo"),
        DeclareLaunchArgument("dynamics_enabled", default_value="true"),
        DeclareLaunchArgument("erpm_source", default_value="uart",
                              description="uart: 기존 (vesc_bridge ERPM + Python vehicle_dynamics) | "
                                          "can: VESC CAN 상태 메시지를 C++로 직접 읽음 (CAN 끊기면 UART로 자동 전환)"),
        DeclareLaunchArgument("can_backend", default_value="slcan",
                              description="erpm_source:=can의 CAN 장치: slcan (CANable 2 USB 시리얼, slcan_channel) | "
                                          "socketcan (커널 can_interface, 예: can0)"),
        DeclareLaunchArgument("input_mode", default_value="ros_topic"),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("slcan_channel", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("slcan_bitrate", default_value="500000"),
        DeclareLaunchArgument("can_controller_id", default_value="auto",
                              description="VESC CAN 번호: auto(기본, erpm_source:=can에서 처음 STATUS 1을 보낸 VESC) | 0~255"),
        DeclareLaunchArgument("tunnel_enabled", default_value="false"),
        DeclareLaunchArgument("tunnel_ir_imu_enabled", default_value="true",
                              description="Apply capture-time IMU tilt to tunnel IR BEV; false uses fixed measured ground pose."),
        DeclareLaunchArgument("tunnel_validation_mode", default_value="inherit",
                              description="inherit = drive YAML (default true); false verifies IR exposure before using frames."),
        # 실험 기능 (실행 인자로만 켬, YAML·웹 파라미터 없음). 기본 off = TCN 판정 즉시 전환
        DeclareLaunchArgument("tunnel_inside_rgb_fps", default_value="15.0",
                              description="터널 안 RGB 차선(BEV) 처리 상한 FPS (0~30, 기본 15; 실측 IR 30 FPS·GPU 여유 유지)"),
        DeclareLaunchArgument("tunnel_prearm", default_value="off",
                              description="off | entry | both: TCN 점수가 tunnel_prearm_score를 넘으면 선택 전 IR(진입)·RGB 노출 복원(탈출)을 미리 켬"),
        DeclareLaunchArgument("tunnel_prearm_score", default_value="0.3",
                              description="사전 준비 시작 TCN 점수 (0~1, 전환 임계값보다 낮게)"),
        DeclareLaunchArgument("tunnel_valid_handover", default_value="true",
                              description="true(기본): TCN 전환 후 새 출처의 유효 경로까지 (지금 출처가 유효한 동안) 지금 출처를 유지. false = 즉시 전환"),
        DeclareLaunchArgument("tunnel_valid_handover_max_sec", default_value="0.5",
                              description="유효 경로 대기 최대 시간 (s)"),
        DeclareLaunchArgument("depthai_library_dir", default_value="",
                              description="Optional DepthAI runtime library directory; default uses build SDK."),
        DeclareLaunchArgument("bev_params_file", default_value=bev_config),
        DeclareLaunchArgument("camera_params_file", default_value=camera_config),
        DeclareLaunchArgument("line_detactor_params_file", default_value=line_detactor_config),
        *[DeclareLaunchArgument(name, default_value=_PARAMETER_FILE_DEFAULT,
                                description="Override lane postprocessing YAML parameter")
          for name in _DETECTOR_POSTPROCESS_OVERRIDES],
        OpaqueFunction(function=_setup, kwargs={
            "bev_config": bev_config,
            "line_detactor_config": line_detactor_config,
            "bev_launch": bev_launch,
        }),
        vesc_bridge_node,
        dynamics_node,
    ])

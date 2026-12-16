#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""jaka_arm — Robonix arm primitive for the JAKA (jkrc) controller.

Owns `robonix/primitive/arm/*`:

  joint_states  topic_out  ROS 2 /jaka/joint_states (arm joints rad + gripper_joint m)
  end_pose      topic_out  ROS 2 /jaka/end_pose      (TCP pose, base frame)
  joint_command topic_in   ROS 2 /jaka/joint_command (position-only write)
  pos_command   topic_in   ROS 2 /jaka/pos_command   (TCP target; IK on provider)

Owns the standard gripper contracts (`robonix/primitive/gripper/*`):

  state         topic_out  ROS 2 /jaka/gripper/state (GripperState; one
                           message per acquisition round)
  info          rpc        ROS 2 /jaka/gripper/info  (GetGripperInfo)
  grip          rpc        ROS 2 /jaka/gripper/grip  (Grip; adaptive close)
  open          rpc        ROS 2 /jaka/gripper/open  (Open; drive to endpoint)

  `gripper/move` and `gripper/stop` are NOT declared: the TG-9801 has no
  verified absolute-width command and no halt command, so advertising them
  would promise semantics the device cannot deliver (see CAPABILITY.md).

`gripper_joint` stays in the arm joint stream as a compatibility view of the
same measured opening (the skill and the URDF read it); new consumers should
use `gripper/state` and the gripper services.

Frame, units and writable-field conventions are documented in CAPABILITY.md.
Motion commands — including gripper grip/open — are rejected while
`motion_enabled` is false (default): a real safety mode, not a fake disable;
see config.spec.
"""
from __future__ import annotations

import json
import queue
import threading
import time
import uuid

from robonix_api import Primitive, Ok, Err
from robonix_api.ros import RosBackend
from robonix_api.tool import mcp_contract
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from gripper.msg import GripperState
from gripper.srv import GetGripperInfo, Grip, Open
from pick_pilot_mcp import Empty_Request, Empty_Response, Exchange_Request, Exchange_Response
from gripper_mcp import (
    GetGripperInfo_Request,
    Grip_Request,
    Open_Request,
)

from . import gripper_contract as gc
from .driver import (
    JakaDriver,
    JOINT_COUNT,
    JOINT_NAMES,
    GRIPPER_JOINT_NAME,
    GRIPPER_STROKE_M,
)

# The lifecycle driver contract is resolved as `<namespace>/driver`, so the
# namespace must be the arm contract prefix (robonix/primitive/arm/driver).
# The gripper contracts are declared with their explicit contract IDs; the
# namespace mismatch is advisory only.
provider = Primitive(id="jaka_arm", namespace="robonix/primitive/arm")

ALL_JOINT_NAMES = JOINT_NAMES + [GRIPPER_JOINT_NAME]

# Quiet gap after each gripper acquisition round. The round itself costs
# ~2.6 s on the RS485 signal-table path, so state refreshes at ~0.3 Hz; the
# gap keeps the bus idle long enough for a pending grip/release write.
GRIPPER_ROUND_GAP_S = 0.5

# ---- module state -----------------------------------------------------------
_driver: JakaDriver | None = None
_cfg: dict = {}
_stop_event = threading.Event()
_state_thread: threading.Thread | None = None
_gripper_thread: threading.Thread | None = None
_cmd_queue: "queue.Queue[tuple[str, object] | None]" = queue.Queue()
_cmd_thread: threading.Thread | None = None
_last_motion_warn_s = 0.0
_shutdown_done = False


# ---- lifecycle --------------------------------------------------------------
@provider.on_init
def init(cfg: dict):
    global _cfg
    ip = cfg.get("ip")
    if not ip:
        return Err("config `ip` is required (JAKA controller address)")
    _cfg = dict(cfg)

    topics = cfg.get("topics") or {}
    provider.create_publisher(
        contract_id="robonix/primitive/arm/joint_states",
        topic=topics.get("joint_states", "/jaka/joint_states"),
        msg_type=JointState,
        qos="reliable",
    )
    provider.create_publisher(
        contract_id="robonix/primitive/arm/end_pose",
        topic=topics.get("end_pose", "/jaka/end_pose"),
        msg_type=Pose,
        qos="reliable",
    )
    provider.create_subscription(
        contract_id="robonix/primitive/arm/joint_command",
        topic=topics.get("joint_command", "/jaka/joint_command"),
        msg_type=JointState,
        callback=_on_joint_command,
        qos="reliable",
    )
    provider.create_subscription(
        contract_id="robonix/primitive/arm/pos_command",
        topic=topics.get("pos_command", "/jaka/pos_command"),
        msg_type=Pose,
        callback=_on_pos_command,
        qos="reliable",
    )
    provider.create_publisher(
        contract_id="robonix/primitive/gripper/state",
        topic=topics.get("gripper_state", "/jaka/gripper/state"),
        msg_type=GripperState,
        qos="reliable",
    )
    _create_gripper_services(cfg.get("services") or {})
    return Ok()


def _create_gripper_services(services: dict) -> None:
    """Serve gripper/info, gripper/grip and gripper/open over ROS 2.

    Created during init, before activation, so Atlas sees them alongside the
    topics. Only the rpc contracts the device can actually honour are here.
    """
    node = RosBackend.get().node
    endpoints = (
        ("robonix/primitive/gripper/info", "info", GetGripperInfo,
         _on_gripper_info,
         "Static gripper metadata: opening-width range, accepted grip forms "
         "and configurable speed settings."),
        ("robonix/primitive/gripper/grip", "grip", Grip,
         _on_gripper_grip,
         "Close adaptively; observe gripper/state for contact and measured "
         "opening."),
        ("robonix/primitive/gripper/open", "open", Open,
         _on_gripper_open,
         "Open to the configured endpoint; observe gripper/state."),
    )
    for contract_id, name, srv_type, handler, description in endpoints:
        endpoint = services.get(name, f"/jaka/gripper/{name}")
        node.create_service(srv_type, endpoint, handler)
        provider.declare_ros2_service(
            contract_id=contract_id, service=endpoint, description=description,
        )


@provider.on_activate
def activate():
    global _driver, _state_thread, _gripper_thread, _cmd_thread
    if _driver is None:
        _driver = JakaDriver(
            ip=_cfg["ip"],
            joint_speed_rad_s=float(_cfg.get("joint_speed_rad_s", 1.0)),
            linear_speed_mm_s=float(_cfg.get("linear_speed_mm_s", 100.0)),
            gripper_force=int(_cfg.get("gripper_force", 50)),
            gripper_speed=int(_cfg.get("gripper_speed", 1100)),
            reach_mse_threshold_deg2=float(_cfg.get("reach_mse_threshold_deg2", 1.0)),
            move_timeout_s=float(_cfg.get("move_timeout_s", 10.0)),
        )
        try:
            _driver.connect()
        except Exception as exc:  # noqa: BLE001
            _driver = None
            return Err(f"connect failed: {exc}")
    if _state_thread is None or not _state_thread.is_alive():
        _stop_event.clear()
        _state_thread = threading.Thread(target=_state_loop, daemon=True)
        _state_thread.start()
    if _gripper_thread is None or not _gripper_thread.is_alive():
        _stop_event.clear()
        _gripper_thread = threading.Thread(target=_gripper_loop, daemon=True)
        _gripper_thread.start()
    if _cmd_thread is None or not _cmd_thread.is_alive():
        _cmd_thread = threading.Thread(target=_command_worker, daemon=True)
        _cmd_thread.start()
    return Ok()


@provider.on_deactivate
def deactivate():
    """Stop publishing and abort motion; keep the controller connection."""
    _stop_event.set()
    for thread in (_state_thread, _gripper_thread):
        if thread is not None:
            # An in-flight RS485 round can take ~2.6 s before it notices the
            # stop event; the join has to outlast one round.
            thread.join(timeout=5.0)
    if _driver is not None:
        _driver.stop_motion()
    return Ok()


@provider.on_shutdown
def shutdown():
    """Final cleanup: stop threads, optional homing, power off, logout.

    The framework may invoke this twice on one teardown (Driver CMD_SHUTDOWN,
    then the process-signal fallback); the first call wins.
    """
    global _shutdown_done
    if _shutdown_done:
        return Ok()
    _shutdown_done = True
    _stop_event.set()
    if _cmd_thread is not None:
        # Sentinel before join: the worker blocks on get() until it sees None,
        # so joining first would stall for the full timeout.
        _cmd_queue.put(None)
    for thread in (_state_thread, _gripper_thread, _cmd_thread):
        if thread is not None:
            thread.join(timeout=5.0)
    if _driver is not None:
        _home_before_shutdown()
        _driver.disconnect()
    return Ok()


def _home_before_shutdown() -> None:
    """Best-effort gripper release + move to `shutdown_home_joints` before
    the power-off sequence.

    The gripper opens first so a held object is not dragged by the joint
    move. Deployment opt-in: the key absent = no motion on exit. Respects
    the motion_enabled safety gate; bounded by the driver's move_timeout_s
    and never raises — power-off always proceeds.
    """
    home = _cfg.get("shutdown_home_joints")
    if not home:
        return
    if not bool(_cfg.get("motion_enabled", False)):
        print("[jaka_arm] shutdown: motion_enabled is false; skipping homing",
              flush=True)
        return
    try:
        target = [float(v) for v in home]
    except (TypeError, ValueError):
        print(f"[jaka_arm] shutdown: invalid shutdown_home_joints {home!r}; "
              "skipping homing", flush=True)
        return
    print(f"[jaka_arm] shutdown: opening gripper, homing to "
          f"{[round(v, 3) for v in target]}", flush=True)
    try:
        # Open first (drops any held object); a failed release is logged but
        # does not block the homing move.
        if not _driver.set_gripper_open_m(GRIPPER_STROKE_M):
            print("[jaka_arm] shutdown: gripper open failed", flush=True)
        if not _driver.move_joints_rad(target):
            print("[jaka_arm] shutdown: homing failed or timed out", flush=True)
    except Exception as exc:  # noqa: BLE001
        print(f"[jaka_arm] shutdown: homing failed: {exc}", flush=True)


# ---- ROS 2 callbacks (executor thread) --------------------------------------
def _on_joint_command(msg: JointState) -> None:
    _cmd_queue.put(("joint", msg))


def _on_pos_command(msg: Pose) -> None:
    _cmd_queue.put(("pose", msg))


# ---- gripper contract services (executor thread) ----------------------------
def _gripper_speed_default() -> int:
    return int(_cfg.get("gripper_speed", 1100))


def _gripper_command_gate(resp) -> bool:
    """Common rejection path for gripper motion. True = may dispatch."""
    if _driver is None:
        resp.ok, resp.message = False, "provider is not active"
        return False
    if not bool(_cfg.get("motion_enabled", False)):
        resp.ok, resp.message = False, "motion_enabled is false"
        return False
    return True


def _on_gripper_grip(req, resp):
    reason = gc.validate_grip(
        req.relative_effort, req.relative_speed,
        req.expected_object_width_valid, req.expected_object_width_m,
    )
    if reason is not None:
        resp.ok, resp.message = False, reason
        return resp
    if not _gripper_command_gate(resp):
        return resp
    speed = gc.relative_speed(req.relative_speed, _gripper_speed_default())
    ok = _driver.grip_with_speed(speed)
    resp.ok = bool(ok)
    resp.message = "" if ok else "the controller rejected the grip command"
    return resp


def _on_gripper_open(req, resp):
    reason = gc.validate_open(req.relative_speed)
    if reason is not None:
        resp.ok, resp.message = False, reason
        return resp
    if not _gripper_command_gate(resp):
        return resp
    speed = gc.relative_speed(req.relative_speed, _gripper_speed_default())
    ok = _driver.release_with_speed(speed)
    resp.ok = bool(ok)
    resp.message = "" if ok else "the controller rejected the open command"
    return resp


def _on_gripper_info(_req, resp):
    """Static metadata: what this gripper can actually do, not what it might."""
    resp.ok = True
    resp.message = ""
    resp.grip_effort_configurable = gc.GRIP_EFFORT_CONFIGURABLE
    resp.move_speed_configurable = gc.MOVE_SPEED_CONFIGURABLE
    resp.grip_speed_configurable = gc.GRIP_SPEED_CONFIGURABLE
    resp.open_speed_configurable = gc.OPEN_SPEED_CONFIGURABLE
    resp.opening_width_range_valid = gc.OPENING_WIDTH_RANGE_VALID
    resp.min_opening_width_m = gc.MIN_OPENING_M
    resp.max_opening_width_m = gc.MAX_OPENING_M
    resp.gripping_force_range_valid = gc.GRIPPING_FORCE_RANGE_VALID
    resp.min_gripping_force_n = 0.0
    resp.max_gripping_force_n = 0.0
    resp.grip_with_expected_object_width_supported = (
        gc.GRIP_WITH_EXPECTED_WIDTH_SUPPORTED)
    resp.grip_without_expected_object_width_supported = (
        gc.GRIP_WITHOUT_EXPECTED_WIDTH_SUPPORTED)
    return resp


# ---- command worker ---------------------------------------------------------
def _command_worker() -> None:
    while True:
        item = _cmd_queue.get()
        if item is None:
            return
        kind, payload = item
        try:
            if kind == "joint":
                _exec_joint_command(payload)
            else:
                _exec_pos_command(payload)
        except Exception as exc:  # noqa: BLE001
            print(f"[jaka_arm] command failed: {exc}", flush=True)


def _motion_denied() -> bool:
    """Motion gate with a rate-limited warning. True = command rejected."""
    if bool(_cfg.get("motion_enabled", False)):
        return False
    global _last_motion_warn_s
    now = time.monotonic()
    if now - _last_motion_warn_s > 10.0:
        _last_motion_warn_s = now
        print("[jaka_arm] motion command rejected: motion_enabled is false",
              flush=True)
    return True


def _exec_joint_command(msg: JointState) -> None:
    if _motion_denied():
        return
    names = list(msg.name)
    positions = list(msg.position)
    if len(names) != len(positions) or not names:
        print(f"[jaka_arm] joint_command: name/position length mismatch "
              f"({len(names)} vs {len(positions)})", flush=True)
        return
    unknown = set(names) - set(ALL_JOINT_NAMES)
    if unknown:
        print(f"[jaka_arm] joint_command: unknown joints {sorted(unknown)}",
              flush=True)
        return

    # Fill missing arm joints from current feedback so a subset is allowed.
    current = _driver.get_joint_positions_rad()
    if current is None:
        print("[jaka_arm] joint_command: no current joint feedback", flush=True)
        return
    target = dict(zip(JOINT_NAMES, current, strict=True))
    gripper_open_m = None
    for name, value in zip(names, positions, strict=True):
        if name == GRIPPER_JOINT_NAME:
            gripper_open_m = float(max(0.0, min(float(value), GRIPPER_STROKE_M)))
        else:
            target[name] = float(value)

    if gripper_open_m is not None:
        _driver.set_gripper_open_m(gripper_open_m)
    if not _driver.move_joints_rad([target[n] for n in JOINT_NAMES]):
        print("[jaka_arm] joint_command: joint move failed", flush=True)


def _exec_pos_command(msg: Pose) -> None:
    if _motion_denied():
        return
    from scipy.spatial.transform import Rotation as R

    rpy = R.from_quat([msg.orientation.x, msg.orientation.y,
                       msg.orientation.z, msg.orientation.w]).as_euler("xyz")
    if not _driver.move_pose([msg.position.x, msg.position.y, msg.position.z],
                             [float(a) for a in rpy]):
        print("[jaka_arm] pos_command: move failed", flush=True)


# ---- publishers -------------------------------------------------------------
def _publish_gripper_state(snapshot) -> None:
    """Emit one GripperState per acquisition round (not per publish tick)."""
    open_m, device_state, acquired = snapshot
    msg = GripperState()
    if open_m is None:
        # The contract wants the affected observation invalidated, not the
        # last value republished as if it were fresh.
        msg.opening_width_valid = False
        msg.opening_width_m = 0.0
    else:
        msg.opening_width_valid = True
        msg.opening_width_m = float(open_m)
    msg.grasp_state = gc.grasp_state(device_state)
    msg.motion_state = gc.motion_state(device_state)
    if acquired is not None:
        # The contract wants the acquisition instant, not the publication one.
        wall = time.time() - (time.monotonic() - acquired)
        msg.stamp.sec = int(wall)
        msg.stamp.nanosec = int((wall - int(wall)) * 1e9)
    provider.emit("robonix/primitive/gripper/state", msg)


def _gripper_loop() -> None:
    """Acquire and publish gripper state in its own thread.

    A round costs ~2.6 s (two single-entry RS485 reads). Keeping it off the
    arm loop is what lets joint_states stay at the configured rate while the
    jaws are being watched.
    """
    while not _stop_event.is_set():
        snapshot = (_driver.get_gripper_snapshot()
                    if _driver is not None else None)
        if snapshot is None:
            _stop_event.wait(0.5)
            continue
        _publish_gripper_state(snapshot)
        _stop_event.wait(GRIPPER_ROUND_GAP_S)


def _state_loop() -> None:
    hz = float(_cfg.get("state_publish_hz", 50.0))
    period = max(0.01, 1.0 / hz)
    while not _stop_event.wait(period):
        joints = _driver.get_joint_positions_rad()
        gripper = _driver.get_cached_gripper_open_m()
        pose = _driver.get_tcp_pose()
        if joints is None:
            continue
        state = JointState()
        state.header.frame_id = str(_cfg.get("base_frame", "world"))
        if gripper is None:
            # No gripper reading yet (first RS485 round still pending, or the
            # channel is down): publish the arm joints alone so arm feedback
            # never depends on gripper health. Once a valid reading arrives
            # the full name set (arm + gripper_joint) resumes on every publish.
            state.name = JOINT_NAMES
            state.position = list(joints)
        else:
            state.name = ALL_JOINT_NAMES
            state.position = list(joints) + [gripper]
        provider.emit("robonix/primitive/arm/joint_states", state)
        if pose is not None:
            from scipy.spatial.transform import Rotation as R

            pos, rpy = pose
            quat = R.from_euler("xyz", rpy).as_quat()
            end = Pose()
            end.position.x, end.position.y, end.position.z = pos
            end.orientation.x, end.orientation.y = quat[0], quat[1]
            end.orientation.z, end.orientation.w = quat[2], quat[3]
            provider.emit("robonix/primitive/arm/end_pose", end)


# ---- standard pick-stack MCP contracts -------------------------------------
# The services in the generic pick stack reach the arm through these MCP
# tools. Poses use the controller's own base frame, published as "base".
#
# The provider runs on Python 3.10 (jkrc is a 3.10 extension). There,
# robonix_api's shim annotates every MCP handler with typing.Any, which
# FastMCP treats as "wrap the result under a 'result' key" because Any is not
# a type before Python 3.11. Consumers read responses as a flat object with
# top-level "ok", so register these tools unstructured explicitly.
_MOTION_FRAME = "base"
_MOTIONS: dict[str, dict] = {}
_MOTIONS_LOCK = threading.Lock()
_MOTIONS_MAX = 128


def _register_mcp(contract_id: str):
    """Register an MCP tool with unstructured output (see the note above)."""
    def decorator(fn):
        provider._ensure_mcp_app()
        mcp_contract(
            provider._mcp_app, contract_id=contract_id, structured_output=False
        )(fn)
        fn._robonix_description = (fn.__doc__ or "").strip()
        provider._mcp_handlers.append(fn)
        return fn
    return decorator


def _envelope(payload: dict) -> Empty_Response:
    return Empty_Response(ok=True, message="", result_json=json.dumps(payload))


def _error(message: str) -> Empty_Response:
    return Empty_Response(ok=False, message=message, result_json="{}")


def _exchange(ok: bool, message: str = "", payload: dict | None = None) -> Exchange_Response:
    return Exchange_Response(
        ok=ok,
        message=message,
        result_json=json.dumps(payload) if payload is not None else "{}",
    )


def _stationary(tolerance_rad: float = 0.002, window_s: float = 0.05) -> bool:
    """Measured stillness: two joint samples, no motion beyond the tolerance."""
    if _driver is None:
        return False
    first = _driver.get_joint_positions_rad()
    time.sleep(window_s)
    second = _driver.get_joint_positions_rad()
    if first is None or second is None or len(first) != len(second):
        return False
    return max(abs(a - b) for a, b in zip(first, second, strict=True)) <= tolerance_rad


def _arm_state_payload() -> dict:
    if _driver is None:
        raise RuntimeError("provider is not active")
    joints = _driver.get_joint_positions_rad()
    pose = _driver.get_tcp_pose()
    if joints is None or pose is None:
        raise RuntimeError("no arm feedback from the controller")
    from scipy.spatial.transform import Rotation as R

    position, rpy = pose
    quaternion = R.from_euler("xyz", rpy).as_quat().tolist()
    enabled, faults = _driver.get_robot_status()
    return {
        "pose": {
            "frame_id": _MOTION_FRAME,
            "position_m": [float(v) for v in position],
            "quaternion_xyzw": [float(v) for v in quaternion],
        },
        "joints_rad": [float(v) for v in joints],
        "stationary": _stationary(),
        "enabled": enabled,
        "ready": enabled is True and not _driver.motion_active,
        "faults": faults,
    }


def _combined_state_payload() -> dict:
    """Union of arm and gripper state.

    The MCP tool name is the contract's last segment, so arm/state_snapshot
    and gripper/state_snapshot share one tool on this provider. Each caller
    reads its own keys; a section is omitted when its feedback is unavailable.
    """
    payload: dict = {}
    errors = []
    try:
        payload.update(_arm_state_payload())
    except Exception as exc:  # noqa: BLE001
        errors.append(str(exc))
    if _driver is not None:
        opening, device_state, acquired = _driver.get_gripper_measurement()
        if acquired is not None and device_state is not None:
            payload.update({
                "holding": device_state == gc.DEVICE_HOLDING,
                "moving": device_state == gc.DEVICE_MOVING,
                "sampled_at_unix_s": time.time() - (time.monotonic() - acquired),
                "opening_width_valid": opening is not None,
                "opening_width_m": float(opening) if opening is not None else 0.0,
            })
            payload.setdefault("faults", [])
        else:
            errors.append("no gripper feedback yet")
    if not payload:
        raise RuntimeError("; ".join(errors) or "no feedback")
    return payload


def _record_motion(operation_id: str, state: str, message: str = "") -> None:
    with _MOTIONS_LOCK:
        _MOTIONS[operation_id] = {"state": state, "message": message}
        while len(_MOTIONS) > _MOTIONS_MAX:
            _MOTIONS.pop(next(iter(_MOTIONS)))


def _motion_gate() -> None:
    if _driver is None:
        raise RuntimeError("provider is not active")
    if not bool(_cfg.get("motion_enabled", False)):
        raise RuntimeError("motion_enabled is false")


def _pose_rpy(pose: dict) -> tuple[list[float], list[float]]:
    from scipy.spatial.transform import Rotation as R

    position = [float(v) for v in pose["position_m"]]
    quaternion = [float(v) for v in pose["quaternion_xyzw"]]
    rpy = R.from_quat(quaternion).as_euler("xyz")
    return position, [float(v) for v in rpy]


@_register_mcp("robonix/primitive/arm/state_snapshot")
def arm_state_snapshot(msg: Empty_Request) -> Empty_Response:
    """Measured arm pose, joints, readiness, faults and motion state."""
    try:
        return _envelope(_combined_state_payload())
    except Exception as exc:  # noqa: BLE001
        return _error(str(exc))


@_register_mcp("robonix/primitive/arm/arm_capabilities")
def arm_capabilities(msg: Empty_Request) -> Empty_Response:
    """Static arm capabilities; poses use the native controller base frame."""
    return _envelope({
        "frame_id": _MOTION_FRAME,
        "native_pose_move": True,
        "native_linear_move": True,
        "stop": True,
        "ensure_enabled": True,
        "execute_trajectory": False,
    })


@_register_mcp("robonix/primitive/arm/check_pose")
def arm_check_pose(msg: Exchange_Request) -> Exchange_Response:
    """Controller IK and joint-limit check for one target pose; no motion."""
    try:
        if _driver is None:
            raise RuntimeError("provider is not active")
        request = json.loads(msg.request_json)
        position, rpy = _pose_rpy(request["pose"])
        ok, reason = _driver.check_pose(position, rpy)
        if not ok:
            return _exchange(False, reason)
        return _exchange(True, payload={"feasible": True})
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_move_pose")
def arm_native_move_pose(msg: Exchange_Request) -> Exchange_Response:
    """Move the controller to an SI base-frame pose; returns a run_id."""
    try:
        _motion_gate()
        request = json.loads(msg.request_json)
        position, rpy = _pose_rpy(request["pose"])
        path = str(request.get("path", "free"))
        if path not in ("free", "linear"):
            raise ValueError("path must be 'free' or 'linear'")
        scale = min(max(float(request.get("speed_scale", 1.0)), 0.01), 1.0)
        operation_id = uuid.uuid4().hex
        try:
            ok = _driver.move_pose(position, rpy, speed_scale=scale, path=path)
        except Exception as exc:  # noqa: BLE001
            _record_motion(operation_id, "FAILED", str(exc))
            return _exchange(True, payload={"run_id": operation_id, "state": "FAILED"})
        _record_motion(
            operation_id,
            "SUCCEEDED" if ok else "FAILED",
            "" if ok else "measured arrival check failed",
        )
        return _exchange(
            True,
            payload={
                "run_id": operation_id,
                "state": "SUCCEEDED" if ok else "FAILED",
            },
        )
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_move_joints")
def arm_native_move_joints(msg: Exchange_Request) -> Exchange_Response:
    """Move the controller to a joint target; returns a run_id."""
    try:
        _motion_gate()
        request = json.loads(msg.request_json)
        joints = [float(v) for v in request["joints_rad"]]
        if len(joints) != JOINT_COUNT:
            raise ValueError(f"expected {JOINT_COUNT} joint positions")
        scale = min(max(float(request.get("speed_scale", 1.0)), 0.01), 1.0)
        operation_id = uuid.uuid4().hex
        try:
            ok = _driver.move_joints_rad(joints, speed_scale=scale)
        except Exception as exc:  # noqa: BLE001
            _record_motion(operation_id, "FAILED", str(exc))
            return _exchange(True, payload={"run_id": operation_id, "state": "FAILED"})
        _record_motion(
            operation_id,
            "SUCCEEDED" if ok else "FAILED",
            "" if ok else "measured arrival check failed",
        )
        return _exchange(
            True,
            payload={
                "run_id": operation_id,
                "state": "SUCCEEDED" if ok else "FAILED",
            },
        )
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_motion_status")
def arm_native_motion_status(msg: Exchange_Request) -> Exchange_Response:
    """Read the terminal state of a previously started motion operation."""
    try:
        request = json.loads(msg.request_json)
        key = str(request["operation_id"])
        with _MOTIONS_LOCK:
            operation = dict(_MOTIONS.get(key, {}))
        if not operation:
            return _exchange(True, payload={"state": "NOT_FOUND"})
        return _exchange(True, payload=operation)
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/stop_motion")
def arm_stop_motion(msg: Empty_Request) -> Empty_Response:
    """Abort controller motion and report measured stillness."""
    if _driver is None:
        return _error("provider is not active")
    _driver.stop_motion()
    return _envelope({"stopped": _stationary(tolerance_rad=0.003, window_s=0.1)})


@_register_mcp("robonix/primitive/arm/ensure_enabled")
def arm_ensure_enabled(msg: Empty_Request) -> Empty_Response:
    """Enable a disabled controller once and report the measured state."""
    if _driver is None:
        return _error("provider is not active")
    enabled, faults = _driver.get_robot_status()
    if enabled is None:
        return _error("; ".join(faults) or "cannot read controller status")
    if not enabled:
        if not _driver.enable_once():
            return _error("the controller rejected the enable request")
        enabled, faults = _driver.get_robot_status()
        if enabled is None:
            return _error("enable sent but controller status unavailable: "
                          + "; ".join(faults))
        if not enabled:
            return _error("the controller did not report enabled after enable")
    return _envelope({
        "enabled": enabled,
        "ready": enabled and not _driver.motion_active,
        "faults": faults,
    })


# ---- standard gripper MCP contracts ----------------------------------------
# Same contract ids that the ROS 2 services below already serve; the pick
# stack resolves them over MCP.
@_register_mcp("robonix/primitive/gripper/state_snapshot")
def gripper_state_snapshot(msg: Empty_Request) -> Empty_Response:
    """On-demand measured jaw opening, holding state and motion state."""
    try:
        return _envelope(_combined_state_payload())
    except Exception as exc:  # noqa: BLE001
        return _error(str(exc))


@_register_mcp("robonix/primitive/gripper/info")
def gripper_info(msg: GetGripperInfo_Request) -> dict:
    """Static gripper metadata: width range and supported command forms."""
    from types import SimpleNamespace

    response = SimpleNamespace()
    _on_gripper_info(msg, response)
    return {
        "ok": response.ok,
        "message": response.message,
        "grip_effort_configurable": response.grip_effort_configurable,
        "move_speed_configurable": response.move_speed_configurable,
        "grip_speed_configurable": response.grip_speed_configurable,
        "open_speed_configurable": response.open_speed_configurable,
        "opening_width_range_valid": response.opening_width_range_valid,
        "min_opening_width_m": response.min_opening_width_m,
        "max_opening_width_m": response.max_opening_width_m,
        "gripping_force_range_valid": response.gripping_force_range_valid,
        "min_gripping_force_n": response.min_gripping_force_n,
        "max_gripping_force_n": response.max_gripping_force_n,
        "grip_with_expected_object_width_supported":
            response.grip_with_expected_object_width_supported,
        "grip_without_expected_object_width_supported":
            response.grip_without_expected_object_width_supported,
    }


@_register_mcp("robonix/primitive/gripper/grip")
def gripper_grip(msg: Grip_Request) -> dict:
    """Close adaptively; observe gripper/state for contact and measured opening."""
    from types import SimpleNamespace

    response = SimpleNamespace(ok=False, message="")
    _on_gripper_grip(msg, response)
    return {"ok": response.ok, "message": response.message}


@_register_mcp("robonix/primitive/gripper/open")
def gripper_open(msg: Open_Request) -> dict:
    """Open to the configured endpoint; observe gripper/state."""
    from types import SimpleNamespace

    response = SimpleNamespace(ok=False, message="")
    _on_gripper_open(msg, response)
    return {"ok": response.ok, "message": response.message}


if __name__ == "__main__":
    provider.run()

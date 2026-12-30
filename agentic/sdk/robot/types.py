"""Generated from sdk/contracts.py by deploy/generate_sdk.py; do not edit."""
from dataclasses import dataclass,field
from typing import Any
from agentic.sdk.types import Request,Result

@dataclass(frozen=True,kw_only=True)
class GetStatusRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class GetStatusResult(Result):
    backend: str
    simulated: bool
    read_only: bool | None = field(default=None,metadata={"omit_none":True})
    nodes: list[list[str]] | None = field(default=None,metadata={"omit_none":True})
    discovery_seconds: float | None = field(default=None,metadata={"omit_none":True})
    position_m: float | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class CameraCaptureRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class CameraCaptureResult(Result):
    simulated: bool
    image_available: bool
    artifact_id: str | None = field(default=None,metadata={"omit_none":True})
    image_path: str | None = field(default=None,metadata={"omit_none":True})
    metadata_path: str | None = field(default=None,metadata={"omit_none":True})
    width: int | None = field(default=None,metadata={"omit_none":True})
    height: int | None = field(default=None,metadata={"omit_none":True})
    frame_id: str | None = field(default=None,metadata={"omit_none":True})
    topic: str | None = field(default=None,metadata={"omit_none":True})
    acquired_at: float | None = field(default=None,metadata={"omit_none":True})
    requested_at: float | None = field(default=None,metadata={"omit_none":True})
    received_age_s: float | None = field(default=None,metadata={"omit_none":True})
    encoding: str | None = field(default=None,metadata={"omit_none":True})
    frame: str | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseMoveSimulatedRequest(Request):
    distance_m: float

@dataclass(frozen=True,kw_only=True)
class BaseMoveSimulatedResult(Result):
    simulated: bool
    position_m: float

@dataclass(frozen=True,kw_only=True)
class ArmMoveByRequest(Request):
    dx_m: float = 0.0
    dy_m: float = 0.0
    dz_m: float = 0.0
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    frame: str = 'base'

@dataclass(frozen=True,kw_only=True)
class ArmMoveResult(Result):
    simulated: bool
    duration_s: float
    duration_source: str | None = field(default=None,metadata={"omit_none":True})
    max_delta_pulse: float | None = field(default=None,metadata={"omit_none":True})
    command_completed: bool
    physical_pulses: dict[str, int]
    step: str
    target_reached: bool
    start_position_m: list[float]
    target_position_m: list[float]
    delta_m: list[float]
    frame_id: str
    gripper_preserved: bool
    collision_checked: bool
    execution_mode: str
    interpolation: str
    checked_constraints: dict[str, bool]
    predicted_position_m: list[float] | None = field(default=None,metadata={"omit_none":True})
    orientation_error_deg: float | None = field(default=None,metadata={"omit_none":True})
    position_tolerance_m: float | None = field(default=None,metadata={"omit_none":True})
    orientation_tolerance_deg: float | None = field(default=None,metadata={"omit_none":True})
    initial_pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})
    pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})
    kind: str | None = field(default=None,metadata={"omit_none":True})
    pitch_deg: float | None = field(default=None,metadata={"omit_none":True})
    pitch_error_deg: float | None = field(default=None,metadata={"omit_none":True})
    orientation_xyzw: list[float] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class GetModelRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class GetModelResult(Result):
    simulated: bool
    base_frame: str
    chassis_frame: str | None = field(default=None,metadata={"omit_none":True})
    base_control: dict[str, Any] | None = field(default=None,metadata={"omit_none":True})
    joint_angle_maps: dict[str, Any] | None = field(default=None,metadata={"omit_none":True})
    joint_ids: list[int]
    gripper_id: int
    workspace_m: list[list[float]]
    joint_pulse_limits: dict[str, list[int]]
    execution_mode: str
    interpolation: str
    velocity_limits_enforced: bool
    acceleration_limits_enforced: bool
    gripper_open_pulse: float
    gripper_closed_pulse: float

@dataclass(frozen=True,kw_only=True)
class JointGetStateRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class JointGetStateResult(Result):
    simulated: bool
    physical_pulses: dict[str, int]
    acquired_at: float
    unit: str

@dataclass(frozen=True,kw_only=True)
class JointSetPulsesRequest(Request):
    pulses: dict[str, int]
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    expected_pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class JointSetPulsesResult(Result):
    simulated: bool
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    duration_source: str | None = field(default=None,metadata={"omit_none":True})
    max_delta_pulse: float | None = field(default=None,metadata={"omit_none":True})
    command_completed: bool
    physical_pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})
    step: str | None = field(default=None,metadata={"omit_none":True})
    target_reached: bool

@dataclass(frozen=True,kw_only=True)
class JointOffsetPulseRequest(Request):
    joint_id: int
    delta_pulse: int
    duration_s: float | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class JointOffsetPulseResult(Result):
    simulated: bool
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    duration_source: str | None = field(default=None,metadata={"omit_none":True})
    max_delta_pulse: float | None = field(default=None,metadata={"omit_none":True})
    command_completed: bool
    physical_pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})
    step: str | None = field(default=None,metadata={"omit_none":True})
    target_reached: bool

@dataclass(frozen=True,kw_only=True)
class GripperGetStateRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class GripperGetStateResult(Result):
    simulated: bool
    opening: float
    pulse: int
    acquired_at: float

@dataclass(frozen=True,kw_only=True)
class GripperSetOpeningRequest(Request):
    opening: float
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    expected_pulses: dict[str, int] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class GripperSetOpeningResult(Result):
    simulated: bool
    opening: float
    pulse: int
    acquired_at: float
    duration_s: float | None = field(default=None,metadata={"omit_none":True})
    duration_source: str | None = field(default=None,metadata={"omit_none":True})
    max_delta_pulse: float | None = field(default=None,metadata={"omit_none":True})
    command_completed: bool
    target_reached: bool
    physical_pulses: dict[str, int]

@dataclass(frozen=True,kw_only=True)
class ArmGetPoseRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class ArmGetPoseResult(Result):
    simulated: bool
    position_m: list[float]
    orientation_xyzw: list[float]
    frame_id: str
    physical_pulses: dict[str, int]

@dataclass(frozen=True,kw_only=True)
class ArmForwardKinematicsRequest(Request):
    pulses: dict[str, int]

@dataclass(frozen=True,kw_only=True)
class ArmForwardKinematicsResult(Result):
    simulated: bool
    position_m: list[float]
    orientation_xyzw: list[float]
    frame_id: str

@dataclass(frozen=True,kw_only=True)
class ArmInverseKinematicsRequest(Request):
    position_m: list[float]
    pitch_deg: float | list[float]

@dataclass(frozen=True,kw_only=True)
class ArmInverseKinematicsResult(Result):
    simulated: bool
    pulses: dict[str, int]
    initial_pulses: dict[str, int]
    target_position_m: list[float]
    predicted_position_m: list[float]
    frame_id: str
    pitch_deg: float
    pitch_error_deg: float | None = field(default=None,metadata={"omit_none":True})
    orientation_xyzw: list[float] | None = field(default=None,metadata={"omit_none":True})
    collision_checked: bool

@dataclass(frozen=True,kw_only=True)
class ArmMoveToRequest(Request):
    position_m: list[float]
    pitch_deg: float
    duration_s: float | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class CameraCapturePointCloudRequest(Request):
    frame: str = 'sensor'

@dataclass(frozen=True,kw_only=True)
class CameraCapturePointCloudResult(Result):
    simulated: bool
    artifact_id: str
    points_path: str
    metadata_path: str
    format: str
    point_count: int
    frame_id: str
    acquired_at: float
    physical_pulses: dict[str, int]

@dataclass(frozen=True,kw_only=True)
class FrameTransformPointsRequest(Request):
    points_m: list[list[float]]
    source_frame: str
    target_frame: str

@dataclass(frozen=True,kw_only=True)
class FrameTransformPointsResult(Result):
    simulated: bool
    points_m: list[list[float]]
    frame_id: str

@dataclass(frozen=True,kw_only=True)
class BaseGetStateRequest(Request):
    odometry: str | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseGetStateResult(Result):
    simulated: bool
    frame_id: str
    child_frame_id: str
    position_m: list[float]
    yaw_rad: float
    velocity: dict[str, float]
    acquired_at: float
    age_s: float
    odometry_source: str
    physical_stop_verified: bool
    watchdog_verified: bool
    watchdog_timeout_s: float
    position_feedback_verified: bool
    heading_feedback_verified: bool
    heading_source: str
    odometry: str | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseDriveRequest(Request):
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0
    duration_s: float

@dataclass(frozen=True,kw_only=True)
class BaseDriveResult(Result):
    simulated: bool
    command_completed: bool
    stop_command_sent: bool
    physical_stop_verified: bool
    elapsed_s: float
    frame_id: str

@dataclass(frozen=True,kw_only=True)
class BaseStopRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class BaseStopResult(Result):
    simulated: bool
    command_completed: bool
    stop_command_sent: bool
    physical_stop_verified: bool
    elapsed_s: float
    frame_id: str

@dataclass(frozen=True,kw_only=True)
class BaseMoveByRequest(Request):
    dx_m: float = 0.0
    dy_m: float = 0.0
    max_speed_m_s: float | None = field(default=None,metadata={"omit_none":True})
    tolerance_m: float | None = field(default=None,metadata={"omit_none":True})
    timeout_s: float | None = field(default=None,metadata={"omit_none":True})
    odometry: str | None = field(default=None,metadata={"omit_none":True})
    reference: dict[str, Any] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseMoveByResult(Result):
    simulated: bool
    command_completed: bool
    stop_command_sent: bool
    physical_stop_verified: bool
    elapsed_s: float
    frame_id: str
    target_reached: bool | None
    feedback_stop_confirmed: bool
    feedback_frame_id: str | None
    heading_source: str
    odometry: str
    arrival_checked: bool
    control_mode: str
    planned_duration_s: float
    initial_position_m: list[float] | None
    target_position_m: list[float] | None
    final_position_m: list[float] | None
    position_error_m: float | None
    initial_yaw_rad: float | None
    final_yaw_rad: float | None
    yaw_error_rad: float | None
    odometry_source: str

@dataclass(frozen=True,kw_only=True)
class BaseRotateByRequest(Request):
    angle_rad: float
    max_angular_speed_rad_s: float | None = field(default=None,metadata={"omit_none":True})
    tolerance_rad: float | None = field(default=None,metadata={"omit_none":True})
    timeout_s: float | None = field(default=None,metadata={"omit_none":True})
    odometry: str | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseRotateByResult(Result):
    simulated: bool
    command_completed: bool
    stop_command_sent: bool
    physical_stop_verified: bool
    elapsed_s: float
    frame_id: str
    target_reached: bool | None
    feedback_stop_confirmed: bool
    feedback_frame_id: str | None
    heading_source: str
    odometry: str
    arrival_checked: bool
    control_mode: str
    planned_duration_s: float
    initial_yaw_rad: float | None
    final_yaw_rad: float | None
    requested_angle_rad: float
    rotated_angle_rad: float | None
    angle_error_rad: float | None

@dataclass(frozen=True,kw_only=True)
class BaseNavigateByRequest(Request):
    dx_m: float = 0.0
    dy_m: float = 0.0
    yaw_rad: float = 0.0
    timeout_s: float = 120.0
    mode: str = 'execute'
    goal_candidates: list[dict[str, Any]] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class BaseNavigateByResult(Result):
    simulated: bool
    command_completed: bool
    stop_command_sent: bool
    physical_stop_verified: bool
    elapsed_s: float
    frame_id: str
    target_reached: bool
    arrival_checked: bool
    chassis_frame_id: str
    initial_position_m: list[float]
    target_position_m: list[float]
    final_position_m: list[float]
    initial_yaw_rad: float
    target_yaw_rad: float
    final_yaw_rad: float
    position_error_m: float
    yaw_error_rad: float
    obstacle_avoidance: Any
    navigation_status: Any
    plan_only: bool | None = field(default=None,metadata={"omit_none":True})
    selected_index: int | None = field(default=None,metadata={"omit_none":True})
    checked_candidates: list[dict[str, Any]] | None = field(default=None,metadata={"omit_none":True})

@dataclass(frozen=True,kw_only=True)
class LidarScanRequest(Request):
    pass

@dataclass(frozen=True,kw_only=True)
class LidarScanResult(Result):
    simulated: bool
    frame_id: str
    sensor_frame_id: str
    acquired_at: float
    age_s: float
    range_min_m: float
    range_max_m: float
    bearings_rad: list[float]
    ranges_m: list[float | None]
    points_m: list[list[float] | None]

@dataclass(frozen=True,kw_only=True)
class FrameProjectXyRequest(Request):
    points_m: list[list[float]]
    source_frame: str
    target_frame: str

@dataclass(frozen=True,kw_only=True)
class FrameProjectXyResult(Result):
    simulated: bool
    points_xy_m: list[list[float]]
    frame_id: str
    source_frame: str
    calibration_source: str

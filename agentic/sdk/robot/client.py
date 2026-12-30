"""Generated from sdk/contracts.py by deploy/generate_sdk.py; do not edit."""
from typing import Any
from agentic.sdk.invocation import Call,Method
from agentic.sdk.contracts import CONTRACTS
from .types import (
    ArmForwardKinematicsRequest,
    ArmForwardKinematicsResult,
    ArmGetPoseRequest,
    ArmGetPoseResult,
    ArmInverseKinematicsRequest,
    ArmInverseKinematicsResult,
    ArmMoveByRequest,
    ArmMoveResult,
    ArmMoveToRequest,
    BaseDriveRequest,
    BaseDriveResult,
    BaseGetStateRequest,
    BaseGetStateResult,
    BaseMoveByRequest,
    BaseMoveByResult,
    BaseMoveSimulatedRequest,
    BaseMoveSimulatedResult,
    BaseNavigateByRequest,
    BaseNavigateByResult,
    BaseRotateByRequest,
    BaseRotateByResult,
    BaseStopRequest,
    BaseStopResult,
    CameraCapturePointCloudRequest,
    CameraCapturePointCloudResult,
    CameraCaptureRequest,
    CameraCaptureResult,
    FrameProjectXyRequest,
    FrameProjectXyResult,
    FrameTransformPointsRequest,
    FrameTransformPointsResult,
    GetModelRequest,
    GetModelResult,
    GetStatusRequest,
    GetStatusResult,
    GripperGetStateRequest,
    GripperGetStateResult,
    GripperSetOpeningRequest,
    GripperSetOpeningResult,
    JointGetStateRequest,
    JointGetStateResult,
    JointOffsetPulseRequest,
    JointOffsetPulseResult,
    JointSetPulsesRequest,
    JointSetPulsesResult,
    LidarScanRequest,
    LidarScanResult,
)

class RobotSDK:
    def __init__(self,channel):self._channel=channel

    def get_status(self)->Call[GetStatusResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.get_status'], GetStatusRequest, GetStatusResult),
            GetStatusRequest(),
        )

    def camera_capture(self)->Call[CameraCaptureResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.camera_capture'], CameraCaptureRequest, CameraCaptureResult),
            CameraCaptureRequest(),
        )

    def base_move_simulated(self, distance_m:float)->Call[BaseMoveSimulatedResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_move_simulated'], BaseMoveSimulatedRequest, BaseMoveSimulatedResult),
            BaseMoveSimulatedRequest(distance_m=distance_m),
        )

    def arm_move_by(self, dx_m:float=0.0, dy_m:float=0.0, dz_m:float=0.0, duration_s:float | None=None, frame:str='base')->Call[ArmMoveResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.arm_move_by'], ArmMoveByRequest, ArmMoveResult),
            ArmMoveByRequest(dx_m=dx_m, dy_m=dy_m, dz_m=dz_m, duration_s=duration_s, frame=frame),
        )

    def get_model(self)->Call[GetModelResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.get_model'], GetModelRequest, GetModelResult),
            GetModelRequest(),
        )

    def joint_get_state(self)->Call[JointGetStateResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.joint_get_state'], JointGetStateRequest, JointGetStateResult),
            JointGetStateRequest(),
        )

    def joint_set_pulses(self, pulses:dict[str, int], duration_s:float | None=None, expected_pulses:dict[str, int] | None=None)->Call[JointSetPulsesResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.joint_set_pulses'], JointSetPulsesRequest, JointSetPulsesResult),
            JointSetPulsesRequest(pulses=pulses, duration_s=duration_s, expected_pulses=expected_pulses),
        )

    def joint_offset_pulse(self, joint_id:int, delta_pulse:int, duration_s:float | None=None)->Call[JointOffsetPulseResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.joint_offset_pulse'], JointOffsetPulseRequest, JointOffsetPulseResult),
            JointOffsetPulseRequest(joint_id=joint_id, delta_pulse=delta_pulse, duration_s=duration_s),
        )

    def gripper_get_state(self)->Call[GripperGetStateResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.gripper_get_state'], GripperGetStateRequest, GripperGetStateResult),
            GripperGetStateRequest(),
        )

    def gripper_set_opening(self, opening:float, duration_s:float | None=None, expected_pulses:dict[str, int] | None=None)->Call[GripperSetOpeningResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.gripper_set_opening'], GripperSetOpeningRequest, GripperSetOpeningResult),
            GripperSetOpeningRequest(opening=opening, duration_s=duration_s, expected_pulses=expected_pulses),
        )

    def arm_get_pose(self)->Call[ArmGetPoseResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.arm_get_pose'], ArmGetPoseRequest, ArmGetPoseResult),
            ArmGetPoseRequest(),
        )

    def arm_forward_kinematics(self, pulses:dict[str, int])->Call[ArmForwardKinematicsResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.arm_forward_kinematics'], ArmForwardKinematicsRequest, ArmForwardKinematicsResult),
            ArmForwardKinematicsRequest(pulses=pulses),
        )

    def arm_inverse_kinematics(self, position_m:list[float], pitch_deg:float | list[float])->Call[ArmInverseKinematicsResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.arm_inverse_kinematics'], ArmInverseKinematicsRequest, ArmInverseKinematicsResult),
            ArmInverseKinematicsRequest(position_m=position_m, pitch_deg=pitch_deg),
        )

    def arm_move_to(self, position_m:list[float], pitch_deg:float, duration_s:float | None=None)->Call[ArmMoveResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.arm_move_to'], ArmMoveToRequest, ArmMoveResult),
            ArmMoveToRequest(position_m=position_m, pitch_deg=pitch_deg, duration_s=duration_s),
        )

    def camera_capture_point_cloud(self, frame:str='sensor')->Call[CameraCapturePointCloudResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.camera_capture_point_cloud'], CameraCapturePointCloudRequest, CameraCapturePointCloudResult),
            CameraCapturePointCloudRequest(frame=frame),
        )

    def frame_transform_points(self, points_m:list[list[float]], source_frame:str, target_frame:str)->Call[FrameTransformPointsResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.frame_transform_points'], FrameTransformPointsRequest, FrameTransformPointsResult),
            FrameTransformPointsRequest(points_m=points_m, source_frame=source_frame, target_frame=target_frame),
        )

    def base_get_state(self, odometry:str | None=None)->Call[BaseGetStateResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_get_state'], BaseGetStateRequest, BaseGetStateResult),
            BaseGetStateRequest(odometry=odometry),
        )

    def base_drive(self, duration_s:float, vx_m_s:float=0.0, vy_m_s:float=0.0, wz_rad_s:float=0.0)->Call[BaseDriveResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_drive'], BaseDriveRequest, BaseDriveResult),
            BaseDriveRequest(vx_m_s=vx_m_s, vy_m_s=vy_m_s, wz_rad_s=wz_rad_s, duration_s=duration_s),
        )

    def base_stop(self)->Call[BaseStopResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_stop'], BaseStopRequest, BaseStopResult),
            BaseStopRequest(),
        )

    def base_move_by(self, dx_m:float=0.0, dy_m:float=0.0, max_speed_m_s:float | None=None, tolerance_m:float | None=None, timeout_s:float | None=None, odometry:str | None=None, reference:dict[str, Any] | None=None)->Call[BaseMoveByResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_move_by'], BaseMoveByRequest, BaseMoveByResult),
            BaseMoveByRequest(dx_m=dx_m, dy_m=dy_m, max_speed_m_s=max_speed_m_s, tolerance_m=tolerance_m, timeout_s=timeout_s, odometry=odometry, reference=reference),
        )

    def base_rotate_by(self, angle_rad:float, max_angular_speed_rad_s:float | None=None, tolerance_rad:float | None=None, timeout_s:float | None=None, odometry:str | None=None)->Call[BaseRotateByResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_rotate_by'], BaseRotateByRequest, BaseRotateByResult),
            BaseRotateByRequest(angle_rad=angle_rad, max_angular_speed_rad_s=max_angular_speed_rad_s, tolerance_rad=tolerance_rad, timeout_s=timeout_s, odometry=odometry),
        )

    def base_navigate_by(self, dx_m:float=0.0, dy_m:float=0.0, yaw_rad:float=0.0, timeout_s:float=120.0, mode:str='execute', goal_candidates:list[dict[str, Any]] | None=None)->Call[BaseNavigateByResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.base_navigate_by'], BaseNavigateByRequest, BaseNavigateByResult),
            BaseNavigateByRequest(dx_m=dx_m, dy_m=dy_m, yaw_rad=yaw_rad, timeout_s=timeout_s, mode=mode, goal_candidates=goal_candidates),
        )

    def lidar_scan(self)->Call[LidarScanResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.lidar_scan'], LidarScanRequest, LidarScanResult),
            LidarScanRequest(),
        )

    def frame_project_xy(self, points_m:list[list[float]], source_frame:str, target_frame:str)->Call[FrameProjectXyResult]:
        return Call(
            self._channel,
            Method(CONTRACTS['robot.frame_project_xy'], FrameProjectXyRequest, FrameProjectXyResult),
            FrameProjectXyRequest(points_m=points_m, source_frame=source_frame, target_frame=target_frame),
        )

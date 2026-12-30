"""Explicit built-in execution profiles. Never infer queue or effect from spelling."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Profile:
    queue: str | None
    kind: str

PROFILES={
    'llm.chat':Profile('model','model'),
    'memory.remember':Profile('memory','write'),
    'memory.search':Profile('memory','query'),
    'memory.forget':Profile('memory','write'),
    'system.info':Profile(None,'query'),
    'system.sleep':Profile(None,'timer'),
    'robot.get_status':Profile('manipulation','query'),
    'robot.get_model':Profile('manipulation','query'),
    'robot.camera_capture':Profile('perception','artifact'),
    'robot.lidar_scan':Profile('perception','query'),
    'robot.camera_capture_point_cloud':Profile('perception','artifact'),
    'robot.frame_transform_points':Profile('perception','query'),
    'robot.frame_project_xy':Profile('perception','query'),
    'robot.joint_get_state':Profile('manipulation','query'),
    'robot.gripper_get_state':Profile('manipulation','query'),
    'robot.arm_get_pose':Profile('manipulation','query'),
    'robot.arm_forward_kinematics':Profile('manipulation','compute'),
    'robot.arm_inverse_kinematics':Profile('manipulation','compute'),
    'robot.arm_move_to':Profile('manipulation','command'),
    'robot.arm_move_by':Profile('manipulation','command'),
    'robot.joint_set_pulses':Profile('manipulation','command'),
    'robot.joint_offset_pulse':Profile('manipulation','command'),
    'robot.gripper_set_opening':Profile('manipulation','command'),
    'robot.base_move_simulated':Profile('manipulation','command'),
    'robot.base_get_state':Profile('manipulation','query'),
    'robot.base_drive':Profile('manipulation','command'),
    'robot.base_move_by':Profile('manipulation','command'),
    'robot.base_rotate_by':Profile('manipulation','command'),
    'robot.base_navigate_by':Profile('navigation','command'),
    # A stop is an out-of-band control request: it must not queue behind its drive.
    'robot.base_stop':Profile(None,'internal'),
}

def check_profiles():
    from agentic.sdk.contracts import CONTRACTS
    from agentic.kernel.requests import KINDS
    from agentic.kernel.queues import DOMAINS
    if set(PROFILES)!=set(CONTRACTS):raise ValueError('Every SDK contract must have exactly one explicit execution profile')
    if any(p.kind not in KINDS for p in PROFILES.values()):raise ValueError('Invalid execution profile kind')
    if any(p.queue is not None and p.queue not in DOMAINS for p in PROFILES.values()):raise ValueError('Invalid execution profile queue')

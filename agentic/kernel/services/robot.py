"""Robot operation service and resource policy, independent of ROS imports."""
from agentic.kernel.catalog import builtin
from agentic.kernel.services.robot_resources import RobotResources

class RobotService:
    def __init__(self,control,*,camera=None,discovery=None,base=None,ranges=None,simulated=False):
        self.control=control;self.camera=camera or control;self.discovery=discovery or control;self.simulated=simulated
        self.base=base or control
        self.ranges=ranges or control
    async def lidar_scan(self):return await self.ranges.lidar_scan()
    async def get_status(self):
        return await self.discovery.get_status()
    async def camera_capture(self):return await self.camera.camera_capture()
    async def base_move_simulated(self, distance_m):
        return await self.control.base_move_simulated(distance_m=distance_m)
    async def base_get_state(self,odometry=None):return await self.base.base_get_state(odometry=odometry)
    async def base_drive(self, duration_s, vx_m_s=0.0, vy_m_s=0.0, wz_rad_s=0.0):
        return await self.base.base_drive(duration_s=duration_s,vx_m_s=vx_m_s,vy_m_s=vy_m_s,wz_rad_s=wz_rad_s)
    async def base_stop(self):return await self.base.base_stop()
    async def base_navigate_by(self,dx_m=0.,dy_m=0.,yaw_rad=0.,timeout_s=120.,mode='execute',goal_candidates=None):
        return await self.base.base_navigate_by(dx_m=dx_m,dy_m=dy_m,yaw_rad=yaw_rad,timeout_s=timeout_s,mode=mode,goal_candidates=goal_candidates)
    async def base_move_by(self,dx_m=0.,dy_m=0.,max_speed_m_s=None,tolerance_m=None,timeout_s=None,reference=None,odometry=None):
        return await self.base.base_move_by(dx_m=dx_m,dy_m=dy_m,max_speed_m_s=max_speed_m_s,tolerance_m=tolerance_m,timeout_s=timeout_s,odometry=odometry,**({'reference':reference} if reference is not None else {}))
    async def base_rotate_by(self,angle_rad,max_angular_speed_rad_s=None,tolerance_rad=None,timeout_s=None,odometry=None):
        return await self.base.base_rotate_by(angle_rad=angle_rad,max_angular_speed_rad_s=max_angular_speed_rad_s,tolerance_rad=tolerance_rad,timeout_s=timeout_s)
    async def get_model(self):
        return await self.control.get_model()
    async def joint_get_state(self):
        return await self.control.joint_get_state()
    async def arm_forward_kinematics(self, pulses):
        return await self.control.arm_forward_kinematics(pulses=pulses)
    async def arm_get_pose(self):
        return await self.control.arm_get_pose()
    async def arm_inverse_kinematics(self, position_m, pitch_deg):
        return await self.control.arm_inverse_kinematics(position_m=position_m,pitch_deg=pitch_deg)
    async def joint_set_pulses(self, pulses, duration_s=None, expected_pulses=None):
        return await self.control.joint_set_pulses(pulses=pulses,duration_s=duration_s,expected_pulses=expected_pulses)
    async def joint_offset_pulse(self, joint_id, delta_pulse, duration_s=None):
        return await self.control.joint_offset_pulse(joint_id=joint_id,delta_pulse=delta_pulse,duration_s=duration_s)
    async def gripper_get_state(self):
        return await self.control.gripper_get_state()
    async def gripper_set_opening(self, opening, duration_s=None, expected_pulses=None):
        return await self.control.gripper_set_opening(opening=opening,duration_s=duration_s,expected_pulses=expected_pulses)
    async def arm_move_to(self,position_m,pitch_deg,duration_s=None):
        return await self.control.arm_move_to(position_m=position_m,pitch_deg=pitch_deg,duration_s=duration_s)
    async def arm_move_by(self,dx_m=0.,dy_m=0.,dz_m=0.,duration_s=None,frame='base'):
        return await self.control.arm_move_by(dx_m=dx_m,dy_m=dy_m,dz_m=dz_m,duration_s=duration_s,frame=frame)
    async def camera_capture_point_cloud(self, frame='sensor'):
        return await self.control.camera_capture_point_cloud(frame=frame)
    async def frame_transform_points(self, points_m, source_frame, target_frame):
        return await self.control.frame_transform_points(points_m=points_m,source_frame=source_frame,target_frame=target_frame)
    async def frame_project_xy(self,points_m,source_frame,target_frame):
        return await self.control.frame_project_xy(points_m=points_m,source_frame=source_frame,target_frame=target_frame)
    def register(self,registry):
        policy=RobotResources(self.simulated)
        names=('get_status','camera_capture','base_move_simulated','get_model','joint_get_state','joint_set_pulses','joint_offset_pulse',
               'gripper_get_state','gripper_set_opening','arm_get_pose','arm_forward_kinematics','arm_inverse_kinematics',
               'arm_move_to','arm_move_by','camera_capture_point_cloud','frame_transform_points','frame_project_xy',
               'base_get_state','base_drive','base_stop','base_move_by','base_rotate_by','base_navigate_by','lidar_scan')
        for name in names:
            backend_name=name
            target=self.ranges if name=='lidar_scan' else self.base if name.startswith('base_') else self.control
            if name not in ('get_status','camera_capture') and (target is None or not hasattr(target,backend_name)):continue
            usage=policy.envelope(name)
            summary=None
            if not self.simulated and name in ('arm_move_to','arm_move_by'):
                summary=lambda params,kind=name:self.control.arm_approval(kind,params)
            elif not self.simulated and name in ('joint_set_pulses','joint_offset_pulse','gripper_set_opening'):
                summary=lambda params,kind=name:self.control.control_approval(kind,params)
            registry.register(builtin('robot.'+name,usage.resources,getattr(self,name),simulated=self.simulated,approval_summary=summary,
                resource_resolver=lambda params,method=name:policy.usage(method,params),uncertain_resources=usage.uncertain,
                parameter_resolver=(lambda params,method=name,adapter=target:adapter.resolve_params(method,params)) if hasattr(target,'resolve_params') else None))

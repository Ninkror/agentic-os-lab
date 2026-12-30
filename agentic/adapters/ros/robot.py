"""Generic hardware limits, kinematics, atomic controls and atomic endpoint movement."""
import asyncio
from copy import deepcopy
import math
from pathlib import Path
import uuid
from agentic.adapters.robot_profile import profile,plan_semantics
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit

from agentic.adapters.control import resolve_arm,base_profile,arm_duration_settings

class RobotBackend:
    def resolve_params(self,method,params):return resolve_arm(self.backend.config,method,params)
    def __init__(self,backend):
        self.backend=backend
        self.config=backend.config.ros.get('robot',{})

    def profile(self):
        return profile(self.config)

    async def get_model(self):
        settings=self.settings(require_hand_eye=False);profile=self.profile()
        return {'simulated':False,'base_frame':settings['base_frame'],'chassis_frame':self.backend.config.ros.get('base',{}).get('base_frame','base_footprint'),'workspace_m':settings['workspace'],
                'base_control':base_profile(self.backend.config),'joint_ids':[1,2,3,4,5],'gripper_id':10,**profile}

    async def invoke(self,operation,**params):
        params=self.resolve_params(operation,params)
        params={key:value for key,value in params.items() if value is not None}
        payload={**self.settings(require_hand_eye=False),**self.profile(),**params,'operation':operation,'limits':self.backend.config.limits.snapshot()}
        if operation in ('command','motion','arm_move_to','arm_move_by') and params.get('duration_s') is None and params.get('duration') is None:
            payload['duration_settings']=arm_duration_settings(self.backend.config)
        program=Path(__file__).with_name('robot_worker.py').read_text()
        job=asyncio.create_task(asyncio.to_thread(self.backend.run,program,payload,max(limit('ros.operation_seconds'),float(params.get('duration_s',params.get('duration',0)))+limit('ros.discovery_seconds')+limit('ros.response_seconds'))))
        try:return await asyncio.shield(job)
        except asyncio.CancelledError:
            await asyncio.gather(job,return_exceptions=True)
            raise

    async def joint_get_state(self):return await self.invoke('joints')
    async def arm_get_pose(self):return await self.invoke('arm_get_pose')
    async def arm_forward_kinematics(self,pulses):return await self.invoke('arm_forward_kinematics',pulses=pulses)
    async def arm_inverse_kinematics(self,position_m,pitch_deg):return await self.invoke('arm_inverse_kinematics',position_m=position_m,pitch_deg=pitch_deg)
    async def gripper_get_state(self):return await self.invoke('gripper_get_state')

    async def command(self,**params):
        return await self.invoke('command',**params)

    async def joint_set_pulses(self,pulses,duration_s=None,expected_pulses=None):
        return await self.command(kind='targets',pulses=pulses,duration_s=self.resolve_params('joint_set_pulses',{'duration_s':duration_s}).get('duration_s'),expected_pulses=expected_pulses or {})

    async def joint_offset_pulse(self,joint_id,delta_pulse,duration_s=None):
        return await self.command(kind='offset',joint_id=joint_id,delta_pulse=delta_pulse,duration_s=self.resolve_params('joint_offset_pulse',{'duration_s':duration_s}).get('duration_s'))

    async def gripper_set_opening(self,opening,duration_s=None,expected_pulses=None):
        return await self.command(kind='gripper',opening=opening,duration_s=self.resolve_params('gripper_set_opening',{'duration_s':duration_s}).get('duration_s'),expected_pulses=expected_pulses or {})

    async def arm_move_to(self,position_m,pitch_deg,duration_s=None):
        return await self.invoke('arm_move_to',position_m=position_m,pitch_deg=pitch_deg,duration_s=duration_s)

    async def arm_move_by(self,dx_m=0.,dy_m=0.,dz_m=0.,duration_s=None,frame='base'):
        return await self.invoke('arm_move_by',dx_m=dx_m,dy_m=dy_m,dz_m=dz_m,duration_s=duration_s,frame=frame)

    def arm_approval(self,name,params):
        return {'summary':'移动机械臂末端，保持夹爪开合','method':name,**params,
                'note':'计算与执行在同一资源租约内完成；关节插补，未经碰撞规划。'}

    def control_approval(self,name,params):
        value={'summary':{'joint_set_pulses':'设置关节绝对脉冲','joint_offset_pulse':'按实时反馈调整单关节脉冲',
                          'gripper_set_opening':'设置夹爪归一化开口'}[name],
               'duration_s':params.get('duration_s'),'duration_mode':'explicit' if params.get('duration_s') is not None else 'joint_travel',
               'note':'仅批准本次调用；自动时长在执行时按实际关节幅度计算。'}
        if name=='joint_set_pulses':value['servo_pulses']=params['pulses']
        elif name=='joint_offset_pulse':value.update(joint_id=params['joint_id'],delta_pulse=params['delta_pulse'])
        else:value['opening']=params['opening']
        return value

    async def camera_capture_point_cloud(self,frame='sensor'):
        artifact=uuid.uuid4().hex;directory=self.backend.config.root/'var/data/point_clouds'/artifact
        if not directory.resolve().is_relative_to(self.backend.config.root):raise AgenticError('artifact_path','Cloud path escapes root')
        directory.mkdir(parents=True,exist_ok=False)
        payload={**self.settings(require_hand_eye=frame=='base'),**self.profile(),'operation':'camera_capture_point_cloud',
                 'frame':frame,'directory':str(directory),'artifact_id':artifact}
        return await self.perception(payload)

    async def frame_transform_points(self,points_m,source_frame,target_frame):
        if source_frame==target_frame:
            return {'simulated':False,'points_m':deepcopy(points_m),'frame_id':target_frame}
        return await self.perception({**self.settings(require_hand_eye=False),'operation':'frame_transform_points',
                                     'points_m':points_m,'source_frame':source_frame,'target_frame':target_frame})

    async def frame_project_xy(self,points_m,source_frame,target_frame):
        from agentic.adapters.planar_frames import configured_projection
        value=configured_projection(self.backend.config.ros,points_m,source_frame,target_frame)
        if value is None:
            data=await self.frame_transform_points(points_m,source_frame,target_frame)
            value=([p[:2] for p in data['points_m']],'tf')
        return {'simulated':False,'points_xy_m':value[0],'frame_id':target_frame,'source_frame':source_frame,'calibration_source':value[1]}

    async def perception(self,payload):
        program=Path(__file__).with_name('perception_worker.py').read_text()
        job=asyncio.create_task(asyncio.to_thread(self.backend.run,program,payload,limit('ros.operation_seconds')))
        try:return await asyncio.shield(job)
        except asyncio.CancelledError:
            await asyncio.gather(job,return_exceptions=True)
            raise


    def settings(self, require_hand_eye=True):
        workspace = self.config.get('workspace', [[0.10,0.35],[-0.18,0.18],[0.015,0.30]])
        if (not isinstance(workspace,list) or len(workspace)!=3 or
            any(not isinstance(pair,list) or len(pair)!=2 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in pair)
                or pair[0]>=pair[1] for pair in workspace)):
            raise AgenticError('configuration','Invalid robot workspace')
        hand_eye=self.config.get('hand_eye')
        if not require_hand_eye:
            hand_eye=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        if (not isinstance(hand_eye,list) or len(hand_eye)!=4 or any(not isinstance(row,list) or len(row)!=4 or
                any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in row) for row in hand_eye)
                or hand_eye[3]!=[0,0,0,1]):
            raise AgenticError('calibration_required','Configure the measured hand_eye transform and its camera frame')
        axes=[row[:3] for row in hand_eye[:3]]
        if any(abs(sum(axes[i][k]*axes[j][k] for k in range(3))-(1 if i==j else 0))>1e-4 for i in range(3) for j in range(3)):
            raise AgenticError('calibration_required','hand_eye rotation must be orthonormal')
        determinant=(axes[0][0]*(axes[1][1]*axes[2][2]-axes[1][2]*axes[2][1])-
                     axes[0][1]*(axes[1][0]*axes[2][2]-axes[1][2]*axes[2][0])+
                     axes[0][2]*(axes[1][0]*axes[2][1]-axes[1][1]*axes[2][0]))
        if determinant<0.999:
            raise AgenticError('calibration_required','Invalid hand-eye rotation or translation')
        return {'workspace':workspace,'enforce_workspace':self.config.get('enforce_workspace',False), 'base_frame':self.config.get('base_frame','kinematics_base'),
                'hand_eye':hand_eye,'hand_eye_frame':self.config.get('hand_eye_frame','depth_camera_link'),
                'rgb_topic':self.backend.config.ros.get('rgb_topic','/depth_cam/rgb0/image_raw'),
                'image_info_topic':self.config.get('image_info_topic','/depth_cam/rgb0/camera_info'),
                'cloud_topic':self.config.get('cloud_topic','/depth_cam/depth0/points'),
                'state_service':self.config.get('state_service','/ros_robot_controller/bus_servo/get_state'),
                'fk_service':self.config.get('fk_service','/kinematics/set_joint_value_target'),
                'link_service':self.config.get('link_service','/kinematics/get_link'),
                'joint_range_service':self.config.get('joint_range_service','/kinematics/get_joint_range'),
                'command_topic':self.config.get('command_topic','/servo_controller'),
                'package_root':str(Path(__file__).resolve().parents[3])}

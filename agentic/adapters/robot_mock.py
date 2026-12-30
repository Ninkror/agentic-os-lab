"""Synthetic generic robot; no object detection or grasp workflow."""
import asyncio
from copy import deepcopy
import json
import math
from pathlib import Path
import struct
import time
import uuid
from agentic.adapters.robot_profile import profile,plan_semantics
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit
from agentic.adapters.control import resolve_base,resolve_arm,base_profile

class MockRobot:
    def resolve_params(self,method,params):
        return resolve_base(self.config,method,params) if method.startswith('base_') else resolve_arm(self.config,method,params)
    async def lidar_scan(self):
        bearings=[-math.pi+i*math.pi/180 for i in range(360)]
        return {'simulated':True,'frame_id':'mock_base','sensor_frame_id':'mock_lidar','acquired_at':time.time(),'age_s':0.,'range_min_m':.1,'range_max_m':10.,'bearings_rad':bearings,'ranges_m':[2.]*360,'points_m':[[2*math.cos(a),2*math.sin(a),.13] for a in bearings]}
    async def base_get_state(self,odometry=None):
        selected=self.resolve_params("base_get_state",{"odometry":odometry})["odometry"]
        x,y,yaw=getattr(self,'_base_pose',(0.,0.,0.));vx,vy,wz=getattr(self,'_base_velocity',(0.,0.,0.))
        return {'simulated':True,'odometry':selected,'frame_id':'mock_odom','child_frame_id':'mock_base','position_m':[x,y,0.],
                'yaw_rad':yaw,'velocity':{'vx_m_s':vx,'vy_m_s':vy,'wz_rad_s':wz},'acquired_at':time.time(),
                'age_s':0.,'odometry_source':'synthetic','physical_stop_verified':False,
                'watchdog_verified':False,'watchdog_timeout_s':0.,'position_feedback_verified':False,
                'heading_feedback_verified':False,'heading_source':'synthetic'}

    async def base_drive(self,duration_s,vx_m_s=0.,vy_m_s=0.,wz_rad_s=0.):
        from agentic.sdk.contracts import CONTRACTS
        self.resolve_params('base_drive',CONTRACTS['robot.base_drive'].inputs(dict(duration_s=duration_s,vx_m_s=vx_m_s,vy_m_s=vy_m_s,wz_rad_s=wz_rad_s)))
        event=asyncio.Event();self._base_event=event;start=time.monotonic()
        self._base_velocity=(vx_m_s,vy_m_s,wz_rad_s)
        try:
            from agentic.kernel.deadlines import bounded
            try:await bounded(event.wait(),duration_s)
            except asyncio.TimeoutError:pass
            else:raise AgenticError('base_cancelled','Synthetic base drive stopped')
            return {'simulated':True,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,
                    'elapsed_s':time.monotonic()-start,'frame_id':'mock_base'}
        finally:
            self._integrate_base(self._base_velocity,time.monotonic()-start)
            self._base_velocity=(0.,0.,0.)
            self._base_event=None

    def _integrate_base(self,velocity,dt):
        from agentic.adapters.base_motion import wrap
        x,y,yaw=getattr(self,'_base_pose',(0.,0.,0.));vx,vy,wz=velocity;next_yaw=yaw+wz*dt
        if abs(wz)>1e-9:
            x+=(vx*(math.sin(next_yaw)-math.sin(yaw))+vy*(math.cos(next_yaw)-math.cos(yaw)))/wz
            y+=(-vx*(math.cos(next_yaw)-math.cos(yaw))+vy*(math.sin(next_yaw)-math.sin(yaw)))/wz
        else:
            x+=(math.cos(yaw)*vx-math.sin(yaw)*vy)*dt;y+=(math.sin(yaw)*vx+math.cos(yaw)*vy)*dt
        self._base_pose=(x,y,wrap(next_yaw))

    async def base_move_by(self,dx_m=0.,dy_m=0.,max_speed_m_s=None,tolerance_m=None,timeout_s=None,reference=None,odometry=None):
        return await self._relative_base('move',dict(dx_m=dx_m,dy_m=dy_m,max_speed_m_s=max_speed_m_s,tolerance_m=tolerance_m,timeout_s=timeout_s,odometry=odometry,**({'reference':reference} if reference is not None else {})))

    async def frame_project_xy(self,points_m,source_frame,target_frame):
        from agentic.adapters.planar_frames import configured_projection
        value=configured_projection(self.config.ros if self.config else {},points_m,source_frame,target_frame)
        if value is None:
            data=await self.frame_transform_points(points_m,source_frame,target_frame)
            value=([p[:2] for p in data['points_m']],'tf')
        return {'simulated':True,'points_xy_m':value[0],'frame_id':target_frame,'source_frame':source_frame,'calibration_source':value[1]}

    async def base_rotate_by(self,angle_rad,max_angular_speed_rad_s=None,tolerance_rad=None,timeout_s=None,odometry=None):
        return await self._relative_base('rotate',dict(angle_rad=angle_rad,max_angular_speed_rad_s=max_angular_speed_rad_s,tolerance_rad=tolerance_rad,timeout_s=timeout_s,odometry=odometry))

    async def _relative_base(self,operation,params):
        from agentic.adapters.base_motion import RelativeMotion,open_loop_command
        from agentic.sdk.contracts import CONTRACTS
        params=CONTRACTS['robot.'+{'drive':'base_drive','move':'base_move_by','rotate':'base_rotate_by','stop':'base_stop'}[operation]].inputs({k:v for k,v in params.items() if v is not None})
        params=self.resolve_params('base_move_by' if operation=='move' else 'base_rotate_by',params)
        event=asyncio.Event();self._base_event=event;t=0.;stamp=time.time()
        def sample():
            x,y,yaw=getattr(self,'_base_pose',(0.,0.,0.));vx,vy,wz=getattr(self,'_base_velocity',(0.,0.,0.))
            return dict(x=x,y=y,yaw=yaw,vx=vx,vy=vy,wz=wz,stamp=stamp+t,frame_id='mock_odom',child_frame_id='mock_base')
        control=base_profile(self.config)['values']
        if params['odometry']=='none':return await self._open_loop_base(operation,params)
        motion=RelativeMotion(operation,params,sample(),0.,control=control,min_linear_speed=control['min_linear_speed_m_s'],min_angular_speed=control['min_angular_speed_rad_s'])
        try:
            while True:
                if event.is_set():raise AgenticError('base_cancelled','Synthetic relative motion stopped')
                s=sample();velocity,reached=motion.update(s,t)
                if reached:
                    return {'simulated':True,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,
                            'elapsed_s':t,'frame_id':'mock_base','heading_source':'synthetic','odometry':params['odometry'],'control_mode':'closed_loop','arrival_checked':True,'planned_duration_s':open_loop_command(operation,params)[1],
                            **({'odometry_source':'synthetic'} if operation=='move' else {}),**motion.result(s)}
                self._base_velocity=velocity;self._integrate_base(velocity,.05);t+=.05
                await asyncio.sleep(.001)
        finally:self._base_velocity=(0.,0.,0.);self._base_event=None

    async def _open_loop_base(self,operation,params):
        from agentic.adapters.base_motion import open_loop_command,open_loop_result
        velocity,duration=open_loop_command(operation,params);t=0.;event=asyncio.Event();self._base_event=event
        try:
            while t<duration:
                if event.is_set():raise AgenticError('base_cancelled','Synthetic open-loop motion cancelled')
                if t>=params['timeout_s']:raise AgenticError('base_timeout','Synthetic open-loop motion timed out')
                dt=min(.05,duration-t);self._base_velocity=velocity;self._integrate_base(velocity,dt);t+=dt
                await asyncio.sleep(.001)
            return {'simulated':True,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,'elapsed_s':t,'frame_id':'mock_base',**open_loop_result(operation,params,duration)}
        finally:self._base_velocity=(0.,0.,0.);self._base_event=None

    async def base_stop(self):
        event=getattr(self,'_base_event',None)
        if event is not None:event.set()
        return {'simulated':True,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,
                'elapsed_s':0.,'frame_id':'mock_base'}

    async def base_navigate_by(self,dx_m=0.,dy_m=0.,yaw_rad=0.,timeout_s=120.,mode="execute",goal_candidates=None):
        from agentic.adapters.navigation import target_pose,navigation_result,navigation_check_result
        initial=await self.base_get_state()
        candidates=goal_candidates or [dict(dx_m=dx_m,dy_m=dy_m,yaw_rad=yaw_rad)]
        targets=[target_pose(initial,p['dx_m'],p['dy_m'],p['yaw_rad']) for p in candidates]
        from agentic.adapters.navigation import path_clear,path_metrics
        ranked=[];checked=[]
        for i,candidate in enumerate(candidates):
            line=[(0.,0.),(candidate['dx_m'],candidate['dy_m'])]
            clear='keepout' not in candidate or path_clear(line,candidate['keepout'],0.)
            length,turn=path_metrics(line,0.,candidate['yaw_rad'])
            checked.append(dict(index=i,footprint_clear=True,path_found=clear,reason=None if clear else 'path_crosses_keepout',
                                path_length_m=length,turn_rad=turn,footprint_cost=0.,center_cost=0))
            if clear:ranked.append((not candidate.get('preferred'),length,turn,i))
        selected=min(ranked)[-1] if ranked else None
        if mode=='plan':
            return navigation_check_result(initial,targets,checked,selected,0.,simulated=True)
        if selected is None:raise AgenticError('navigation_goal_blocked','Synthetic route crosses keepout')
        if goal_candidates:dx_m,dy_m,yaw_rad=(candidates[selected][k] for k in ('dx_m','dy_m','yaw_rad'))
        target=targets[selected]
        start=time.monotonic()
        await self.base_move_by(dx_m=dx_m,dy_m=dy_m,timeout_s=timeout_s,odometry='fused')
        if yaw_rad:await self.base_rotate_by(angle_rad=yaw_rad,timeout_s=max(.001,timeout_s-(time.monotonic()-start)),odometry='fused')
        final=await self.base_get_state()
        return navigation_result(initial,target,final,time.monotonic()-start,simulated=True)

    def __init__(self,config=None):
        self.config=config;self.position=0.0;self.pulses={str(i):500 for i in (1,2,3,4,5,10)}

    async def get_status(self):return {'backend':'mock','simulated':True,'position_m':self.position}
    async def camera_capture(self):
        await asyncio.sleep(.01)
        return {'simulated':True,'frame':'synthetic','image_available':False}
    async def base_move_simulated(self,distance_m):
        await asyncio.sleep(.08);self.position+=distance_m
        return {'simulated':True,'position_m':self.position}
    async def get_model(self):
        return {'simulated':True,'base_frame':'mock_base','chassis_frame':'mock_base','base_control':base_profile(self.config),'joint_ids':[1,2,3,4,5],'gripper_id':10,
                'workspace_m':[[.1,.35],[-.18,.18],[.015,.30]],
                **profile(self.config.ros.get('robot',{}) if self.config else {})}
    async def joint_get_state(self):
        return {'simulated':True,'physical_pulses':dict(self.pulses),'acquired_at':time.time(),'unit':'pulse'}
    async def arm_forward_kinematics(self,pulses):
        if not {str(i) for i in range(1,6)}<=pulses.keys():raise AgenticError('arguments','FK needs arm joints 1 through 5')
        if any(type(v) is not int or not 0<=v<=1000 for v in pulses.values()):raise AgenticError('joint_limit','Invalid synthetic pulses')
        position=[.2+(pulses['1']-500)*.001,(pulses['2']-500)*.001,.15+(pulses['3']-500)*.001]
        pitch=76+(pulses['4']-500)*.24;r=math.radians(pitch)/2
        return {'simulated':True,'position_m':position,'orientation_xyzw':[0,math.sin(r),0,math.cos(r)],'frame_id':'mock_base'}
    async def arm_get_pose(self):return {**await self.arm_forward_kinematics(self.pulses),'physical_pulses':dict(self.pulses)}
    async def arm_inverse_kinematics(self,position_m,pitch_deg):
        model=await self.get_model();initial=dict(self.pulses);candidates=[];errors=[]
        if self.config and self.config.ros.get('robot',{}).get('enforce_workspace',False) and any(not b[0]<=v<=b[1] for v,b in zip(position_m,model['workspace_m'])):
            raise AgenticError('workspace','Synthetic endpoint outside configured workspace')
        angles=pitch_deg if isinstance(pitch_deg,list) else [pitch_deg]
        for angle in angles:
            pulses={'1':round(500+(position_m[0]-.2)/.001),'2':round(500+position_m[1]/.001),
                    '3':round(500+(position_m[2]-.15)/.001),'4':round(500+(angle-76)/.24),'5':self.pulses['5']}
            if any(not model['joint_pulse_limits'][k][0]<=v<=model['joint_pulse_limits'][k][1] for k,v in pulses.items()):continue
            pose=await self.arm_forward_kinematics(pulses)
            result={'simulated':True,'pulses':pulses,'initial_pulses':initial,'orientation_xyzw':pose['orientation_xyzw'],
                    'target_position_m':list(position_m),'predicted_position_m':pose['position_m'],'frame_id':'mock_base',
                    'pitch_deg':float(angle),'pitch_error_deg':0.,'collision_checked':False}
            candidates.append((sum(abs(v-initial[k]) for k,v in pulses.items()),len(candidates),result))
        if not candidates:raise AgenticError('ik_unreachable','No synthetic IK candidate within device joint ranges',{'pitch_candidates_deg':angles})
        return min(candidates,key=lambda row:row[:2])[2]
    async def check_targets(self,targets,expected=None):
        if expected and any(k not in self.pulses or abs(self.pulses[k]-v)>limit('arm.reference_pulse') for k,v in expected.items()):
            raise AgenticError('arm_state_changed','Synthetic reference changed')
        if not targets:raise AgenticError('arguments','Empty targets')
        for k,v in targets.items():
            bounds=(await self.get_model())['joint_pulse_limits'].get(k)
            if bounds is None or type(v) is not int or not bounds[0]<=v<=bounds[1]:
                raise AgenticError('joint_limit','Synthetic target exceeds limits')
    async def joint_set_pulses(self,pulses,duration_s=None,expected_pulses=None):
        duration_s=self.resolve_params('joint_set_pulses',{'duration_s':duration_s}).get('duration_s')
        from agentic.adapters.control import motion_duration,arm_duration_settings
        await self.check_targets(pulses,expected_pulses)
        timing=motion_duration(self.pulses,pulses,duration_s,arm_duration_settings(self.config))
        await asyncio.sleep(.08);self.pulses.update(pulses)
        return {'simulated':True,'physical_pulses':dict(self.pulses),'step':'joint_move','command_completed':True,'target_reached':True,**timing}
    async def joint_offset_pulse(self,joint_id,delta_pulse,duration_s=None):
        k=str(joint_id)
        return await self.joint_set_pulses({k:self.pulses[k]+delta_pulse},duration_s)
    async def gripper_get_state(self):
        model=await self.get_model();closed=model['gripper_closed_pulse'];opened=model['gripper_open_pulse']
        return {'simulated':True,'pulse':self.pulses['10'],'opening':max(0.,min(1.,(self.pulses['10']-closed)/(opened-closed))),
                'acquired_at':time.time()}
    async def gripper_set_opening(self,opening,duration_s=None,expected_pulses=None):
        duration_s=self.resolve_params('gripper_set_opening',{'duration_s':duration_s}).get('duration_s')
        model=await self.get_model();closed=model['gripper_closed_pulse'];opened=model['gripper_open_pulse']
        result=await self.joint_set_pulses({'10':round(closed+opening*(opened-closed))},duration_s,expected_pulses)
        return {**await self.gripper_get_state(),**{k:result[k] for k in ('physical_pulses','command_completed','target_reached','duration_s','duration_source','max_delta_pulse')}}
    async def arm_move_to(self,position_m,pitch_deg,duration_s=None):
        start=(await self.arm_get_pose())['position_m']
        solution=await self.arm_inverse_kinematics(position_m,pitch_deg)
        return await self.endpoint_move(solution,start,duration_s,'absolute')

    async def arm_move_by(self,dx_m=0.,dy_m=0.,dz_m=0.,duration_s=None,frame='base'):
        start=(await self.arm_get_pose())['position_m'];pitch=76+(self.pulses['4']-500)*.24
        target=[v+d for v,d in zip(start,(dx_m,dy_m,dz_m))]
        solution=await self.arm_inverse_kinematics(target,pitch)
        return await self.endpoint_move(solution,start,duration_s,'relative')

    async def endpoint_move(self,solution,start,duration_s,kind):
        duration_s=self.resolve_params('arm_move_to',{'duration_s':duration_s}).get('duration_s')
        result=await self.joint_set_pulses(solution['pulses'],duration_s,solution['initial_pulses'])
        return {**solution,**result,**plan_semantics(),'step':'arm_move_to','kind':kind,
                'start_position_m':start,'duration_s':result['duration_s'],
                'delta_m':[b-a for a,b in zip(start,solution['target_position_m'])],
                'gripper_preserved':True,'collision_checked':False}

    async def camera_capture_point_cloud(self,frame='sensor'):
        if self.config is None:raise AgenticError('configuration','Synthetic artifact capture needs a deployment root')
        artifact=uuid.uuid4().hex;directory=self.config.root/'var/data/point_clouds'/artifact
        if not directory.resolve().is_relative_to(self.config.root):raise AgenticError('artifact_path','Cloud path escapes root')
        directory.mkdir(parents=True);points=directory/'points.bin';metadata=directory/'metadata.json'
        # Synthetic sensor scene, not SDK object detection. Recognition happens in the App.
        scene=[(.20,0.,(255,0,0)),(.24,.06,(0,255,0)),(.26,-.06,(0,0,255)),(.28,.10,(255,255,0))]
        data=bytearray()
        for x,y,rgb in scene:
            for i in range(12):
                for j in range(12):
                    for k in range(2):data+=struct.pack('<fffBBB',x+(i-5.5)*.0012,y+(j-5.5)*.0012,.05+k*.0012,*rgb)
        points.write_bytes(data)
        result={'simulated':True,'artifact_id':artifact,'points_path':str(points),'metadata_path':str(metadata),
                'format':'xyzrgb_f32_u8_le','point_count':len(data)//15,'frame_id':'mock_base' if frame=='base' else 'mock_camera',
                'acquired_at':time.time(),'physical_pulses':dict(self.pulses)}
        metadata.write_text(json.dumps(result),encoding='utf-8')
        return result
    async def frame_transform_points(self,points_m,source_frame,target_frame):
        if source_frame!=target_frame and not {source_frame,target_frame}<={'mock_base','mock_camera'}:
            raise AgenticError('transform_unavailable','Synthetic transform not configured')
        return {'simulated':True,'points_m':deepcopy(points_m),'frame_id':target_frame}

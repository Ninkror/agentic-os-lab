"""Base adapter: bounded commands, out-of-band stop and cancellation draining."""
import asyncio
import math
import os
from pathlib import Path
import threading
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit
from agentic.adapters.control import base_profile,resolve_base,DEFAULT_ODOMETRY


class BaseControl:
    def __init__(self, backend):
        self.backend = backend
        self.active = None
        self.cancel = None
        self.stopping = False

    def resolve_params(self,method,params):return resolve_base(self.backend.config,method,params)

    def settings(self,odometry=None):
        cfg = self.backend.config.ros.get('base', {})
        if not isinstance(cfg, dict) or type(cfg.get('enabled', False)) is not bool:
            raise AgenticError('configuration', 'ros.base.enabled must be boolean')
        values = {'enabled': cfg.get('enabled', False),
                  'cmd_vel_topic': cfg.get('cmd_vel_topic', '/controller/cmd_vel'),
                  'odom_topic': cfg.get('odom_topic', '/odom'),
                  'controller_node': cfg.get('controller_node', '/odom_publisher'),
                  'base_frame': cfg.get('base_frame', 'base_footprint'),
                  'odometry_source': cfg.get('odometry_source', 'unknown')}
        robot=getattr(self.backend.config,'robot',{})
        mode=odometry or robot.get('base_control',{}).get('default_odometry',DEFAULT_ODOMETRY)
        topics=cfg.get('odometry_topics',{})
        if mode!='none':
            if not isinstance(topics,dict):raise AgenticError('configuration','ros.base.odometry_topics must be an object')
            legacy=cfg.get('odom_topic') if cfg.get('odometry_source')=='laser_odometry' else None
            values['odom_topic']=topics.get(mode,('/odom' if mode=='fused' else legacy or '/odom_rf2o'))
        values['odometry']=mode
        values['odometry_source']={'none':'none','fused':'fused_integrated','lidar':'laser_odometry'}[mode]
        values['heading_source']={'none':'none','fused':'imu_fused','lidar':'laser_odometry'}[mode]
        for key in ('cmd_vel_topic','controller_node','base_frame')+(() if mode=='none' else ('odom_topic',)):
            value=values[key]
            if not isinstance(value,str) or not value or len(value)>256 or (key!='base_frame' and not value.startswith('/')):
                raise AgenticError('configuration','Invalid ROS base setting '+key)
        values.update(base_profile(self.backend.config)['values'])
        return values

    async def invoke(self, operation, cancel_event=None, **params):
        payload = {**self.settings(params.get('odometry','none') if operation in ('drive','stop') else params.get('odometry')), **params, 'operation': operation,'parent_pid':os.getpid(),
                   'package_root':str(Path(__file__).resolve().parents[3])}
        if operation=='navigate':
            cfg=self.backend.config.ros.get('navigation',{})
            driver=cfg.get('driver','nav2')
            if driver not in ('orbit','nav2'):raise AgenticError('configuration','Unknown ros.navigation.driver')
            action=cfg.get('action','/orbit_navigation/navigate' if driver=='orbit' else '/local_navigation/navigate_to_pose')
            if not isinstance(action,str) or not action.startswith('/'):
                raise AgenticError('configuration','ros.navigation.action must be an absolute ROS action name')
            frame=cfg.get('frame','odom')
            if not isinstance(frame,str) or not frame:raise AgenticError('configuration','ros.navigation.frame must name the machine navigation frame')
            payload.update(navigation_driver=driver,navigation_action=action,navigation_frame=frame)
        program = Path(__file__).with_name('navigation_worker.py' if operation=='navigate' else 'base_worker.py').read_text()
        event=cancel_event or threading.Event()
        from agentic.sdk.contracts import CONTRACTS
        timeout=CONTRACTS['robot.'+{'drive':'base_drive','move':'base_move_by','rotate':'base_rotate_by','navigate':'base_navigate_by','stop':'base_stop'}[operation]].timeout(params) if operation in ('drive','move','rotate','navigate','stop') else limit('ros.operation_seconds')
        job=asyncio.create_task(asyncio.to_thread(self.backend.run, program, payload, timeout, cancel_event=event))
        try:return await asyncio.shield(job)
        except asyncio.CancelledError:
            event.set()
            await asyncio.gather(job,return_exceptions=True)
            raise

    async def base_get_state(self,odometry=None):
        return await self.invoke('state',**self.resolve_params('base_get_state',{'odometry':odometry}))

    async def base_drive(self, duration_s, vx_m_s=0., vy_m_s=0., wz_rad_s=0.):
        return await self.motion('drive',dict(duration_s=duration_s,vx_m_s=vx_m_s,vy_m_s=vy_m_s,wz_rad_s=wz_rad_s))

    async def base_move_by(self,dx_m=0.,dy_m=0.,max_speed_m_s=None,tolerance_m=None,timeout_s=None,reference=None,odometry=None):
        return await self.motion('move',dict(dx_m=dx_m,dy_m=dy_m,max_speed_m_s=max_speed_m_s,tolerance_m=tolerance_m,timeout_s=timeout_s,odometry=odometry,**({'reference':reference} if reference is not None else {})))

    async def base_rotate_by(self,angle_rad,max_angular_speed_rad_s=None,tolerance_rad=None,timeout_s=None,odometry=None):
        return await self.motion('rotate',dict(angle_rad=angle_rad,max_angular_speed_rad_s=max_angular_speed_rad_s,tolerance_rad=tolerance_rad,timeout_s=timeout_s,odometry=odometry))

    async def base_navigate_by(self,dx_m=0.,dy_m=0.,yaw_rad=0.,timeout_s=120.,mode='execute',goal_candidates=None):
        return await self.motion('navigate',dict(dx_m=dx_m,dy_m=dy_m,yaw_rad=yaw_rad,timeout_s=timeout_s,mode=mode,goal_candidates=goal_candidates))

    async def motion(self,operation,params):
        from agentic.sdk.contracts import CONTRACTS
        method='base_'+{'move':'move_by','rotate':'rotate_by','drive':'drive','navigate':'navigate_by'}[operation]
        params = CONTRACTS['robot.'+method].inputs({k:v for k,v in params.items() if v is not None})
        params=self.resolve_params(method,params)
        if operation=='navigate':params['odometry']='fused'  # Navigation uses the machine odom->base TF.
        settings=self.settings(params.get('odometry','none'))
        if not settings['enabled'] and not (operation=='navigate' and params.get('mode')=='plan'):
            raise AgenticError('base_disabled', 'Set ros.base.enabled=true to enable base commands', {'command_may_have_been_sent': False})
        if self.stopping or self.active is not None:
            raise AgenticError('base_busy', 'Base adapter is stopping or already driving', {'command_may_have_been_sent': False})
        event = threading.Event()
        job = asyncio.create_task(self.invoke(operation, cancel_event=event, **params))
        self.active, self.cancel = job, event
        try:
            return await asyncio.shield(job)
        except asyncio.CancelledError:
            event.set()
            await asyncio.gather(job, return_exceptions=True)
            raise
        finally:
            self.active, self.cancel = None, None

    async def base_stop(self):
        if self.stopping:
            raise AgenticError('base_busy', 'Base stop is already in progress', {'command_may_have_been_sent': False})
        self.stopping = True
        try:
            if self.cancel is not None:
                self.cancel.set()
                await asyncio.gather(self.active, return_exceptions=True)
            # Also send zero when idle; never infer a physical stop from odometry.
            return await self.invoke('stop')
        finally:
            self.stopping = False

"""Feedback-based planar control math; no ROS, device I/O or business workflow."""
import math
from agentic.adapters.control import BASE_DEFAULTS
from agentic.sdk.errors import AgenticError

POSITION_SOURCES={'wheel_encoder','laser_localization','laser_odometry','visual_odometry','fused_measured'}
HEADING_SOURCES={'imu','imu_fusion','wheel_encoder','localization','laser_odometry','fused_measured'}


def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))


def check_reference(reference,sample,now):
    if reference is None:return
    valid=(reference['frame_id']==sample['frame_id'] and
           -.5<=now-reference['acquired_at']<=120 and now<reference['expires_at']<=reference['acquired_at']+120 and
           math.hypot(sample['x']-reference['position_m'][0],sample['y']-reference['position_m'][1])<=reference['position_tolerance_m'] and
           abs(wrap(sample['yaw']-reference['yaw_rad']))<=reference['yaw_tolerance_rad'])
    if not valid:raise AgenticError('base_reference_changed','Observation reference expired or base pose changed; observe again',{'command_may_have_been_sent':False})


def require_feedback(config,operation):
    heading=config.get('heading_feedback_verified',False) and config.get('heading_source') in HEADING_SOURCES
    position=config.get('position_feedback_verified',False) and config.get('odometry_source') in POSITION_SOURCES
    if not heading or (operation=='move' and not position):
        raise AgenticError('base_feedback_unverified','Closed-loop motion requires explicitly verified measured feedback; command-integrated translation is not accepted',
                           {'command_may_have_been_sent':False,'position_feedback_verified':bool(position),'heading_feedback_verified':bool(heading)})


class RelativeMotion:
    """One odometry target and a proportional velocity loop, no secondary gate."""
    def __init__(self,operation,params,sample,now,*,min_linear_speed=0.,min_angular_speed=0.,control=None):
        self.operation=operation;self.control={**BASE_DEFAULTS,**(control or {})};self.params=dict(params);
        defaults={'max_speed_m_s':'default_linear_speed_m_s','max_angular_speed_rad_s':'default_angular_speed_rad_s','tolerance_m':'default_position_tolerance_m','tolerance_rad':'default_angular_tolerance_rad','timeout_s':'move_timeout_s' if operation=='move' else 'rotate_timeout_s'}
        for name,key in defaults.items():
            if self.params.get(name) is None:self.params[name]=self.control[key]
        self.initial=dict(sample);self.last=dict(sample)
        self.start=now;self.command=(0.,0.,0.);self.travel=0.;self.braking=False
        self.min_linear_speed=min_linear_speed;self.min_angular_speed=min_angular_speed
        c=math.cos(sample['yaw']);s=math.sin(sample['yaw'])
        self.target=(sample['x']+c*params.get('dx_m',0)-s*params.get('dy_m',0),sample['y']+s*params.get('dx_m',0)+c*params.get('dy_m',0))

    def update(self,sample,now):
        p=self.params
        if now-self.start>=p['timeout_s']:raise AgenticError('base_timeout','Base movement timed out',{'constraint_id':'operation.timeout_s','observed':now-self.start,'effective_value':p['timeout_s'],'value_source':'SDK timeout_s','unit':'seconds'})
        if sample['frame_id']!=self.initial['frame_id'] or sample['child_frame_id']!=self.initial['child_frame_id']:
            raise AgenticError('base_frame','Odometry frame changed')
        self.travel+=wrap(sample['yaw']-self.last['yaw']);self.last=dict(sample)
        ex=self.target[0]-sample['x'];ey=self.target[1]-sample['y'];distance=math.hypot(ex,ey)
        angle=(p['angle_rad']-self.travel) if self.operation=='rotate' else wrap(self.initial['yaw']-sample['yaw'])
        reached=distance<=p['tolerance_m'] if self.operation=='move' else abs(angle)<=p['tolerance_rad']
        if reached:
            self.braking=True;self.command=(0.,0.,0.);return self.command,True
        if self.operation=='move':
            speed=min(p['max_speed_m_s'],max(self.min_linear_speed,distance*self.control['position_gain']))
            c=math.cos(sample['yaw']);s=math.sin(sample['yaw'])
            vx=(c*ex+s*ey)/distance*speed;vy=(-s*ex+c*ey)/distance*speed
            cap=self.control['heading_max_speed_rad_s']
            if self.control['max_angular_speed_rad_s']:cap=min(cap,self.control['max_angular_speed_rad_s'])
            omega=max(-cap,min(cap,angle*self.control['heading_gain'])) if abs(angle)>self.control['heading_tolerance_rad'] else 0.
        else:
            vx=vy=0.;omega=math.copysign(min(p['max_angular_speed_rad_s'],max(self.min_angular_speed,abs(angle)*self.control['rotation_gain'])),angle)
        self.command=(vx,vy,omega);return self.command,False

    def diagnostics(self,sample,now):
        return {'operation':self.operation,'elapsed_s':now-self.start,'initial_position_m':[self.initial['x'],self.initial['y']],
                'target_position_m':list(self.target),'last_position_m':[sample['x'],sample['y']],
                'position_error_m':math.hypot(self.target[0]-sample['x'],self.target[1]-sample['y']),
                'last_requested_velocity':list(self.command),'feedback_age_s':sample.get('age_s')}

    def result(self,sample):
        common={'target_reached':True,'feedback_stop_confirmed':False,'feedback_frame_id':sample['frame_id'],
                'initial_yaw_rad':self.initial['yaw'],'final_yaw_rad':sample['yaw']}
        if self.operation=='rotate':return {**common,'requested_angle_rad':self.params['angle_rad'],'rotated_angle_rad':self.travel,'angle_error_rad':self.params['angle_rad']-self.travel}
        return {**common,'initial_position_m':[self.initial['x'],self.initial['y'],0.],'target_position_m':[*self.target,0.],
                'final_position_m':[sample['x'],sample['y'],0.],'position_error_m':math.hypot(self.target[0]-sample['x'],self.target[1]-sample['y']),
                'yaw_error_rad':wrap(self.initial['yaw']-sample['yaw'])}


def open_loop_command(operation,params):
    """Nominal velocity/time conversion, independent of any feedback source."""
    if operation=='move':
        dx,dy=params.get('dx_m',0.),params.get('dy_m',0.);distance=math.hypot(dx,dy)
        speed=params['max_speed_m_s']
        return ((dx/distance*speed,dy/distance*speed,0.) if distance else (0.,0.,0.)),distance/speed
    angle=params['angle_rad'];speed=params['max_angular_speed_rad_s']
    return (0.,0.,math.copysign(speed,angle) if angle else 0.),abs(angle)/speed


def open_loop_result(operation,params,duration):
    result={'odometry':'none','control_mode':'open_loop','arrival_checked':False,'target_reached':None,
            'feedback_stop_confirmed':False,'feedback_frame_id':None,'heading_source':'none',
            'planned_duration_s':duration,'initial_yaw_rad':None,'final_yaw_rad':None}
    if operation=='move':result.update(initial_position_m=None,target_position_m=None,final_position_m=None,position_error_m=None,yaw_error_rad=None,odometry_source='none')
    else:result.update(requested_angle_rad=params['angle_rad'],rotated_angle_rad=None,angle_error_rad=None)
    return result

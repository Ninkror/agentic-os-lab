"""Adapter-owned defaults and optional operating policies; no ROS/node changes."""
from copy import deepcopy
import math
from agentic.sdk.errors import AgenticError

BASE_DEFAULTS={
 'default_linear_speed_m_s':.1,'default_angular_speed_rad_s':.3,
 'default_position_tolerance_m':.02,'default_angular_tolerance_rad':.03,
 'move_timeout_s':30.,'rotate_timeout_s':15.,
 'min_linear_speed_m_s':0.,'min_angular_speed_rad_s':0.,
 'position_gain':1.,'rotation_gain':1.,'heading_gain':1.,
 'heading_tolerance_rad':.03,'heading_max_speed_rad_s':.3,
 'max_linear_speed_m_s':0.,'max_angular_speed_rad_s':0.,'max_move_m':0.,
}
ODOMETRY_MODES=('none','fused','lidar')
DEFAULT_ODOMETRY='fused'

ARM_DEFAULTS={'default_duration_s':3.,'gripper_duration_s':.8}
ARM_DURATION_DEFAULTS={'adaptive_duration':True,'arm_pulse_per_s':250.,'arm_min_duration_s':.5,
                       'gripper_pulse_per_s':625.,'gripper_min_duration_s':.25}

def arm_duration_settings(config=None):
 robot=getattr(config,'robot',{}) if not isinstance(config,dict) else config.get('robot',{})
 raw=robot.get('arm_control',{});values={k:raw.get(k,v) for k,v in ARM_DURATION_DEFAULTS.items()}
 if type(values['adaptive_duration']) is not bool:raise AgenticError('configuration','robot.arm_control.adaptive_duration must be boolean')
 for name,value in values.items():
  if name!='adaptive_duration' and (type(value) not in (int,float) or not math.isfinite(value) or value<=0):
   raise AgenticError('configuration','Invalid robot.arm_control.'+name)
 return values

def motion_duration(current,targets,explicit=None,settings=None):
 """Use the slowest requested joint's travel time; explicit seconds take precedence."""
 values={**ARM_DURATION_DEFAULTS,**(settings or {})}
 if explicit is not None:
  if type(explicit) not in (int,float) or not math.isfinite(explicit) or explicit<=0:raise AgenticError('arguments','duration_s must be positive finite seconds')
  return {'duration_s':float(explicit),'duration_source':'explicit','max_delta_pulse':None}
 durations=[];deltas=[]
 for joint,target in targets.items():
  delta=abs(target-current[joint]);deltas.append(delta)
  prefix='gripper' if str(joint)=='10' else 'arm'
  durations.append(max(values[prefix+'_min_duration_s'],delta/values[prefix+'_pulse_per_s']))
 return {'duration_s':max(durations),'duration_source':'joint_travel','max_delta_pulse':max(deltas)}
# Registry views refer to these definitions; only adapters enforce them.
PARAMETERS={
 'servo.duration_seconds':(65.535,'seconds','adapters.ros.robot_worker',None),
 'arm.reference_pulse':(15,'pulse','adapters.ros.robot_worker','robot.arm_control.reference_pulse'),
 'arm.settle_seconds':(3,'seconds','adapters.ros.robot_worker','robot.arm_control.settle_timeout_s'),
 'arm.target_pulse':(18,'pulse','adapters.ros.robot_worker','robot.arm_control.target_pulse'),
 'arm.ik_position_m':(.003,'metres','adapters.ros.kinematics','robot.arm_control.ik_position_m'),
 'arm.ik_orientation_deg':(3,'degrees','adapters.ros.kinematics','robot.arm_control.ik_orientation_deg'),
 'ros.discovery_seconds':(3,'seconds','adapters.ros','robot.feedback.discovery_timeout_s'),
 'ros.response_seconds':(3,'seconds','adapters.ros','robot.feedback.response_timeout_s'),
 'ros.operation_seconds':(60,'seconds','adapters.ros','robot.feedback.operation_timeout_s'),
 'sensor.max_age_seconds':(2,'seconds','adapters.ros','robot.feedback.max_age_s'),
 'sensor.capture_seconds':(8,'seconds','adapters.ros','robot.feedback.capture_timeout_s'),
}

def base_profile(config=None):
 config=config or {};robot=getattr(config,'robot',{}) if not isinstance(config,dict) else config.get('robot',{})
 raw=robot.get('base_control',{});values=dict(BASE_DEFAULTS);sources={k:'adapter_default' for k in values}
 # Old deployments remain readable; new configuration writes the adapter section.
 legacy=(getattr(config,'ros',{}) if not isinstance(config,dict) else config.get('ros',{})).get('base',{})
 for key in ('min_linear_speed_m_s','min_angular_speed_rad_s','max_move_m','max_linear_speed_m_s','max_angular_speed_rad_s'):
  if key in legacy:values[key]=legacy[key];sources[key]='ros.base.'+key
 for key in values:
  if key in raw:values[key]=raw[key];sources[key]='robot.base_control.'+key
 for key,value in values.items():
  zero=key.startswith(('min_','max_')) or key=='heading_tolerance_rad'
  if type(value) not in (int,float) or not math.isfinite(value) or value<0 or (not zero and value==0):
   raise AgenticError('configuration','Invalid base control parameter: '+key,{'source':sources[key],'observed':value})
 return {'values':values,'sources':sources,'default_odometry':raw.get('default_odometry',DEFAULT_ODOMETRY),'default_odometry_source':('robot.base_control.default_odometry' if 'default_odometry' in raw else 'adapter_default')}

def resolve_base(config,method,params):
 p=dict(params);profile=base_profile(config);v=profile['values']
 raw=config if isinstance(config,dict) else {'robot':getattr(config,'robot',{}),'ros':getattr(config,'ros',{})}
 if method in ('base_move_by','base_rotate_by','base_get_state'):
  selected=raw.get('robot',{}).get('base_control',{}).get('default_odometry',DEFAULT_ODOMETRY)
  if method=='base_get_state' and selected=='none':selected=DEFAULT_ODOMETRY
  if p.get('odometry') is None:p['odometry']=selected
  if p['odometry'] not in ODOMETRY_MODES or (method=='base_get_state' and p['odometry']=='none'):
   raise AgenticError('arguments','Select odometry none, fused or lidar; state queries require fused or lidar')
 fields={'base_move_by':{'max_speed_m_s':'default_linear_speed_m_s','tolerance_m':'default_position_tolerance_m','timeout_s':'move_timeout_s'},
         'base_rotate_by':{'max_angular_speed_rad_s':'default_angular_speed_rad_s','tolerance_rad':'default_angular_tolerance_rad','timeout_s':'rotate_timeout_s'}}
 for key,setting in fields.get(method,{}).items():
  if p.get(key) is None:p[key]=v[setting]
 if method in ('base_move_by','base_rotate_by') and p['odometry']=='none' and params.get('timeout_s') is None:
  duration=(math.hypot(p.get('dx_m',0),p.get('dy_m',0))/p['max_speed_m_s'] if method=='base_move_by' else abs(p['angle_rad'])/p['max_angular_speed_rad_s'])
  from agentic.limits import value as limit
  p['timeout_s']=max(p['timeout_s'],duration+limit('ros.discovery_seconds')+limit('runtime.cleanup_seconds'))
 if method=='base_drive':linear=math.hypot(p.get('vx_m_s',0),p.get('vy_m_s',0));angular=abs(p.get('wz_rad_s',0))
 else:linear=p.get('max_speed_m_s',0);angular=p.get('max_angular_speed_rad_s',0)
 checks={'max_linear_speed_m_s':linear,'max_angular_speed_rad_s':angular,'max_move_m':math.hypot(p.get('dx_m',0),p.get('dy_m',0))}
 for key,observed in checks.items():
  if v[key] and observed>v[key]:raise AgenticError('operating_policy','Requested command exceeds configured adapter policy',
   {'constraint_id':'robot.base_control.'+key,'observed':observed,'effective_value':v[key],'value_source':profile['sources'][key],'command_may_have_been_sent':False})
 return p

def resolve_arm(config,method,params):
 p=dict(params);robot=getattr(config,'robot',{}) if config else {};v=robot.get('arm_control',{})
 if method in ('arm_move_to','arm_move_by','joint_set_pulses','joint_offset_pulse','gripper_set_opening') and p.get('duration_s') is None:
  if arm_duration_settings(config)['adaptive_duration']:p.pop('duration_s',None)
  else:
   key='gripper_duration_s' if method=='gripper_set_opening' else 'default_duration_s';p['duration_s']=v.get(key,ARM_DEFAULTS[key])
   if type(p['duration_s']) not in (int,float) or not math.isfinite(p['duration_s']) or p['duration_s']<=0:raise AgenticError('configuration','Invalid robot.arm_control.'+key)
 return p

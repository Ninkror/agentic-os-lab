"""Authoritative built-in SDK input/output contracts, independent of backends."""
from copy import deepcopy
from dataclasses import dataclass
import math
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit
from agentic.sdk.schema import validate, json_copy



def identifier(value):
    return isinstance(value,str) and len(value)==32 and all(c in '0123456789abcdef' for c in value)


def obj(properties=None, required=(), *, extra=False):
    return {'type':'object','properties':properties or {},'required':list(required),'additionalProperties':extra}


def num(minimum=None,maximum=None,**meta):
    return {'type':'number',**({'minimum':minimum} if minimum is not None else {}),
            **({'maximum':maximum} if maximum is not None else {}),**meta}


TEXT={'type':'string'}
BOOL={'type':'boolean'}
TOKEN={**TEXT,'pattern':'^[0-9a-f]{32}$'}
VEC3={'type':'array','items':num(),'minItems':3,'maxItems':3,'description':'XYZ in metres, in frame_id'}
PULSES=obj({str(i):{'type':'integer',} for i in (1,2,3,4,5,10)})
FEEDBACK={**PULSES,'required':[str(i) for i in (1,2,3,4,5,10)]}
EMPTY=obj()
SIM={'simulated':BOOL}
DURATION_RESULT={'duration_s':num(exclusiveMinimum=0),'duration_source':{**TEXT,'enum':['explicit','joint_travel']},
                 'max_delta_pulse':{'oneOf':[num(0),{'type':'null'}]}}
MOTION={**SIM,**DURATION_RESULT,'command_completed':BOOL,'physical_pulses':FEEDBACK,'step':TEXT,'target_reached':BOOL}
ARM_MOVE={**MOTION,'start_position_m':VEC3,'target_position_m':VEC3,'delta_m':VEC3,'frame_id':TEXT,
          'duration_s':num(exclusiveMinimum=0),'gripper_preserved':BOOL,'collision_checked':BOOL,
          'execution_mode':{'const':'target_duration'},'interpolation':{'const':'controller'},
          'checked_constraints':obj({k:BOOL for k in ('joint_limits','endpoint_workspace','kinematics','path','collision','velocity','acceleration')},
                                    ('joint_limits','endpoint_workspace','kinematics','path','collision','velocity','acceleration')),
          'predicted_position_m':VEC3,'orientation_error_deg':num(0),'position_tolerance_m':num(),
          'orientation_tolerance_deg':num(),'initial_pulses':FEEDBACK,'pulses':PULSES,'kind':TEXT,'pitch_deg':num(),'pitch_error_deg':num(0),'orientation_xyzw':{'type':'array','items':num(),'minItems':4,'maxItems':4}}
ARM_MOVE_SCHEMA=obj(ARM_MOVE,('simulated','command_completed','physical_pulses','step','target_reached','start_position_m',
    'target_position_m','delta_m','frame_id','duration_s','gripper_preserved','collision_checked','execution_mode','interpolation','checked_constraints'))


@dataclass(frozen=True)
class Contract:
    name:str
    description:str
    input_schema:dict
    output_schema:dict
    effect:str='read'
    read_only_when:dict | None=None
    errors:tuple=('arguments','unknown_capability','timeout','cancelled','result_contract')

    @property
    def sdk_method(self):return 'sdk.'+self.name

    def inputs(self,params):
        result=validate(json_copy(params,code='arguments'),self.input_schema,defaults=True,path=self.name+'.input')
        if self.name=='robot.arm_move_by' and not 0<math.hypot(*(result[k] for k in ('dx_m','dy_m','dz_m'))):
            raise AgenticError('arguments','Relative displacement must be nonzero')
        if self.name in ('robot.joint_set_pulses','robot.arm_forward_kinematics') and not result['pulses']:
            raise AgenticError('arguments','At least one joint pulse is required')
        if self.name=='robot.joint_offset_pulse' and not result['delta_pulse']:
            raise AgenticError('arguments','Pulse increment must be nonzero')
        if self.name=='robot.base_navigate_by' and result.get('goal_candidates'):
            items=result['goal_candidates']
            disc=items[0].get('keepout')
            if any(c.get('keepout')!=disc for c in items) or (disc and disc[2]<0):
                raise AgenticError('arguments','All alternatives must share the same keepout disc with nonnegative radius')
            if sum(c.get('preferred',False) for c in items)>1:
                raise AgenticError('arguments','Only one preview can be preferred')
        if self.name=='robot.base_drive':
            if not any(result[k] for k in ('vx_m_s','vy_m_s','wz_rad_s')):
                raise AgenticError('arguments','Use base_stop for zero velocity')
        return result

    def output(self,value):
        result=validate(json_copy(value),self.output_schema,code='result_contract',path=self.name+'.output')
        if self.name in ('robot.base_move_by','robot.base_rotate_by'):
            if result['odometry']=='none':
                if result['target_reached'] is not None or result['arrival_checked'] or result['control_mode']!='open_loop':
                    raise AgenticError('result_contract','Open-loop completion cannot claim measured arrival')
            elif not result['arrival_checked'] or result['target_reached'] is not True or result['control_mode']!='closed_loop':
                raise AgenticError('result_contract','Feedback motion must report observed arrival')
            measured=('initial_position_m','target_position_m','final_position_m','position_error_m','initial_yaw_rad','final_yaw_rad','yaw_error_rad') if self.name=='robot.base_move_by' else ('initial_yaw_rad','final_yaw_rad','rotated_angle_rad','angle_error_rad')
            if any((result[key] is None)!=(result['odometry']=='none') for key in measured):
                raise AgenticError('result_contract','Measured fields must be null without odometry and present with feedback')
        if self.name=='robot.lidar_scan':
            if not len(result['bearings_rad'])==len(result['ranges_m'])==len(result['points_m']) or result['range_max_m']<=result['range_min_m']:
                raise AgenticError('result_contract','Invalid range scan dimensions or limits')
            if any((r is None)!=(p is None) for r,p in zip(result['ranges_m'],result['points_m'])):
                raise AgenticError('result_contract','Unknown range must have unknown point')
        return result

    def timeout(self,params):
        if params.get('timeout_s') is not None:return params['timeout_s']
        if self.name in ('robot.base_move_by','robot.base_rotate_by'):return None
        if self.name=='system.sleep':return params['seconds']+limit('runtime.cleanup_seconds')
        if self.name=='llm.chat':return limit('model.request_seconds')
        if self.name=='robot.base_drive':return params['duration_s']+limit('ros.discovery_seconds')+limit('runtime.cleanup_seconds')
        configured=limit('runtime.operation_seconds')
        if configured:return configured
        if self.name.startswith('robot.'):
            return max(limit('ros.operation_seconds'),(params.get('duration_s') or 0)+limit('ros.discovery_seconds')+limit('ros.response_seconds'))
        return None

    def describe(self):
        return deepcopy({'contract_version':18,'sdk_method':self.sdk_method,'input_schema':self.input_schema,
                         'output_schema':self.output_schema,'effect':self.effect,'default_timeout_s':(None if self.name in ('robot.base_drive','system.sleep') else self.timeout({k:v['default'] for k,v in self.input_schema.get('properties',{}).items() if 'default' in v})),
                         'timeout_policy':'resolved_limits_or_explicit_operation_deadline','read_only_when':self.read_only_when,
                         'errors':sorted(set(self.errors)|{'arguments','unknown_capability','timeout','cancelled','result_contract','backend_error'})})


CONTRACTS={}


def define(name,description,inputs,outputs,**options):
    CONTRACTS[name]=Contract(name,description,inputs,outputs,**options)


def robot_variants(properties,common,real_required=(),real_only=()):
    return {'oneOf':[obj({**properties,'simulated':{'const':False}},tuple(common)+tuple(real_required)),
                     obj({**{k:v for k,v in properties.items() if k not in real_only},'simulated':{'const':True}},common)]}


define('system.info','Read Kernel host OS, architecture and Python version',EMPTY,
       obj({'platform':TEXT,'machine':TEXT,'python':TEXT},('platform','machine','python')))
define('system.sleep','Wait using a monotonic clock; not hard real-time',obj({'seconds':num(0,3600)},('seconds',)),
       obj({'requested_seconds':num(0,3600),'elapsed_seconds':num(0),'clock':{'const':'monotonic'}},
           ('requested_seconds','elapsed_seconds','clock')),effect='wait')
define('llm.chat','Generate text with the configured model; no implicit file or image access',
       obj({'messages':{'type':'array','minItems':1,'items':obj(
           {'role':{**TEXT,'enum':['system','user','assistant']},'content':TEXT},('role','content'))}},('messages',)),
       obj({'content':TEXT,'model':TEXT,'usage':obj(extra=True),'finish_reason':{'oneOf':[TEXT,{'type':'null'}]}},
           ('content','model','usage','finish_reason')),effect='model')
define('robot.get_status','Discover ROS nodes or read synthetic robot state; not a hardware health guarantee',EMPTY,
       {'oneOf':[obj({'backend':{'const':'ros'},**SIM,'read_only':{'const':True},'nodes':{'type':'array','items':{'type':'array','items':TEXT,'minItems':2,'maxItems':2}},
                    'discovery_seconds':num(0)},('backend','simulated','read_only','nodes','discovery_seconds')),
                 obj({'backend':{'const':'mock'},**SIM,'position_m':num()},('backend','simulated','position_m'))]})
define('robot.camera_capture','Capture a fresh image artifact; synthetic backend does not produce an image',EMPTY,
       {'oneOf':[obj({**SIM,'image_available':{'const':True},'artifact_id':TOKEN,'image_path':TEXT,'metadata_path':TEXT,
                     'width':{'type':'integer','minimum':1},'height':{'type':'integer','minimum':1},'frame_id':TEXT,'topic':TEXT,
                     'acquired_at':num(),'requested_at':num(),'received_age_s':num(),'encoding':{'const':'jpeg'}},
                    ('simulated','image_available','artifact_id','image_path','metadata_path','width','height','frame_id','topic','acquired_at','requested_at','received_age_s','encoding')),
                 obj({'simulated':{'const':True},'image_available':{'const':False},'frame':TEXT},('simulated','image_available','frame'))]},effect='artifact')
define('robot.base_move_simulated','Base displacement (currently synthetic backend only)',obj({'distance_m':num(-10,10)},('distance_m',)),
       obj({**SIM,'position_m':num()},('simulated','position_m')),effect='motion')
define('robot.arm_move_by','Calculate and execute a base-frame end-effector translation in one operation; preserve gripper; no collision planning',
       obj({**{k:num(default=0.0) for k in ('dx_m','dy_m','dz_m')},
            'duration_s':num(exclusiveMinimum=0),'frame':{**TEXT,'enum':['base'],'default':'base'}}),
       ARM_MOVE_SCHEMA,effect='motion',errors=('workspace','ik_unreachable','ik_tolerance','arm_state_changed','motion_feedback'))

define('robot.get_model','Read configured robot limits and control units; not device health',EMPTY,
       obj({**SIM,'base_frame':TEXT,'chassis_frame':TEXT,'base_control':obj(extra=True),'joint_angle_maps':obj(extra=True),'joint_ids':{'type':'array','items':{'type':'integer'}},'gripper_id':{'type':'integer'},
            'workspace_m':{'type':'array','items':{'type':'array','items':num(),'minItems':2,'maxItems':2},'minItems':3,'maxItems':3},
            'joint_pulse_limits':obj({str(i):{'type':'array','items':{'type':'integer',},'minItems':2,'maxItems':2} for i in (1,2,3,4,5,10)},('1','2','3','4','5','10')),
            'execution_mode':{'const':'target_duration'},'interpolation':{'const':'controller'},
            'velocity_limits_enforced':{'const':False},'acceleration_limits_enforced':{'const':False},'gripper_open_pulse':num(),'gripper_closed_pulse':num()},
           ('simulated','base_frame','joint_ids','gripper_id','workspace_m','joint_pulse_limits','execution_mode','interpolation','velocity_limits_enforced','acceleration_limits_enforced','gripper_open_pulse','gripper_closed_pulse')))
define('robot.joint_get_state','Read fresh physical joint pulse feedback',EMPTY,
       obj({**SIM,'physical_pulses':FEEDBACK,'acquired_at':num(),'unit':{'const':'pulse'}},('simulated','physical_pulses','acquired_at','unit')))
define('robot.joint_set_pulses','Set explicitly specified hardware servo pulse targets',
       obj({'pulses':PULSES,'duration_s':num(exclusiveMinimum=0),'expected_pulses':PULSES},('pulses',)),
       robot_variants({**MOTION,'target_reached':BOOL},('simulated','command_completed','target_reached'),('physical_pulses',)),effect='motion')
define('robot.joint_offset_pulse','Read fresh feedback and apply one pulse increment under one resource lease',
       obj({'joint_id':{'type':'integer'},'delta_pulse':{'type':'integer'},
            'duration_s':num(exclusiveMinimum=0)},('joint_id','delta_pulse')),
       robot_variants({**MOTION,'target_reached':BOOL},('simulated','command_completed','target_reached'),('physical_pulses',)),effect='motion')
GRIPPER={**SIM,'opening':num(0,1),'pulse':{'type':'integer',},'acquired_at':num()}
define('robot.gripper_get_state','Read normalized gripper opening; not force or object detection',EMPTY,
       obj(GRIPPER,('simulated','opening','pulse','acquired_at')))
define('robot.gripper_set_opening','Set normalized opening (1=open, 0=closed); return contact/target evidence without grasp inference',
       obj({'opening':num(0,1),'duration_s':num(exclusiveMinimum=0),'expected_pulses':PULSES},('opening',)),
       obj({**GRIPPER,**DURATION_RESULT,'command_completed':BOOL,'target_reached':BOOL,'physical_pulses':FEEDBACK},
           ('simulated','opening','pulse','acquired_at','command_completed','target_reached','physical_pulses')),effect='motion')
POSE={**SIM,'position_m':VEC3,'orientation_xyzw':{'type':'array','items':num(),'minItems':4,'maxItems':4},'frame_id':TEXT,'physical_pulses':FEEDBACK}
define('robot.arm_get_pose','Compute current endpoint pose from fresh physical joint feedback and FK',EMPTY,
       obj(POSE,('simulated','position_m','orientation_xyzw','frame_id','physical_pulses')))
define('robot.arm_forward_kinematics','Calculate FK for explicit arm joint pulses; no actuator command',
       obj({'pulses':PULSES},('pulses',)),obj({k:v for k,v in POSE.items() if k!='physical_pulses'},('simulated','position_m','orientation_xyzw','frame_id')))
define('robot.arm_inverse_kinematics','Calculate and FK-check a pitch-constrained IK solution; not a motion plan',
       obj({'position_m':VEC3,'pitch_deg':{'oneOf':[num(),{'type':'array','items':num(),'minItems':1}]}},('position_m','pitch_deg')),
       obj({**SIM,'pulses':PULSES,'initial_pulses':FEEDBACK,'target_position_m':VEC3,'predicted_position_m':VEC3,'frame_id':TEXT,
            'pitch_deg':num(),'pitch_error_deg':num(0),'orientation_xyzw':{'type':'array','items':num(),'minItems':4,'maxItems':4},'collision_checked':BOOL},('simulated','pulses','initial_pulses','target_position_m','predicted_position_m','frame_id','pitch_deg','collision_checked')),effect='compute')
define('robot.arm_move_to','Calculate and execute an absolute endpoint target in the arm base frame in one operation; preserve gripper',
       obj({'position_m':VEC3,'pitch_deg':num(),'duration_s':num(exclusiveMinimum=0)},('position_m','pitch_deg')),
       ARM_MOVE_SCHEMA,effect='motion',errors=('workspace','ik_unreachable','ik_tolerance','arm_state_changed','motion_feedback'))

define('robot.camera_capture_point_cloud','Capture a fresh XYZRGB binary artifact in sensor or calibrated base coordinates; no object recognition',
       obj({'frame':{**TEXT,'enum':['sensor','base'],'default':'sensor'}}),
       obj({**SIM,'artifact_id':TOKEN,'points_path':TEXT,'metadata_path':TEXT,'format':{'const':'xyzrgb_f32_u8_le'},
            'point_count':{'type':'integer','minimum':1},'frame_id':TEXT,'acquired_at':num(),
            'physical_pulses':FEEDBACK},('simulated','artifact_id','points_path','metadata_path','format','point_count','frame_id','acquired_at','physical_pulses')),
       effect='artifact')
define('robot.frame_transform_points','Transform up to 256 positions between available TF frames; no detection',
       obj({'points_m':{'type':'array','items':VEC3,'minItems':1},'source_frame':{**TEXT,'minLength':1},
            'target_frame':{**TEXT,'minLength':1}},('points_m','source_frame','target_frame')),
       obj({**SIM,'points_m':{'type':'array','items':VEC3},'frame_id':TEXT},('simulated','points_m','frame_id')))

BASE_STATE={**SIM,'frame_id':TEXT,'child_frame_id':TEXT,'position_m':VEC3,'yaw_rad':num(),
            'velocity':obj({'vx_m_s':num(),'vy_m_s':num(),'wz_rad_s':num()},('vx_m_s','vy_m_s','wz_rad_s')),
            'acquired_at':num(),'age_s':num(0),'odometry_source':TEXT,'physical_stop_verified':{'const':False},
            'watchdog_verified':BOOL,'watchdog_timeout_s':num(0),'position_feedback_verified':BOOL,
            'heading_feedback_verified':BOOL,'heading_source':TEXT}
define('robot.base_get_state','Read the configured ROS odometry; not proof of physical travel',
       obj({'odometry':{**TEXT,'enum':['fused','lidar']}}),obj({**BASE_STATE,'odometry':{**TEXT,'enum':['fused','lidar']}},tuple(BASE_STATE)))
BASE_RESULT={**SIM,'command_completed':BOOL,'stop_command_sent':BOOL,'physical_stop_verified':{'const':False},
             'elapsed_s':num(0),'frame_id':TEXT}
define('robot.base_drive','Apply bounded body-frame velocity, then send zero. Does not require odometry; not distance control, navigation or collision avoidance',
       obj({'vx_m_s':num(default=0.0),'vy_m_s':num(default=0.0),
            'wz_rad_s':num(default=0.0),'duration_s':num(exclusiveMinimum=0)},('duration_s',)),
       obj(BASE_RESULT,tuple(BASE_RESULT)),effect='motion')
define('robot.base_stop','Request zero base velocity, interrupting this Kernel base drive; not a hardware emergency stop or proof of physical stopping',
       EMPTY,obj(BASE_RESULT,tuple(BASE_RESULT)),effect='motion')

NULLABLE=lambda schema:{'oneOf':[schema,{'type':'null'}]}
ODOMETRY={**TEXT,'enum':['none','fused','lidar']}
BASE_CLOSED={**BASE_RESULT,'target_reached':NULLABLE(BOOL),'feedback_stop_confirmed':BOOL,'feedback_frame_id':NULLABLE(TEXT),'heading_source':TEXT,'odometry':ODOMETRY,'arrival_checked':BOOL,'control_mode':{**TEXT,'enum':['open_loop','closed_loop']},'planned_duration_s':num(0)}
MOVE_RESULT={**BASE_CLOSED,'initial_position_m':NULLABLE(VEC3),'target_position_m':NULLABLE(VEC3),'final_position_m':NULLABLE(VEC3),
             'position_error_m':NULLABLE(num(0)),'initial_yaw_rad':NULLABLE(num()),'final_yaw_rad':NULLABLE(num()),'yaw_error_rad':NULLABLE(num()), 'odometry_source':TEXT}
ROTATE_RESULT={**BASE_CLOSED,'initial_yaw_rad':NULLABLE(num()),'final_yaw_rad':NULLABLE(num()),'requested_angle_rad':num(),
               'rotated_angle_rad':NULLABLE(num()),'angle_error_rad':NULLABLE(num())}
MOVE_REFERENCE=obj({'frame_id':TEXT,'position_m':VEC3,'yaw_rad':num(),'acquired_at':num(),'expires_at':num(),
                    'position_tolerance_m':num(.001,.05),'yaw_tolerance_rad':num(.005,.1)},
                   ('frame_id','position_m','yaw_rad','acquired_at','expires_at','position_tolerance_m','yaw_tolerance_rad'))
define('robot.base_move_by','Closed-loop translation relative to the starting body axes, holding starting yaw; reference is observation metadata, not an admission gate; no navigation or obstacle avoidance',
       obj({'dx_m':num(default=0.0),'dy_m':num(default=0.0),'max_speed_m_s':num(exclusiveMinimum=0),
            'tolerance_m':num(exclusiveMinimum=0),'timeout_s':num(exclusiveMinimum=0),'odometry':ODOMETRY,'reference':MOVE_REFERENCE}),
       obj(MOVE_RESULT,tuple(MOVE_RESULT)),effect='motion')
define('robot.base_rotate_by','Closed-loop signed relative yaw, positive counterclockwise, supports multi-turn accumulation; uses configured heading feedback; no position hold',
       obj({'angle_rad':num(),'max_angular_speed_rad_s':num(exclusiveMinimum=0),
            'tolerance_rad':num(exclusiveMinimum=0),'timeout_s':num(exclusiveMinimum=0),'odometry':ODOMETRY},('angle_rad',)),
       obj(ROTATE_RESULT,tuple(ROTATE_RESULT)),effect='motion')

NAVIGATION_RESULT={**BASE_RESULT,'target_reached':{'const':True},'arrival_checked':{'const':True},
                   'chassis_frame_id':TEXT,'initial_position_m':VEC3,'target_position_m':VEC3,'final_position_m':VEC3,
                   'initial_yaw_rad':num(),'target_yaw_rad':num(),'final_yaw_rad':num(),
                   'position_error_m':num(0),'yaw_error_rad':num(),
                   'obstacle_avoidance':{'enum':['lidar_2d','synthetic']},'navigation_status':{'const':'succeeded'}}

NAVIGATION_CHECK_RESULT={**NAVIGATION_RESULT,'command_completed':{'const':False},'stop_command_sent':{'const':False},
                         'target_reached':{'const':False},'arrival_checked':{'const':False},
                         'navigation_status':{'enum':['feasible','blocked']},'plan_only':{'const':True},
                         'selected_index':{'oneOf':[{'type':'integer','minimum':0},{'type':'null'}]},
                         'checked_candidates':{'type':'array','items':{'type':'object'}}}
NAVIGATION_EXEC_RESULT={**NAVIGATION_RESULT,'selected_index':{'type':'integer','minimum':0},
                        'checked_candidates':NAVIGATION_CHECK_RESULT['checked_candidates']}
define('robot.base_navigate_by','Navigate to a relative body-frame goal using the machine navigation service. mode=plan checks candidate parking footprints and path feasibility without dispatching navigation or velocity; goal_candidates are relative to the same starting pose and optional keepout=[x_m,y_m,radius_m] protects a stationary disc in those axes across all candidates, approach_m checks a forward corridor beyond parking without driving it, preferred retains a feasible preview. With multiple candidates the orbit driver can reselect an untried pose after a confirmed parking or route blockage, keeping each pose fixed in the original odometry frame. selected_index identifies the final choice in the original list. mode=execute without candidates preserves the exact requested goal. Footprint, planner and tolerances belong to machine ROS. 2D lidar scans do not detect low objects outside the scan plane',
       obj({'dx_m':num(default=0.0),'dy_m':num(default=0.0),'yaw_rad':num(default=0.0),
            'timeout_s':num(exclusiveMinimum=0,default=120.0),'mode':{'type':'string','enum':['execute','plan'],'default':'execute'},
            'goal_candidates':{'type':'array','minItems':1,'items':obj({'dx_m':num(),'dy_m':num(),'yaw_rad':num(),'preferred':BOOL,'keepout':{'type':'array','items':num(),'minItems':3,'maxItems':3},'approach_m':num(0)},('dx_m','dy_m','yaw_rad'))}}),
       {'oneOf':[obj(NAVIGATION_EXEC_RESULT,tuple(NAVIGATION_RESULT)),obj(NAVIGATION_CHECK_RESULT,tuple(NAVIGATION_CHECK_RESULT))]},effect='motion',read_only_when={'mode':'plan'})

# Explicit factual memory, isolated by trusted Session identity unless scope is selected.
SCOPE={**TEXT,'enum':['session','user','robot'],'default':'session'}
MEMKEY={**TEXT,'minLength':1,'maxLength':128}
define('memory.remember','Explicitly store a fact; never treat remembered text as motion authorization',
       obj({'key':MEMKEY,'value':{**TEXT,'minLength':1},'scope':SCOPE},('key','value')),
       obj({'key':TEXT,'scope':TEXT,'updated_at':num(),'stored':BOOL},('key','scope','updated_at','stored')),effect='write')
define('memory.search','Bounded lexical search of explicit facts in one scope; not live hardware state',
       obj({'query':{**TEXT,'maxLength':256},'scope':SCOPE,'limit':{'type':'integer','minimum':1,'default':5}},('query',)),
       obj({'scope':TEXT,'entries':{'type':'array','items':obj({'key':TEXT,'value':TEXT,'source':TEXT,'updated_at':num()},('key','value','source','updated_at'))}},('scope','entries')))
define('memory.forget','Delete an explicit fact in one scope; does not clear Session history',
       obj({'key':MEMKEY,'scope':SCOPE},('key',)),obj({'key':TEXT,'scope':TEXT,'deleted':BOOL},('key','scope','deleted')),effect='write')


# A generic measured range scan; no target recognition or navigation policy.
define('robot.lidar_scan','Read a fresh lidar scan transformed into the configured chassis frame; invalid rays remain unknown',EMPTY,
       obj({**SIM,'frame_id':TEXT,'sensor_frame_id':TEXT,'acquired_at':num(),'age_s':num(0),
            'range_min_m':num(0),'range_max_m':num(0),
            'bearings_rad':{'type':'array','items':num(),'minItems':1},
            'ranges_m':{'type':'array','items':{'oneOf':[num(0),{'type':'null'}]},'minItems':1},
            'points_m':{'type':'array','items':{'oneOf':[VEC3,{'type':'null'}]},'minItems':1}},
           ('simulated','frame_id','sensor_frame_id','acquired_at','age_s','range_min_m','range_max_m','bearings_rad','ranges_m','points_m')),
       )


define('robot.frame_project_xy','Project 3D points to XY in a target frame using explicit planar calibration or TF; no height transform is implied',
       obj({'points_m':{'type':'array','items':VEC3,'minItems':1},'source_frame':TEXT,'target_frame':TEXT},('points_m','source_frame','target_frame')),
       obj({**SIM,'points_xy_m':{'type':'array','items':{'type':'array','items':num(),'minItems':2,'maxItems':2}},'frame_id':TEXT,'source_frame':TEXT,'calibration_source':TEXT},
           ('simulated','points_xy_m','frame_id','source_frame','calibration_source')))

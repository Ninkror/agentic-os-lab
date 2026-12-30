"""Generic ROS joint feedback, kinematics and bounded servo commands."""
import json
import math
import sys
import time
import uuid
from agentic.deadlines import remaining
from agentic.limits import Limits,value as limit,exceeded

class Failure(Exception):
    def __init__(self,code,message,details=None):self.code,self.message,self.details=code,message,details

class Worker:
    def joints(self):
        return {'simulated':False,'physical_pulses':self.pulses(),'unit':'pulse','acquired_at':time.time()}

    def fk(self,pulses):
        from kinematics_msgs.srv import SetJointValue
        if not {str(i) for i in range(1,6)}<=pulses.keys():raise Failure('arguments','FK requires joints 1 through 5')
        if any(k not in ('1','2','3','4','5','10') or type(v) is not int or not 0<=v<=1000 for k,v in pulses.items()):
            raise Failure('joint_limit','Invalid pulse input')
        request=SetJointValue.Request();request.joint_value=[float(pulses[str(i)]) for i in range(1,6)]
        result=self.call(SetJointValue,self.payload['fk_service'],request)
        if not result.solution:raise Failure('kinematics','No FK solution')
        p=result.pose.position;q=result.pose.orientation
        from agentic.adapters.ros.geometry import rotation
        try:rotation((q.x,q.y,q.z,q.w))
        except ValueError:raise Failure('kinematics','Invalid FK orientation') from None
        if any(not math.isfinite(v) for v in (p.x,p.y,p.z)):raise Failure('kinematics','Invalid FK position')
        return {'simulated':False,'position_m':[p.x,p.y,p.z],'orientation_xyzw':[q.x,q.y,q.z,q.w],'frame_id':self.payload['base_frame']}

    def arm_forward_kinematics(self):return self.fk(self.payload['pulses'])

    def arm_get_pose(self):
        initial=self.pulses();result=self.fk(initial)
        return {**result,'physical_pulses':initial}

    def in_workspace(self,point):
        if self.payload.get('enforce_workspace',False) and any(not b[0]<=v<=b[1] for v,b in zip(point,self.payload['workspace'])):
            raise Failure('workspace','Endpoint outside configured workspace')

    def solve_ik(self,initial,position,pitch):
        from agentic.adapters.ros.kinematics import Kinematics
        from agentic.sdk.errors import AgenticError
        try:
            if not hasattr(self,'kinematics'):self.kinematics=Kinematics(self)
            return self.kinematics.solve(initial,position,pitch)
        except AgenticError as error:raise Failure(error.code,error.message,error.details) from None

    def arm_inverse_kinematics(self):
        position=[float(v) for v in self.payload['position_m']];self.in_workspace(position)
        initial=self.pulses();value=self.payload['pitch_deg'];angles=value if isinstance(value,list) else [value]
        from agentic.adapters.ros.geometry import rotation
        candidates=[];errors=[]
        for index,pitch in enumerate(angles):
            try:
                pulses=self.solve_ik(initial,position,float(pitch));predicted=self.fk(pulses)
                matrix=rotation(predicted['orientation_xyzw'])
                achieved=math.degrees(math.atan2(-matrix[2][0],math.hypot(matrix[0][0],matrix[1][0])))
                error_m=math.dist(predicted['position_m'],position);error_deg=abs(achieved-pitch)
                if error_m>limit('arm.ik_position_m') or error_deg>limit('arm.ik_orientation_deg'):
                    raise Failure('ik_tolerance','IK prediction exceeds configured endpoint error',{'position_error_m':error_m,'orientation_error_deg':error_deg})
                result={'simulated':False,'pulses':pulses,'initial_pulses':initial,'orientation_xyzw':predicted['orientation_xyzw'],
                        'target_position_m':position,'predicted_position_m':predicted['position_m'],'frame_id':self.payload['base_frame'],
                        'pitch_deg':float(pitch),'pitch_error_deg':error_deg,'collision_checked':False}
                candidates.append((sum(abs(v-initial[k]) for k,v in pulses.items()),index,result))
            except Failure as error:
                if error.code not in ('ik_unreachable','ik_tolerance') and not (error.code=='kinematics' and error.message.startswith('No FK solution')):raise
                errors.append({'pitch_deg':pitch,'code':error.code,'details':error.details})
        if not candidates:raise Failure('ik_unreachable','No tested pitch has a valid IK solution',{'position_m':position,'candidates':errors,'command_may_have_been_sent':False})
        return min(candidates,key=lambda row:row[:2])[2]

    def calculate_absolute(self):
        solution=self.arm_inverse_kinematics();start=self.fk(solution['initial_pulses'])['position_m']
        self.check_targets(solution['pulses'],solution['initial_pulses'])
        return {**{k:v for k,v in solution.items() if k not in ('simulated','collision_checked')},
                'start_position_m':start,'gripper_preserved':True,'position_tolerance_m':limit('arm.ik_position_m')}

    def check_targets(self,targets,current):
        if not targets:raise Failure('arguments','At least one pulse target is required')
        for k,v in targets.items():
            if k not in current or type(v) is not int:raise Failure('arguments','Unknown joint or non-integral pulse')
            bounds=self.payload['joint_pulse_limits'][k]
            if not bounds[0]<=v<=bounds[1]:
                raise Failure('joint_limit','Joint target exceeds configured pulse bounds',{'constraint_id':'device.joint_pulse_limits.'+k,'observed':v,'effective_value':bounds,'unit':'pulse','value_source':'ros.robot.joint_pulse_limits'})

    def command(self):
        self.motion_stage='target_validation';self.command_may_have_been_sent=False
        kind=self.payload['kind'];expected=self.payload.get('expected_pulses',{})
        current=self.pulses() if kind=='offset' else {k:0 for k in self.payload['joint_pulse_limits']}
        if kind=='offset':
            k=str(self.payload['joint_id'])
            if k not in current:raise Failure('arguments','Unknown joint ID: '+k)
            targets={k:current[k]+self.payload['delta_pulse']}
        elif kind=='gripper':
            opening=self.payload['opening'];low=self.payload['gripper_closed_pulse'];high=self.payload['gripper_open_pulse']
            targets={'10':round(low+opening*(high-low))}
        else:targets=self.payload['pulses']
        self.check_targets(targets,current)
        self.payload.update(pulses=targets,expected_arm=expected or (current if kind=='offset' else {}),duration=self.payload.get('duration_s'),
                            step='gripper' if kind=='gripper' else 'joint_move',require_target=kind!='gripper')
        result=self.motion()
        if kind=='gripper':
            return {**self.gripper_from(result['physical_pulses']),**{k:result[k] for k in ('command_completed','target_reached','physical_pulses','duration_s','duration_source','max_delta_pulse')}}
        return result

    def gripper_from(self,pulses):
        low=self.payload['gripper_closed_pulse'];high=self.payload['gripper_open_pulse'];pulse=pulses['10']
        return {'simulated':False,'pulse':pulse,'opening':max(0.,min(1.,(pulse-low)/(high-low))),'acquired_at':time.time()}

    def gripper_get_state(self):return self.gripper_from(self.pulses())
    def __init__(self, payload, session=None):
        import rclpy
        self.rclpy, self.payload = rclpy, payload
        self.session=session
        if session is None:
            rclpy.init()
            self.node = rclpy.create_node("agentic_arm_"+uuid.uuid4().hex[:12])
            self.clients = {}
        else:self.node=session.node;self.clients=session.clients


    def call(self, service_type, name, request, timeout=None):
        # These services read state or calculate FK/IK; none publishes motion.
        from agentic.adapters.ros.reads import retry_read
        return retry_read(lambda:self._call_once(service_type,name,request,timeout))

    def _call_once(self, service_type, name, request, timeout=None):
        key = (service_type, name)
        if key not in self.clients:
            self.clients[key] = self.node.create_client(service_type, name)
        client = self.clients[key]
        # These two endpoints only calculate FK/IK. Cold DDS request/reply matching
        # can take seconds even after service discovery reports readiness.
        timeout=remaining(limit('ros.discovery_seconds') if timeout is None else timeout)
        future = None
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise Failure("ros_service", "Required service unavailable: " + name)
            future = client.call_async(request)
            # GetState reads up to six positions sequentially, each with a 1s serial wait.
            response_seconds=limit('ros.response_seconds')
            if name==self.payload.get('state_service'):
                response_seconds+=sum(bool(cmd.get_position) for cmd in request.cmd)
            self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=remaining(response_seconds))
            if not future.done() or future.exception():
                raise Failure("ros_service", "Service did not return: " + name)
            result = future.result()
            if not result.success:
                raise Failure("ros_service", "Service rejected request: " + name)
            return result
        finally:
            if future is not None and not future.done():
                client.remove_pending_request(future)
                future.cancel()


    def pulses(self):
        from agentic.adapters.ros.reads import retry_read
        return retry_read(self._pulses_once)

    def _pulses_once(self):
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        from ros_robot_controller_msgs.srv import GetBusServoState
        request = GetBusServoState.Request()
        request.cmd = [GetBusServoCmd(id=i, get_position=1) for i in (1, 2, 3, 4, 5, 10)]
        response = self.call(GetBusServoState, self.payload['state_service'], request)
        if len(response.state) != 6:
            raise Failure("servo_feedback", "Physical servo position feedback is incomplete",
                          {'expected_state_count':6,'returned_state_count':len(response.state)})
        invalid=[i for i,value in zip((1,2,3,4,5,10),response.state) if len(value.position)!=1]
        if invalid:
            raise Failure("servo_feedback", "Physical servo position feedback is incomplete",
                          {'invalid_joint_ids':invalid,'returned_position_counts':{
                              str(i):len(value.position) for i,value in zip((1,2,3,4,5,10),response.state)}})
        return {str(i): int(value.position[0]) for i, value in zip((1, 2, 3, 4, 5, 10), response.state)}


    def calculate_relative(self):
        from kinematics_msgs.srv import SetJointValue
        from agentic.adapters.ros.geometry import rotation
        from agentic.sdk.contracts import CONTRACTS
        CONTRACTS['robot.arm_move_by'].inputs({k:self.payload[k] for k in ('dx_m','dy_m','dz_m','duration_s','frame') if k in self.payload})
        initial=self.pulses()
        if any(not 0<=v<=1000 for v in initial.values()):
            raise Failure('servo_feedback','Physical feedback exceeds hardware range')
        def forward(pulses):
            request=SetJointValue.Request()
            request.joint_value=[float(pulses[str(i)]) for i in range(1,6)]
            result=self.call(SetJointValue,self.payload['fk_service'],request)
            if not result.solution:raise Failure('kinematics','No FK solution for the measured or planned pose')
            p=result.pose.position;q=result.pose.orientation
            position=[p.x,p.y,p.z]
            if any(not math.isfinite(v) for v in position):raise Failure('kinematics','Invalid FK position')
            try:matrix=rotation((q.x,q.y,q.z,q.w))
            except ValueError:raise Failure('kinematics','Invalid FK orientation') from None
            return position,matrix
        start,orientation=forward(initial)
        target=[v+self.payload[k] for v,k in zip(start,('dx_m','dy_m','dz_m'))]
        for position in (start,target):
            if self.payload.get('enforce_workspace',False) and any(not bounds[0]<=v<=bounds[1] for v,bounds in zip(position,self.payload['workspace'])):
                raise Failure('workspace','Current or target endpoint lies outside the configured workspace')
        pitch=math.degrees(math.atan2(-orientation[2][0],math.hypot(orientation[0][0],orientation[1][0])))
        pulses=self.solve_ik(initial,target,pitch)
        self.check_targets(pulses,initial)
        achieved,final_orientation=forward(pulses)
        # Validate the actual returned joint solution, rather than trusting IK success.
        trace=sum(orientation[i][j]*final_orientation[i][j] for i in range(3) for j in range(3))
        angle=math.degrees(math.acos(max(-1,min(1,(trace-1)/2))))
        if math.dist(achieved,target)>limit('arm.ik_position_m') or angle>limit('arm.ik_orientation_deg'):
            raise Failure('ik_tolerance','IK cannot preserve endpoint position within 3 mm and orientation within 3 degrees')
        return {'start_position_m':start,'target_position_m':target,'predicted_position_m':achieved,
                'orientation_error_deg':angle,'frame_id':self.payload['base_frame'],
                'initial_pulses':initial,'pulses':pulses,'gripper_preserved':True,
                'position_tolerance_m':limit('arm.ik_position_m'),'orientation_tolerance_deg':limit('arm.ik_orientation_deg')}


    def arm_move_to(self):return self.endpoint_move(relative=False)
    def arm_move_by(self):return self.endpoint_move(relative=True)

    def endpoint_move(self,relative):
        self.motion_stage='kinematics';self.command_may_have_been_sent=False
        solution=self.calculate_relative() if relative else self.calculate_absolute()
        duration=self.payload.get('duration_s')
        self.payload.update(pulses=solution['pulses'],expected_arm=solution['initial_pulses'],duration=duration,step='arm_move_to',require_target=True)
        result=self.motion()
        duration=result['duration_s']
        from agentic.adapters.robot_profile import plan_semantics
        return {**solution,**result,**plan_semantics(self.payload.get('enforce_workspace',False)),
                'kind':'relative' if relative else 'absolute','duration_s':duration,
                'delta_m':[b-a for a,b in zip(solution['start_position_m'],solution['target_position_m'])],
                'gripper_preserved':True,'collision_checked':False}

    def motion_message(self):
        from servo_controller_msgs.msg import ServosPosition, ServoPosition
        msg = ServosPosition()
        msg.position_unit = 'pulse'
        # JSON accepts integral seconds, while generated ROS float64 setters do not.
        msg.duration = float(self.payload['duration'])
        if not 0<msg.duration<=limit('servo.duration_seconds'):raise Failure('joint_duration','Servo duration does not fit the controller millisecond field',{'constraint_id':'servo.duration_seconds','observed':msg.duration,'effective_value':limit('servo.duration_seconds'),'unit':'seconds','value_source':'vendor uint16 milliseconds','command_may_have_been_sent':False})
        msg.position = [ServoPosition(id=int(k),position=float(v)) for k,v in self.payload['pulses'].items()]
        return msg


    def target_feedback(self):
        """Read once normally; allow lagging feedback to converge without resending."""
        self.motion_stage='feedback'
        started=time.monotonic();deadline=started+limit('arm.settle_seconds');reads=0
        while True:
            feedback=self.pulses();reads+=1
            deltas={k:abs(feedback[k]-v) for k,v in self.payload['pulses'].items()}
            reached=all(v<=limit('arm.target_pulse') for v in deltas.values())
            if reached or not self.payload.get('require_target',True):return feedback,reached
            remaining_s=deadline-time.monotonic()
            if remaining_s<=0:
                raise Failure('motion_feedback','Servo target was not observed within tolerance',
                              {'constraint_id':'arm.target_pulse','observed':deltas,'effective_value':limit('arm.target_pulse'),
                               'unit':'pulse','target_pulses':dict(self.payload['pulses']),'actual_pulses':feedback,
                               'settle_timeout_s':limit('arm.settle_seconds'),'feedback_elapsed_s':time.monotonic()-started,
                               'feedback_reads':reads})
            self.rclpy.spin_once(self.node,timeout_sec=min(.1,remaining_s))

    def motion(self):
        from servo_controller_msgs.msg import ServosPosition
        self.motion_stage='message_construction';self.command_may_have_been_sent=False
        session=getattr(self,'session',None)
        publisher=session.publisher(ServosPosition,self.payload['command_topic'],1) if session else self.node.create_publisher(ServosPosition,self.payload['command_topic'],1)
        try:
            self.motion_stage='controller_discovery';deadline=time.monotonic()+limit('ros.discovery_seconds')
            while not publisher.get_subscription_count() and time.monotonic()<deadline:self.rclpy.spin_once(self.node,timeout_sec=.1)
            if not publisher.get_subscription_count():raise Failure('controller_missing','No servo controller subscribes to the configured command topic')
            expected=self.payload.get('expected_arm',{})
            actual={}
            if expected or self.payload.get('duration') is None:
                self.motion_stage='state_check';actual=self.pulses()
            if expected:
                deltas={k:abs(actual[k]-v) for k,v in expected.items() if k in self.payload['pulses']}
                if any(v>limit('arm.reference_pulse') for v in deltas.values()):raise Failure('arm_state_changed','Joint reference changed',{'constraint_id':'arm.reference_pulse','observed':deltas,'effective_value':limit('arm.reference_pulse'),'unit':'pulse'})
            from agentic.adapters.control import motion_duration
            timing=motion_duration(actual,self.payload['pulses'],self.payload.get('duration'),self.payload.get('duration_settings'))
            self.payload.update(timing);self.payload['duration']=timing['duration_s'];msg=self.motion_message()
            self.motion_stage='publish';self.command_may_have_been_sent=True;publisher.publish(msg)
            end=time.monotonic()+msg.duration
            while time.monotonic()<end:self.rclpy.spin_once(self.node,timeout_sec=.05)
            feedback,reached=self.target_feedback()
            return {'step':self.payload['step'],'physical_pulses':feedback,'simulated':False,'command_completed':True,'target_reached':reached,**timing}
        finally:
            if session is None:self.node.destroy_publisher(publisher)



def main():
    worker = None
    payload = {}
    try:
        payload = json.load(sys.stdin)
        sys.path.insert(0,payload['package_root'])
        limits=Limits(resolved=payload.get('limits'))
        limits_context=limits.activate();limits_context.__enter__()
        worker = Worker(payload)
        if payload['operation'] not in ('joints','arm_get_pose','arm_forward_kinematics','arm_inverse_kinematics','arm_move_to','arm_move_by','motion','command','gripper_get_state'):
            raise Failure('operation','Unknown generic robot operation')
        result = {'ok':True,'result':getattr(worker,payload['operation'])()}
        # Convert serialization failures into structured errors before leaving the guarded section.
        json.dumps(result,allow_nan=False)
    except Exception as error:
        from agentic.sdk.errors import failure
        details=failure_details(worker,payload)
        result={'ok':False,'error':failure(error,layer='adapters.ros.robot',stage=details['stage'],code='robot_backend',
            command_may_have_been_sent=details['command_may_have_been_sent'],duration_s=details['duration_s'],duration_source=details['duration_source']).to_dict()}
    finally:
        if worker:
            worker.node.destroy_node();worker.rclpy.shutdown()
    print(json.dumps(result))


def failure_details(worker,payload):
    import traceback
    frames=traceback.extract_tb(sys.exc_info()[2]);origin={'file':frames[-1].filename,'line':frames[-1].lineno} if frames else {}
    return {'origin':origin,'stage':getattr(worker,'motion_stage',payload.get('operation','initialization')),
            'command_may_have_been_sent':bool(getattr(worker,'command_may_have_been_sent',False)),
            'duration_s':payload.get('duration',payload.get('duration_s')),'duration_source':payload.get('duration_source')}


if __name__ == "__main__":
    main()

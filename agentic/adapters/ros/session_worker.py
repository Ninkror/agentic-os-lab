"""Reusable adapter ROS clients. No drivers, bringup, ROS services or TCP listener."""
import contextlib,json,os,select,signal,sys,time,uuid
from types import SimpleNamespace
from agentic.deadlines import execution_deadline
from agentic.limits import Limits


class Session:
    def __init__(self,role):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        self.rclpy=rclpy;rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('agentic_client_'+role+'_'+uuid.uuid4().hex[:8])
        self.clients={};self.publishers={};self.streams={};self.transforms=None;self.actions={}

    def observe(self,message_type,topic,qos):
        key=(message_type,topic)
        if key not in self.streams:
            state=SimpleNamespace(latest=None,received=0)
            def receive(message):state.latest=message;state.received+=1
            state.subscription=self.node.create_subscription(message_type,topic,receive,qos)
            self.streams[key]=state
        return self.streams[key]

    def publisher(self,message_type,topic,qos):
        key=(message_type,topic)
        if key not in self.publishers:self.publishers[key]=self.node.create_publisher(message_type,topic,qos)
        return self.publishers[key]

    def tf_buffer(self):
        if self.transforms is None:
            from tf2_ros import Buffer,TransformListener
            buffer=Buffer();self.transforms=(buffer,TransformListener(buffer,self.node))
        return self.transforms[0]

    def lookup_transform(self,target,source):
        from agentic.limits import value as limit
        from agentic.sdk.errors import AgenticError
        result=self.tf_buffer().lookup_transform(target,source,self.rclpy.time.Time())
        stamp=result.header.stamp.sec+result.header.stamp.nanosec/1e9
        # A wholly static chain has stamp zero; dynamic cached TF must remain fresh.
        if stamp and not -.5<=time.time()-stamp<=limit('sensor.max_age_seconds'):
            raise AgenticError('transform_unavailable','Latest dynamic TF sample expired',{'source_frame':source,'target_frame':target,'age_s':time.time()-stamp})
        return result

    def close(self):
        for action in self.actions.values():action.destroy()
        self.node.destroy_node();self.rclpy.shutdown()


def dispatch(role,payload,session):
    if role=='navigation_plan':
        if payload.get('operation')!='navigate' or payload.get('mode')!='plan':
            raise ValueError('Navigation query connection accepts plan mode only')
        from agentic.adapters.ros.navigation_worker import Navigator
        return {'ok':True,'result':Navigator(payload,session=session).navigate()}
    if role=='camera':
        from agentic.adapters.ros.camera_worker import capture
        return capture(payload,session=session)
    if role=='range':
        from agentic.adapters.ros.range_worker import capture
        return capture(payload,session=session)
    if role=='state':
        from agentic.adapters.ros.base_worker import Worker
        worker=Worker(payload,session=session)
        return {'ok':True,'result':worker.state()}
    from agentic.adapters.ros.robot_worker import Worker
    worker=Worker(payload,session=session)
    try:
        if role in ('perception','transform'):
            from agentic.adapters.ros.perception_worker import capture,transform
            from agentic.adapters.ros.reads import retry_read
            functions={'camera_capture_point_cloud':capture,'frame_transform_points':transform}
            result=retry_read(lambda:functions[payload['operation']](worker))
        else:
            allowed=('joints','arm_get_pose','arm_forward_kinematics','arm_inverse_kinematics','arm_move_to','arm_move_by','motion','command','gripper_get_state')
            if payload['operation'] not in allowed:raise ValueError('Unknown robot client operation')
            result=getattr(worker,payload['operation'])()
        return {'ok':True,'result':result}
    except Exception as error:
        from agentic.sdk.errors import failure
        from agentic.adapters.ros.robot_worker import failure_details
        details=failure_details(worker,payload)
        return {'ok':False,'error':failure(error,layer='adapters.ros.'+role,stage=details['stage'],code='robot_backend',command_may_have_been_sent=details['command_may_have_been_sent'],duration_s=details['duration_s'],duration_source=details['duration_source']).to_dict()}


def main(role):
    stopped=False;session=None;output=sys.stdout
    def stop(*args):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    from agentic.adapters.ros.base_process import parent_death_signal
    if not parent_death_signal(int(os.environ['AGENTIC_CLIENT_PARENT'])):return
    try:
        while not stopped:
            ready,_,_=select.select([sys.stdin],[],[],0.01)
            if not ready:
                if session is not None:session.rclpy.spin_once(session.node,timeout_sec=.01)
                continue
            line=sys.stdin.readline()
            if not line:break
            request=json.loads(line);report=None
            try:
                with Limits(resolved=request['limits']).activate(),execution_deadline(absolute=request['deadline']),contextlib.redirect_stdout(sys.stderr):
                    if session is None:session=Session(role)
                    report=dispatch(role,request['payload'],session)
                    json.dumps(report,allow_nan=False)
            except Exception as error:
                from agentic.sdk.errors import failure
                report={'ok':False,'error':failure(error,layer='adapters.ros.'+role,stage='client_request',code='ros_backend').to_dict()}
            output.write(json.dumps({'id':request['id'],**report},allow_nan=False)+'\n');output.flush()
    finally:
        if session is not None:session.close()

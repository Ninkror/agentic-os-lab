"""ROS base worker. Read-only state never creates a command publisher."""
import json
import math
import signal
import time
import uuid
from agentic.limits import value as limit
from agentic.adapters.control import BASE_DEFAULTS


class Failure(Exception):
    def __init__(self, code, message, details=None):
        self.code, self.message, self.details = code, message, details


class Feedback:
    """One configured odometry stream; finite values and acquisition age only."""
    def __init__(self,worker):
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        self.worker=worker;self.latest=None;self.received=0
        self.stream=None
        if getattr(worker,'session',None):
            self.stream=worker.session.observe(Odometry,worker.p['odom_topic'],qos_profile_sensor_data)
            self.subscription=self.stream.subscription
        else:self.subscription=worker.node.create_subscription(Odometry,worker.p['odom_topic'],self.receive,qos_profile_sensor_data)
    def receive(self,message):self.latest=message;self.received+=1
    def wait(self,timeout=None):
        from agentic.adapters.ros.reads import retry_read
        return retry_read(lambda:self._wait_once(timeout))
    def _wait_once(self,timeout=None):
        timeout=limit("ros.discovery_seconds") if timeout is None else timeout
        deadline=time.monotonic()+timeout;last=None
        while True:
            if self.worker.interrupted:raise Failure('base_cancelled','Feedback wait cancelled')
            try:return self.read()
            except Failure as error:
                if (error.details or {}).get('reason') not in ('missing','stale'):raise
                last=error
            remaining=deadline-time.monotonic()
            if remaining<=0:raise Failure('base_odometry','No fresh base odometry',{'reason':last.details['reason'],'topic':self.worker.p['odom_topic'],'received_messages':self.received,'publisher_count':len(self.worker.node.get_publishers_info_by_topic(self.worker.p['odom_topic'])),'wait_timeout_s':timeout,'subscription_qos':'best_effort_volatile'})
            self.worker.rclpy.spin_once(self.worker.node,timeout_sec=min(.05,remaining))
    def read(self):
        from agentic.adapters.ros.reads import retry_read
        def wait_for_sample(delay):
            # While feedback is missing, use the existing stop path, not a new move.
            if getattr(self.worker,'sent',False):self.worker.zero()
            if hasattr(self.worker,'rclpy'):self.worker.rclpy.spin_once(self.worker.node,timeout_sec=delay)
        return retry_read(self._read_once,pause=wait_for_sample)
    def _read_once(self):
        if getattr(self,'stream',None) is not None:self.received=self.stream.received
        m=self.stream.latest if getattr(self,'stream',None) is not None else self.latest
        if m is None:raise Failure('base_odometry','No base feedback',{'reason':'missing'})
        stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        if not -.5<=time.time()-stamp<=limit('sensor.max_age_seconds'):raise Failure('base_odometry','Base feedback expired',{'reason':'stale','constraint_id':'sensor.max_age_seconds','observed':time.time()-stamp,'effective_value':limit('sensor.max_age_seconds'),'unit':'seconds'})
        q=m.pose.pose.orientation;p=m.pose.pose.position;t=m.twist.twist
        values=(p.x,p.y,p.z,q.x,q.y,q.z,q.w,t.linear.x,t.linear.y,t.angular.z)
        if not all(math.isfinite(v) for v in values) or not .95<=sum(v*v for v in values[3:7])<=1.05:raise Failure('base_odometry','Invalid odometry values')
        if not m.header.frame_id or m.child_frame_id!=self.worker.p['base_frame']:raise Failure('base_frame','Invalid odometry frame')
        return dict(x=p.x,y=p.y,z=p.z,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),vx=t.linear.x,vy=t.linear.y,wz=t.angular.z,stamp=stamp,age_s=max(0.,time.time()-stamp),frame_id=m.header.frame_id,child_frame_id=m.child_frame_id)
    def close(self):
        if getattr(self,'stream',None) is None:self.worker.node.destroy_subscription(self.subscription)


class Worker:
    def __init__(self, payload, session=None):
        import rclpy
        from geometry_msgs.msg import Twist
        self.rclpy, self.Twist, self.p = rclpy, Twist, payload
        self.interrupted = False
        self.sent = False
        self.stop_sent = False
        self.stage = 'initialization'
        self.publisher = None
        self.session=session
        if session is not None:
            self.node=session.node
            return  # Read-only state clients publish nothing and share one subscriber.
        rclpy.init()
        self.node = rclpy.create_node('agentic_base_'+uuid.uuid4().hex[:12])
        signal.signal(signal.SIGTERM, self.interrupt)
        signal.signal(signal.SIGINT, self.interrupt)
        # Register after the handler, before any possible command publication.
        from agentic.adapters.ros.base_process import parent_death_signal
        if not parent_death_signal(payload['parent_pid']):
            self.interrupted=True

    def interrupt(self, *_):
        self.interrupted = True

    def spin(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end and not self.interrupted:
            self.rclpy.spin_once(self.node,timeout_sec=min(.05,max(0.,end-time.monotonic())))

    def zero(self):
        if self.publisher is not None:
            for _ in range(3):
                self.publisher.publish(self.Twist())
                self.stop_sent=True
                # Cleanup must spin even after interruption.
                self.rclpy.spin_once(self.node,timeout_sec=.05)

    def state(self):
        reader=Feedback(self)
        try:
            sample=reader.wait()
            return {'simulated':False,'frame_id':sample['frame_id'],'child_frame_id':sample['child_frame_id'],
                    'position_m':[sample['x'],sample['y'],sample['z']],'yaw_rad':sample['yaw'],
                    'velocity':{'vx_m_s':sample['vx'],'vy_m_s':sample['vy'],'wz_rad_s':sample['wz']},
                    'acquired_at':sample['stamp'],'age_s':sample['age_s'],'odometry_source':self.p['odometry_source'],'odometry':self.p['odometry'],
                    'physical_stop_verified':False,'watchdog_verified':False,'watchdog_timeout_s':0.,
                    'position_feedback_verified':False,'heading_feedback_verified':False,'heading_source':self.p['heading_source']}
        finally:reader.close()

    def discover_publisher(self):
        self.publisher=self.node.create_publisher(self.Twist,self.p['cmd_vel_topic'],1)
        deadline=time.monotonic()+limit('ros.discovery_seconds')
        while not self.publisher.get_subscription_count() and not self.interrupted:
            if time.monotonic()>=deadline:raise Failure('controller_missing','No base velocity subscriber')
            self.spin(.05)
        if self.interrupted:raise Failure('base_cancelled','Base command cancelled before dispatch')

    def command(self):
        operation=self.p['operation'];start=time.monotonic();self.stage='preflight'
        try:
            if operation=='drive' and not self.p['enabled']:raise Failure('base_disabled','Base motion is disabled')
            self.discover_publisher()
            if operation=='drive':
                msg=self.Twist();msg.linear.x=float(self.p['vx_m_s']);msg.linear.y=float(self.p['vy_m_s']);msg.angular.z=float(self.p['wz_rad_s'])
                end=time.monotonic()+self.p['duration_s']
                while time.monotonic()<end and not self.interrupted:
                    self.stage='publish';self.sent=True;self.publisher.publish(msg);self.spin(.05)
            if self.interrupted:raise Failure('base_cancelled','Base drive interrupted')
            return {'simulated':False,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,'elapsed_s':time.monotonic()-start,'frame_id':self.p['base_frame']}
        finally:self.zero()

    def open_loop(self):
        from agentic.adapters.base_motion import open_loop_command,open_loop_result
        original=self.p;velocity,duration=open_loop_command(original['operation'],original)
        try:
            if duration:
                self.p={**original,'operation':'drive','duration_s':duration,'vx_m_s':velocity[0],'vy_m_s':velocity[1],'wz_rad_s':velocity[2]}
                result=self.command()
            else:
                result={'simulated':False,'command_completed':True,'stop_command_sent':False,'physical_stop_verified':False,'elapsed_s':0.,'frame_id':original['base_frame']}
            return {**result,**open_loop_result(original['operation'],original,duration)}
        finally:self.p=original

    def closed_loop(self):
        from agentic.adapters.base_motion import RelativeMotion,open_loop_command
        p=self.p;start=time.monotonic();self.stage='preflight'
        if not p['enabled']:raise Failure('base_disabled','Base motion is disabled')
        reader=Feedback(self);motion=None;sample=None
        try:
            initial=reader.wait();self.discover_publisher()
            initial=reader.read()
            motion=RelativeMotion(p['operation'],p,initial,time.monotonic(),min_linear_speed=p.get('min_linear_speed_m_s',0.),min_angular_speed=p.get('min_angular_speed_rad_s',0.),control={k:p[k] for k in BASE_DEFAULTS if k in p})
            while True:
                if self.interrupted:raise Failure('base_cancelled','Base motion interrupted')
                sample=reader.read();velocity,reached=motion.update(sample,time.monotonic())
                msg=self.Twist();msg.linear.x,msg.linear.y,msg.angular.z=velocity
                self.stage='closed_loop';self.sent=True;self.publisher.publish(msg)
                if reached:break
                self.spin(.05)
            return {'simulated':False,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,'elapsed_s':time.monotonic()-start,'frame_id':p['base_frame'],'heading_source':p['heading_source'],'odometry':p['odometry'],'arrival_checked':True,'control_mode':'closed_loop','planned_duration_s':open_loop_command(p['operation'],p)[1],**({'odometry_source':p['odometry_source']} if p['operation']=='move' else {}),**motion.result(sample)}
        except Exception as error:
            if motion is not None and sample is not None:error.details={**(getattr(error,'details',None) or {}),'motion':motion.diagnostics(sample,time.monotonic())}
            raise
        finally:
            self.zero();reader.close()


def main():
    worker=None
    try:
        import sys
        payload=json.load(sys.stdin)
        sys.path.insert(0,payload['package_root'])
        if payload['operation'] not in ('state','drive','stop','move','rotate'):raise Failure('operation','Unknown base operation')
        worker=Worker(payload)
        result=(worker.open_loop() if payload.get('odometry')=='none' else worker.closed_loop()) if payload['operation'] in ('move','rotate') else worker.state() if payload['operation']=='state' else worker.command()
        report={'ok':True,'result':result}
    except Exception as error:
        from agentic.sdk.errors import failure
        report={'ok':False,'error':failure(error,layer='adapters.ros.base',stage=getattr(worker,'stage','initialization'),code='base_backend',
            command_may_have_been_sent=bool(worker and worker.sent),physical_stop_verified=False,stop_command_sent=bool(worker and worker.stop_sent)).to_dict()}
    finally:
        if worker:
            worker.node.destroy_node();worker.rclpy.shutdown()
    print(json.dumps(report,allow_nan=False))


if __name__=='__main__':main()

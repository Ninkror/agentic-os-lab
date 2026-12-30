"""Machine navigation clients. Never launches ROS or implements path planning."""
import json,math,sys,time,uuid
from agentic.adapters.ros.base_worker import Worker,Failure
from agentic.adapters.navigation import parking_target,target_pose,navigation_result,navigation_check_result
from agentic.limits import value as limit


class Navigator(Worker):
    def __init__(self,payload,session=None):
        super().__init__(payload,session=session)
        if payload.get('navigation_driver')=='orbit':
            from orbit_navigation.action import Navigate as NavigateToPose
        else:
            from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from tf2_ros import Buffer,TransformListener
        self.goal_type=NavigateToPose
        self.client=None if payload.get('mode')=='plan' else ActionClient(self.node,NavigateToPose,payload['navigation_action'])
        if session is None:self.buffer=Buffer();self.listener=TransformListener(self.buffer,self.node)
        else:self.buffer=session.tf_buffer();self.listener=None
        self.goal_future=None;self.handle=None;self.result_future=None
        self.goal_id=None;self.terminal=False;self.feedback={}

    def wait(self,future,deadline,on_update=None):
        while not future.done():
            if self.interrupted:raise Failure('base_cancelled','Navigation interrupted')
            if time.monotonic()>=deadline:raise Failure('navigation_timeout','Navigation exceeded timeout_s',{'timeout_s':self.p['timeout_s'],'feedback':self.feedback})
            self.rclpy.spin_once(self.node,timeout_sec=.05)
            if not future.done() and on_update is not None and on_update() is False:return None
        return future.result()

    def pose(self):
        deadline=time.monotonic()+limit('ros.discovery_seconds')
        while True:
            try:
                transform=self.buffer.lookup_transform(self.p['navigation_frame'],self.p['base_frame'],self.rclpy.time.Time())
                q=transform.transform.rotation;p=transform.transform.translation
                if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) or not .95<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.05:
                    raise Failure('navigation_frame','Invalid navigation TF')
                return {'frame_id':self.p['navigation_frame'],'child_frame_id':self.p['base_frame'],
                        'position_m':[p.x,p.y,p.z],'yaw_rad':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
            except Failure:raise
            except Exception:
                if time.monotonic()>=deadline:raise Failure('navigation_frame','No navigation-frame to chassis TF',{'frame':self.p['navigation_frame'],'chassis':self.p['base_frame']}) from None
                if self.interrupted:raise Failure('base_cancelled','Navigation interrupted before goal dispatch')
                self.rclpy.spin_once(self.node,timeout_sec=.05)

    def receive_feedback(self,message):
        value=message.feedback
        self.feedback={'distance_remaining_m':float(value.distance_remaining),'number_of_recoveries':int(value.number_of_recoveries)}

    def cancel_goal(self):
        """Cancel our own goal, including a request interrupted before its acceptance."""
        if self.terminal or self.goal_future is None:return
        from action_msgs.srv import CancelGoal
        cancel_client=self.node.create_client(CancelGoal,self.p['navigation_action']+'/_action/cancel_goal')
        deadline=time.monotonic()+max(.5,limit('runtime.cleanup_seconds')-1.0)
        pending=None;next_request=0.
        try:
            while time.monotonic()<deadline:
                self.rclpy.spin_once(self.node,timeout_sec=.05)
                if self.handle is None and self.goal_future.done():
                    self.handle=self.goal_future.result()
                    if not self.handle.accepted:self.terminal=True;return
                    self.result_future=self.handle.get_result_async()
                if self.result_future is not None and self.result_future.done():self.terminal=True;return
                if time.monotonic()>=next_request and (pending is None or pending.done()) and cancel_client.service_is_ready():
                    request=CancelGoal.Request();request.goal_info.goal_id=self.goal_id
                    pending=cancel_client.call_async(request);next_request=time.monotonic()+.5
            raise Failure('navigation_cancel_unconfirmed','Navigation cancellation was not confirmed',{'navigation_action':self.p['navigation_action'],'goal_id':bytes(self.goal_id.uuid).hex(),'feedback':self.feedback})
        finally:self.node.destroy_client(cancel_client)

    def navigate(self):
        from unique_identifier_msgs.msg import UUID
        from action_msgs.msg import GoalStatus
        start=time.monotonic();deadline=start+self.p['timeout_s'];self.stage='navigation_discovery';checks=None
        try:
            if self.p.get('navigation_driver')=='orbit':
                from agentic.adapters.ros.orbit_client import navigate
                return navigate(self,start,deadline)
            if self.p.get('mode','execute')=='plan' or self.p.get('goal_candidates'):
                from agentic.adapters.ros.navigation_checks import GoalChecks
                self.stage='navigation_planning'
                initial=self.pose()
                candidates=self.p.get('goal_candidates') or [self.p]
                targets=[parking_target(initial,p) for p in candidates]
                checked=[];selected=None
                checks=GoalChecks(self,initial,deadline)
                selected,checked=checks.select(targets)
                if self.p.get('mode')=='plan':
                    return navigation_check_result(initial,targets,checked,selected,time.monotonic()-start)
                if selected is None:
                    raise Failure('navigation_goal_blocked','No candidate parking pose has a clear footprint and path',{'checked_candidates':checked})
            else:
                initial=self.pose();targets=[target_pose(initial,self.p['dx_m'],self.p['dy_m'],self.p['yaw_rad'])];selected=0
            if not self.p['enabled']:raise Failure('base_disabled','Base motion is disabled')
            discovery=min(deadline,time.monotonic()+limit('ros.discovery_seconds'))
            while not self.client.wait_for_server(timeout_sec=.05):
                if self.interrupted:raise Failure('base_cancelled','Navigation cancelled before goal dispatch')
                if time.monotonic()>=discovery:raise Failure('navigation_unavailable','Machine local navigation action is unavailable; start robot-local-navigation.service',{'action':self.p['navigation_action']})
            self.live_path=None
            if 'keepout' in targets[0]:
                from nav_msgs.msg import Path
                self.path_subscription=self.node.create_subscription(
                    Path,checks.namespace+'/plan',lambda msg:setattr(self,'live_path',msg),1)
            excluded=set()
            while selected is not None:
                target=targets[selected]
                goal=self.goal_type.Goal();goal.pose.header.frame_id=initial['frame_id'];goal.pose.header.stamp=self.node.get_clock().now().to_msg()
                goal.pose.pose.position.x,goal.pose.pose.position.y=target['position_m'][:2]
                goal.pose.pose.orientation.z=math.sin(target['yaw_rad']/2);goal.pose.pose.orientation.w=math.cos(target['yaw_rad']/2)
                self.goal_id=UUID(uuid=list(uuid.uuid4().bytes));self.terminal=False;self.handle=None;self.result_future=None;self.feedback={}
                if self.interrupted:raise Failure('base_cancelled','Navigation cancelled before goal dispatch')
                self.stage='navigation_goal';self.sent=True
                self.goal_future=self.client.send_goal_async(goal,feedback_callback=self.receive_feedback,goal_uuid=self.goal_id)
                self.handle=self.wait(self.goal_future,deadline)
                if not self.handle.accepted:self.terminal=True;raise Failure('navigation_rejected','Machine navigator rejected the target')
                self.result_future=self.handle.get_result_async();self.stage='navigation_execution'
                def update():
                    if checks is None:return True
                    blocked=checks.refresh() and not checks.parking_clear(target)[0]
                    if 'keepout' in target:
                        pose=self.pose();here=pose['position_m'][:2]
                        disc=target['keepout']
                        # Include one map cell for command latency as the chassis approaches the disc.
                        if checks.inside_keepout(pose,disc):
                            self.cancel_goal()
                            raise Failure('navigation_goal_blocked','Chassis approached the supplied keepout disc')
                        msg=self.live_path
                        if msg is not None:
                            self.live_path=None
                            sent=goal.pose.header.stamp;stamp=msg.header.stamp
                            if msg.header.frame_id==initial['frame_id'] and (stamp.sec,stamp.nanosec)>=(sent.sec,sent.nanosec):
                                points=[here]+[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
                                blocked=blocked or not checks.route_clear(target,points)
                    if blocked:
                        self.cancel_goal()  # Drain this goal before selecting a different parking pose.
                        return False
                    return True
                result=self.wait(self.result_future,deadline,on_update=update);self.terminal=True
                if result is not None and result.status==GoalStatus.STATUS_SUCCEEDED:
                    return navigation_result(initial,target,self.pose(),time.monotonic()-start)
                if checks is not None:
                    checks.refresh()
                    if result is not None and result.status==GoalStatus.STATUS_ABORTED:checks.reload()
                    if result is None or (result.status==GoalStatus.STATUS_ABORTED and not checks.parking_clear(target)[0]):
                        excluded.add(selected);checks.initial=self.pose();self.stage='navigation_replanning'
                        selected,rechecked=checks.select(targets,excluded);checked.extend(rechecked)
                        continue
                raise Failure('navigation_failed','Machine navigator did not reach the goal',{'action_status':result.status,'feedback':self.feedback,'target':target})
            raise Failure('navigation_goal_blocked','No remaining candidate parking pose is reachable on the updated costmap',{'checked_candidates':checked})
        finally:
            try:
                self.cancel_goal()
                if checks is not None:checks.close()
            finally:
                if self.sent:
                    self.publisher=self.node.create_publisher(self.Twist,self.p['cmd_vel_topic'],1)
                    self.zero()


def main():
    worker=None
    try:
        payload=json.load(sys.stdin);worker=Navigator(payload)
        report={'ok':True,'result':worker.navigate()}
    except Exception as error:
        from agentic.sdk.errors import failure
        report={'ok':False,'error':failure(error,layer='adapters.ros.navigation',stage=getattr(worker,'stage','initialization'),
            code='navigation_backend',command_may_have_been_sent=bool(worker and worker.sent),
            stop_command_sent=bool(worker and worker.stop_sent),physical_stop_verified=False).to_dict()}
    finally:
        if worker:worker.node.destroy_node();worker.rclpy.shutdown()
    print(json.dumps(report,allow_nan=False))


if __name__=='__main__':main()

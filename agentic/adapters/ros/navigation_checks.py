"""Read-only Nav2 clients and its shipped footprint checker; no navigation startup."""
from agentic.adapters.navigation import path_clear, path_metrics, target_pose
import json
import math
from types import SimpleNamespace


class GoalChecks:
    def __init__(self, worker, initial, deadline):
        from nav2_msgs.srv import GetCostmap
        from nav2_msgs.msg import Costmap
        from rcl_interfaces.srv import GetParameters
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        from geometry_msgs.msg import Polygon, Point32
        from nav2_simple_commander.costmap_2d import PyCostmap2D
        from nav2_simple_commander.footprint_collision_checker import FootprintCollisionChecker
        self.worker, self.initial, self.deadline = worker, initial, deadline
        self.costmap_service_type=GetCostmap
        self.namespace = worker.p['navigation_action'].rsplit('/', 1)[0]
        self.clients = [];self.service_clients={}
        self.action_type = ComputePathToPose
        session = getattr(worker, 'session', None)
        action_name = self.namespace + '/compute_path_to_pose'
        if session is None:
            self.planner = ActionClient(worker.node, ComputePathToPose, action_name)
        else:
            if action_name not in session.actions:
                session.actions[action_name] = ActionClient(worker.node, ComputePathToPose, action_name)
            self.planner = session.actions[action_name]
        self.maps = {};self.map_stamps={};self.map_streams={};self.subscriptions=[]
        self.map_types=(PyCostmap2D,FootprintCollisionChecker)
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        for kind in ('local', 'global'):
            name = self.namespace + '/' + kind + '_costmap'
            if session is not None:
                stream=session.observe(Costmap,name+'/costmap_raw',qos)
            else:
                stream=SimpleNamespace(latest=None)
                def receive(message,state=stream):state.latest=message
                self.subscriptions.append(worker.node.create_subscription(Costmap,name+'/costmap_raw',receive,qos))
            self.map_streams[kind]=stream
            client = self.service_client(GetCostmap, name + '/get_costmap')
            message = self.read_service(client, GetCostmap.Request(), name + '/get_costmap').map
            self.set_map(kind,message)
        client = self.service_client(GetParameters,
            self.namespace + '/local_costmap/local_costmap/get_parameters')
        request = GetParameters.Request()
        request.names = ['footprint', 'footprint_padding']
        response = self.read_service(client, request,
            self.namespace + '/local_costmap/local_costmap/get_parameters')
        from agentic.adapters.ros.base_worker import Failure
        if len(response.values) != 2 or response.values[0].type != 4 or response.values[1].type != 3:
            raise Failure('navigation_configuration', 'Machine costmap footprint parameters unavailable')
        points = json.loads(response.values[0].string_value)
        padding = response.values[1].double_value
        self.footprint = Polygon()
        for x, y in points:
            self.footprint.points.append(Point32(x=float(x + math.copysign(padding, x) if x else x),
                                                y=float(y + math.copysign(padding, y) if y else y)))

    def service_client(self, service_type, name):
        session = getattr(self.worker, 'session', None)
        if session is not None:
            key = (service_type, name)
            if key not in session.clients:
                session.clients[key] = self.worker.node.create_client(service_type, name)
            return session.clients[key]
        key=(service_type,name)
        if key not in self.service_clients:
            client=self.worker.node.create_client(service_type,name)
            self.clients.append(client);self.service_clients[key]=client
        return self.service_clients[key]

    def read_service(self, client, request, name):
        """Retry only a missing query response, using the existing ROS read policy."""
        import time
        from agentic.limits import value as limit
        from agentic.adapters.ros.reads import retry_read
        from agentic.adapters.ros.base_worker import Failure
        def once():
            future = None
            try:
                try:
                    self.ready(client)
                except Failure as error:
                    if error.code != 'navigation_unavailable':
                        raise
                    raise Failure('ros_service', 'Navigation query service unavailable: ' + name,
                                  {'service': name, 'stage': 'navigation_query'}) from error
                future = client.call_async(request)
                end = min(self.deadline, time.monotonic() + limit('ros.response_seconds'))
                try:
                    response = self.worker.wait(future, end)
                except Failure as error:
                    if error.code != 'navigation_timeout' or time.monotonic() >= self.deadline:
                        raise
                    raise Failure('ros_service', 'Navigation query response timed out: ' + name,
                                  {'service': name, 'stage': 'navigation_query',
                                   'response_timeout_s': limit('ros.response_seconds')}) from error
                if response is None:
                    raise Failure('ros_service', 'Navigation query returned no response: ' + name,
                                  {'service': name, 'stage': 'navigation_query'})
                return response
            finally:
                if future is not None and not future.done():
                    client.remove_pending_request(future)
                    future.cancel()
        return retry_read(once)

    def ready(self, client):
        import time
        from agentic.limits import value as limit
        from agentic.adapters.ros.base_worker import Failure
        end = min(self.deadline, time.monotonic() + limit('ros.discovery_seconds'))
        wait = client.wait_for_server if hasattr(client, 'wait_for_server') else client.wait_for_service
        while not wait(timeout_sec=.05):
            if self.worker.interrupted:
                raise Failure('base_cancelled', 'Navigation check interrupted')
            if time.monotonic() >= end:
                raise Failure('navigation_unavailable', 'Machine Nav2 planning/check interface unavailable')

    def set_map(self,kind,message):
        from agentic.adapters.ros.base_worker import Failure
        if message.header.frame_id != self.initial['frame_id']:
            raise Failure('navigation_frame','Costmap and navigation frame differ')
        view=SimpleNamespace(header=message.header,data=message.data,
            info=SimpleNamespace(width=message.metadata.size_x,height=message.metadata.size_y,
                resolution=message.metadata.resolution,origin=message.metadata.origin))
        grid_type,checker_type=self.map_types;grid=grid_type(view);checker=checker_type();checker.setCostmap(grid)
        self.maps[kind]=(grid,checker)
        stamp=message.header.stamp;self.map_stamps[kind]=(stamp.sec,stamp.nanosec)

    def refresh(self):
        changed=False
        for kind,state in self.map_streams.items():
            message=state.latest
            if message is None:continue
            stamp=message.header.stamp
            if (stamp.sec,stamp.nanosec)>self.map_stamps[kind]:
                self.set_map(kind,message);changed=True
        return changed

    def reload(self):
        # A controller may abort before its next raw map publication arrives.
        for kind in ('local','global'):
            name=self.namespace+'/'+kind+'_costmap/get_costmap'
            client=self.service_client(self.costmap_service_type,name)
            self.set_map(kind,self.read_service(client,self.costmap_service_type.Request(),name).map)

    def footprint_clear(self,target):return self.footprint_evaluation(target)[:2]

    def footprint_evaluation(self, target):
        x, y = target['position_m'][:2]
        # Use the local grid's configured unknown-space policy when it covers the whole footprint.
        for kind in ('local', 'global'):
            grid, checker = self.maps[kind]
            c, s = math.cos(target['yaw_rad']), math.sin(target['yaw_rad'])
            vertices = [(x+c*p.x-s*p.y, y+s*p.x+c*p.y) for p in self.footprint.points]
            def inside(a, b):
                mx, my = grid.worldToMap(a, b)
                return (mx is not None and my is not None and
                        0 <= mx < grid.getSizeInCellsX() and 0 <= my < grid.getSizeInCellsY())
            if any(not inside(a, b) for a, b in vertices):
                continue
            center = grid.worldToMap(x, y)
            if not inside(x, y):
                continue
            if int(grid.getCostXY(*center)) >= 253:
                return False, 'goal_in_blocked_costmap_cell',254,253
            cost = checker.footprintCostAtPose(x, y, target['yaw_rad'], self.footprint)
            return cost < 254, None if cost < 254 else 'goal_footprint_collision_or_unknown',float(cost),int(grid.getCostXY(*center))
        return False, 'goal_outside_costmap',255,255

    def sweep_radius(self):
        return max(math.hypot(p.x,p.y) for p in self.footprint.points)

    def route_clear(self,target,points):
        return 'keepout' not in target or path_clear(points,target['keepout'],self.sweep_radius())

    def inside_keepout(self,pose,disc):
        # Full rotation clearance, plus a one-cell buffer around the current oriented body.
        x,y,r=disc
        a,b=pose['position_m'][:2]
        if math.hypot(x-a,y-b)<=self.sweep_radius()+r:return True
        c,s=math.cos(pose['yaw_rad']),math.sin(pose['yaw_rad'])
        dx=abs((x-a)*c+(y-b)*s)-max(abs(p.x) for p in self.footprint.points)
        dy=abs((y-b)*c-(x-a)*s)-max(abs(p.y) for p in self.footprint.points)
        return math.hypot(max(0,dx),max(0,dy))<=r+self.maps['local'][0].getResolution()

    def turn_clear(self,target):
        # RPP can arrive from a different heading before turning in place.
        x,y=target['position_m'][:2]
        radius=self.sweep_radius()
        for key in ('local','global'):
            grid=self.maps[key][0]
            step=grid.getResolution()
            mx,my=grid.worldToMap(x,y)
            n=math.ceil(radius/step)+1
            if mx is None or my is None or min(mx,my)<n or mx+n>=grid.size_x or my+n>=grid.size_y:continue
            cells=grid.costmap.reshape(grid.size_y,grid.size_x)[my-n:my+n+1,mx-n:mx+n+1]
            rows,cols=(cells>=254).nonzero()
            for row,col in zip(rows,cols):
                # Closest point in each occupied grid square.
                dx=abs(grid.origin_x+(mx-n+col+.5)*step-x)
                dy=abs(grid.origin_y+(my-n+row+.5)*step-y)
                if math.hypot(max(0,dx-step/2),max(0,dy-step/2))<=radius:return False
            return True
        return False

    def parking_clear(self,target):
        clear,reason=self.footprint_clear(target)
        if not clear:return False,reason
        if not self.route_clear(target,[target['position_m'][:2]]):
            return False,'goal_overlaps_keepout'
        distance=target.get('approach_m',0.)
        if distance:
            if not self.turn_clear(target):return False,'turn_sweep_occupied'
            # Test the straight final corridor at map resolution. No motion here.
            resolution=self.maps['local'][0].getResolution()
            steps=math.ceil(distance/resolution)
            for i in range(1,steps+1):
                pose=target_pose(target,distance*i/steps,0.,0.)
                if not self.footprint_clear(pose)[0]:return False,'approach_occupied'
            if 'keepout' in target:
                x,y,r=target['keepout']
                a,b=target['position_m'][:2]
                c,s=math.cos(target['yaw_rad']),math.sin(target['yaw_rad'])
                forward=(x-a)*c+(y-b)*s
                lateral=abs((y-b)*c-(x-a)*s)
                nose=max(p.x for p in self.footprint.points)
                width=max(abs(p.y) for p in self.footprint.points)
                if lateral<=width+r and 0<=forward<=nose+distance+r:
                    return False,'approach_overlaps_keepout'
        return True,None

    def select(self,targets,excluded=()):
        self.refresh()
        checked=[];ranked=[]
        for index in sorted(range(len(targets)),key=lambda i:not targets[i].get('preferred')):
            if index in excluded:continue
            target=targets[index]
            ok,reason=self.parking_clear(target)
            if not ok:
                checked.append(dict(index=index,footprint_clear=False,path_found=False,reason=reason))
                continue
            result=self.check(target)
            checked.append({'index':index,**result})
            if not result['path_found']:continue
            if target.get('preferred'):return index,checked
            # Include turning travel at the footprint edge, in metres.
            score=result['path_length_m']+self.sweep_radius()*result['turn_rad']
            ranked.append((score,result['footprint_cost'],result['center_cost'],index))
        return (min(ranked)[-1] if ranked else None),checked

    def check(self, target):
        from action_msgs.msg import GoalStatus
        self.refresh()
        clear, reason, cost, center = self.footprint_evaluation(target)
        if not clear:
            return {'footprint_clear': False, 'path_found': False, 'reason': reason}
        self.ready(self.planner)
        goal = self.action_type.Goal()
        goal.use_start = True
        for pose, value in ((goal.start, self.initial), (goal.goal, target)):
            pose.header.frame_id = self.initial['frame_id']
            pose.header.stamp = self.worker.node.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = value['position_m'][:2]
            pose.pose.orientation.z = math.sin(value['yaw_rad']/2)
            pose.pose.orientation.w = math.cos(value['yaw_rad']/2)
        handle = self.worker.wait(self.planner.send_goal_async(goal), self.deadline)
        if not handle.accepted:
            return {'footprint_clear': True, 'path_found': False, 'reason': 'planner_rejected'}
        try:
            response = self.worker.wait(handle.get_result_async(), self.deadline)
        except BaseException:
            handle.cancel_goal_async()  # Only the read-only planner request, never a motion goal.
            raise
        found = response.status == GoalStatus.STATUS_SUCCEEDED and bool(response.result.path.poses)
        if not found:return dict(footprint_clear=True,path_found=False,reason='no_path')
        points=[self.initial['position_m'][:2]]
        points.extend((p.pose.position.x,p.pose.position.y) for p in response.result.path.poses)
        points.append(target['position_m'][:2])
        if not self.route_clear(target,points):
            return dict(footprint_clear=True,path_found=False,reason='path_crosses_keepout')
        length,turn=path_metrics(points,self.initial['yaw_rad'],target['yaw_rad'])
        return dict(footprint_clear=True,path_found=True,reason=None,footprint_cost=cost,
                    center_cost=center,path_length_m=length,turn_rad=turn)

    def close(self):
        for client in self.clients:
            self.worker.node.destroy_client(client)
        for subscription in self.subscriptions:self.worker.node.destroy_subscription(subscription)
        if getattr(self.worker, 'session', None) is None:self.planner.destroy()

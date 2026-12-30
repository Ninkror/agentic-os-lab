"""Relative-goal/result conversion only. Path planning belongs to machine ROS."""
import math


def target_pose(initial, dx_m, dy_m, yaw_rad):
    x,y=initial['position_m'][:2];yaw=initial['yaw_rad'];c,s=math.cos(yaw),math.sin(yaw)
    return {'position_m':[x+c*dx_m-s*dy_m,y+s*dx_m+c*dy_m,0.],
            'yaw_rad':math.atan2(math.sin(yaw+yaw_rad),math.cos(yaw+yaw_rad))}


def navigation_result(initial,target,final,elapsed_s,*,simulated=False):
    return {'simulated':simulated,'command_completed':True,'stop_command_sent':True,'physical_stop_verified':False,
            'elapsed_s':elapsed_s,'frame_id':initial['frame_id'],'chassis_frame_id':initial['child_frame_id'],
            'target_reached':True,'arrival_checked':True,'initial_position_m':initial['position_m'],
            'target_position_m':target['position_m'],'final_position_m':final['position_m'],
            'initial_yaw_rad':initial['yaw_rad'],'target_yaw_rad':target['yaw_rad'],'final_yaw_rad':final['yaw_rad'],
            'position_error_m':math.dist(final['position_m'][:2],target['position_m'][:2]),
            'yaw_error_rad':math.atan2(math.sin(target['yaw_rad']-final['yaw_rad']),math.cos(target['yaw_rad']-final['yaw_rad'])),
            'obstacle_avoidance':'synthetic' if simulated else 'lidar_2d','navigation_status':'succeeded'}


def navigation_check_result(initial,targets,checked,selected,elapsed_s,*,simulated=False):
    target=targets[selected if selected is not None else 0]
    return {**navigation_result(initial,target,initial,elapsed_s,simulated=simulated),
            'command_completed':False,'stop_command_sent':False,'target_reached':False,'arrival_checked':False,
            'navigation_status':'feasible' if selected is not None else 'blocked','plan_only':True,
            'selected_index':selected,'checked_candidates':checked}


def parking_target(initial, candidate):
    target=target_pose(initial, *(candidate[k] for k in ('dx_m','dy_m','yaw_rad')))
    if 'keepout' in candidate:
        x,y,r=candidate['keepout']
        center=target_pose(initial,x,y,0.)['position_m']
        target['keepout']=(*center[:2],r)
    target['preferred']=candidate.get('preferred',False)
    target['approach_m']=candidate.get('approach_m',0.)
    return target


def path_clear(points, disc, radius):
    # Segment distances also catch collisions between sparse planner waypoints.
    x,y,r=disc
    for (a,b),(c,d) in zip(points,points[1:]):
        u,v=c-a,d-b
        t=min(1.,max(0.,((x-a)*u+(y-b)*v)/(u*u+v*v or 1.)))
        if math.hypot(a+t*u-x,b+t*v-y)<=radius+r:return False
    return all(math.hypot(a-x,b-y)>radius+r for a,b in points)


def path_metrics(points, start_yaw, end_yaw):
    length=turn=0.
    heading=start_yaw
    for (x,y),(a,b) in zip(points,points[1:]):
        step=math.hypot(a-x,b-y)
        if step<1e-6:continue
        length+=step
        direction=math.atan2(b-y,a-x)
        turn+=abs(math.remainder(direction-heading,2*math.pi))
        heading=direction
    return length,turn+abs(math.remainder(end_yaw-heading,2*math.pi))

"""Audited robot dependencies; backend channels are separate from device state.

State readers share stationary device leases. Servo reads and vendor kinematics
remain serialized on their own ROS channels. No policy starts/stops ROS nodes.
"""
from agentic.kernel.requests import ResourceClaim as Claim,ResourceUsage


class RobotResources:
    def __init__(self,simulated=False):
        self.simulated=simulated
        self.prefix='mock.' if simulated else 'robot.'

    def state(self,name,mode='shared'):return Claim(self.prefix+name,mode)
    def feedback(self):return () if self.simulated else (Claim('ros.servo_bus','capacity'),)
    def kinematics(self):return () if self.simulated else (Claim('ros.kinematics','capacity'),)
    def stationary(self):return tuple(self.state(n) for n in ('arm','gripper','base'))

    def usage(self,method,params):
        if method in ('get_status','get_model'):return ResourceUsage(())
        if method=='lidar_scan':return ResourceUsage((self.state('lidar'),*((Claim('ros.tf','shared'),) if not self.simulated else ())))
        if method=='base_get_state':return ResourceUsage(() if self.simulated else (Claim('ros.odom','shared'),))
        # The adapter interrupts/drains its own drive before sending zero. No lease
        # here: stop must remain available while base is held or quarantined.
        if method=='base_stop':return ResourceUsage(())
        if method=='base_navigate_by':
            return ResourceUsage((self.state('base','shared' if params.get('mode')=='plan' else 'exclusive'),self.state('lidar'),*((Claim('ros.tf','shared'),) if not self.simulated else ())))
        if method in ('base_drive','base_move_by','base_rotate_by'):
            return ResourceUsage((self.state('base','exclusive'),))
        if method=='base_move_simulated':
            return ResourceUsage((self.state('base','exclusive'),),() if self.simulated else (self.prefix+'base',))
        if method=='camera_capture':return ResourceUsage((self.state('camera'),))
        if method=='camera_capture_point_cloud':
            return ResourceUsage((self.state('camera'),*self.feedback(),
                                  *(self.kinematics() if params.get('frame','sensor')=='base' else ())))
        if method in ('frame_transform_points','frame_project_xy'):
            if params.get('source_frame')==params.get('target_frame'):return ResourceUsage(())
            return ResourceUsage((Claim('ros.tf','shared'),) if not self.simulated else ())
        if method=='arm_forward_kinematics':return ResourceUsage(self.kinematics())
        if method in ('joint_get_state','gripper_get_state'):
            # The current worker reads all six servos even for gripper_get_state.
            return ResourceUsage(self.feedback())
        if method in ('arm_get_pose','arm_inverse_kinematics'):
            return ResourceUsage((*self.feedback(),*self.kinematics()))
        if method in ('arm_move_to','arm_move_by'):
            return ResourceUsage((self.state('arm','exclusive'),*self.feedback(),*self.kinematics()),() if self.simulated else (self.prefix+'arm',))
        if method=='joint_set_pulses':targets=set(params['pulses'])
        elif method=='joint_offset_pulse':targets={str(params['joint_id'])}
        elif method=='gripper_set_opening':targets={'10'}
        else:raise ValueError('No robot resource policy: '+method)
        arm=bool(targets-{'10'});gripper='10' in targets
        resources=tuple(self.state(n,'exclusive') for n,changed in (('arm',arm),('gripper',gripper)) if changed)+self.feedback()
        uncertain=tuple(self.prefix+n for n,changed in (('arm',arm),('gripper',gripper)) if changed and not self.simulated)
        return ResourceUsage(resources,uncertain)

    def envelope(self,method):
        # Every possible argument-dependent claim is published; actual claims are
        # resolved from validated arguments and frozen before queue admission.
        variants={'joint_set_pulses':[{'pulses':{'1':500}},{'pulses':{'10':500}},{'pulses':{'1':500,'10':500}}],
                  'joint_offset_pulse':[{'joint_id':1},{'joint_id':10}],
                  'camera_capture_point_cloud':[{'frame':'sensor'},{'frame':'base'}],
                  'frame_transform_points':[{'source_frame':'a','target_frame':'a'},{'source_frame':'a','target_frame':'b'}],
                  'frame_project_xy':[{'source_frame':'a','target_frame':'a'},{'source_frame':'a','target_frame':'b'}]}
        demands={};uncertain=set()
        for params in variants.get(method,[{}]):
            usage=self.usage(method,params);uncertain.update(usage.uncertain)
            for demand in usage.resources:
                old=demands.get(demand.name)
                if old is None or demand.mode=='exclusive':demands[demand.name]=demand
        return ResourceUsage(tuple(demands.values()),tuple(sorted(uncertain)))

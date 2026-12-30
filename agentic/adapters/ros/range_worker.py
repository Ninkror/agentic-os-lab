"""Lidar/TF sampling only. No actuator publishers, services or imports."""
import json,sys,time,math,uuid
from agentic.limits import value as limit

def capture(p,session=None):
    import rclpy
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import Buffer,TransformListener
    if session is None:
        rclpy.init();node=rclpy.create_node('agentic_range_'+uuid.uuid4().hex[:8])
    else:node=session.node
    latest=[];buffer=session.tf_buffer() if session else Buffer();listener=None if session else TransformListener(buffer,node)
    stream=session.observe(LaserScan,p['topic'],qos_profile_sensor_data) if session else None
    sub=stream.subscription if stream else node.create_subscription(LaserScan,p['topic'],lambda m:latest.append(m),qos_profile_sensor_data)
    try:
        deadline=time.monotonic()+limit('sensor.capture_seconds')
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if stream and stream.latest is not None:latest[:]=[stream.latest]
            if not latest:continue
            m=latest[-1];latest[:]=[m];stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
            if not -.1<=time.time()-stamp<=limit('sensor.max_age_seconds'):continue
            if not len(m.ranges)>0 or not all(math.isfinite(v) for v in (m.angle_min,m.angle_increment,m.range_min,m.range_max)) or m.angle_increment==0 or not 0<=m.range_min<m.range_max:
                raise ValueError('Malformed laser scan')
            try:t=(session.lookup_transform(p['frame'],m.header.frame_id) if session else buffer.lookup_transform(p['frame'],m.header.frame_id,rclpy.time.Time())).transform
            except Exception:continue
            q=t.rotation;v=t.translation
            if not all(math.isfinite(a) for a in (q.x,q.y,q.z,q.w,v.x,v.y,v.z)) or not .95<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.05:raise ValueError('Invalid laser transform')
            # Full quaternion rotation; ranges retain sensor-origin distances.
            def rotate(x,y):
                return ((1-2*(q.y*q.y+q.z*q.z))*x+2*(q.x*q.y-q.z*q.w)*y,
                        2*(q.x*q.y+q.z*q.w)*x+(1-2*(q.x*q.x+q.z*q.z))*y,
                        2*(q.x*q.z-q.y*q.w)*x+2*(q.y*q.z+q.x*q.w)*y)
            bearings=[];ranges=[];points=[]
            for i,r in enumerate(m.ranges):
                a=m.angle_min+i*m.angle_increment;d=rotate(math.cos(a),math.sin(a))
                bearings.append(math.atan2(d[1],d[0]));valid=math.isfinite(r) and m.range_min<=r<=m.range_max
                ranges.append(float(r) if valid else None)
                points.append([d[0]*r+v.x,d[1]*r+v.y,d[2]*r+v.z] if valid else None)
            result={'simulated':False,'frame_id':p['frame'],'sensor_frame_id':m.header.frame_id,'acquired_at':stamp,'age_s':max(0.,time.time()-stamp),'range_min_m':float(m.range_min),'range_max_m':float(m.range_max),'bearings_rad':bearings,'ranges_m':ranges,'points_m':points}
            return {'ok':True,'result':result}
        return {'ok':False,'error':{'code':'range_unavailable','message':'No fresh lidar scan with a valid chassis transform'}}
    except Exception as error:
        from agentic.sdk.errors import failure
        return {'ok':False,'error':failure(error,layer='adapters.ros.range',stage='capture',code='range_invalid').to_dict()}
    finally:
        if session is None:node.destroy_node();rclpy.shutdown()

def main():print(json.dumps(capture(json.load(sys.stdin)),allow_nan=False))

if __name__=='__main__':main()

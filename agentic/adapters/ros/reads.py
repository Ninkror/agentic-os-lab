"""Small retries for read-only ROS I/O; never wrap a motion command."""
import time
from contextvars import ContextVar
from agentic.deadlines import remaining
_active=ContextVar('ros_read_retry',default=False)

def retry_read(read, pause=None):
    # A cloud read can include servo/service reads: five attempts total, not 5 x 5.
    if _active.get():return read()
    token=_active.set(True)
    try:
        for attempt in range(5):
            try:return read()
            except Exception as error:
                code=getattr(error,'code',None);details=getattr(error,'details',None) or {}
                transient=code in ('servo_feedback','camera_timeout','cloud_timeout','stale_observation',
                    'arm_moving','transform_unavailable','range_unavailable','ros_unavailable')
                if code=='ros_service':transient=not any(word in str(getattr(error,'message',error)).lower() for word in ('rejected','invalid','configuration','format'))
                if code=='base_odometry':transient=details.get('reason') in ('missing','stale')
                budget=remaining()
                if not transient or attempt==4 or (budget is not None and budget<=.2):raise
                (pause or time.sleep)(.2)
    finally:_active.reset(token)

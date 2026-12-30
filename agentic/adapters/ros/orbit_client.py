"""Translate an SDK goal to the machine's independent orbit service and action."""
import math
import time
import uuid

from agentic.adapters.navigation import navigation_check_result, navigation_result, parking_target
from agentic.adapters.ros.base_worker import Failure
from agentic.limits import value as limit


# Only a terminal, target-specific refusal permits another parking pose.
RESELECT = {'goal_occupied', 'approach_occupied', 'goal_overlaps_keepout',
            'approach_overlaps_keepout', 'orbit_blocked'}


def message(target):
    from orbit_navigation.msg import ParkingPose
    item = ParkingPose()
    item.pose.x, item.pose.y = map(float, target['position_m'][:2])
    item.pose.theta = float(target['yaw_rad'])
    item.approach = float(target['approach_m'])
    item.preferred = target['preferred']
    if 'keepout' in target:
        item.has_keepout = True
        item.keepout.x, item.keepout.y, item.radius = map(float, target['keepout'])
    return item


def ready(worker, wait, deadline):
    end = min(deadline, time.monotonic()+limit('ros.discovery_seconds'))
    while not wait(timeout_sec=.05):
        if worker.interrupted:
            raise Failure('base_cancelled', 'Navigation interrupted before dispatch')
        if time.monotonic() >= end:
            raise Failure('navigation_unavailable', 'Orbit navigation service is unavailable')


def preview(worker, items, deadline):
    from orbit_navigation.srv import Preview
    name = worker.p['navigation_action'].rsplit('/', 1)[0]+'/preview'
    session = worker.session
    key = (Preview, name)
    if session and key in session.clients:
        client = session.clients[key]
    else:
        client = worker.node.create_client(Preview, name)
        if session:
            session.clients[key] = client
    try:
        ready(worker, client.wait_for_service, deadline)
        request = Preview.Request(frame_id=worker.p['navigation_frame'], targets=items)
        result = worker.wait(client.call_async(request), deadline)
        if result.error:
            raise Failure('navigation_preview', result.error)
        checked = [dict(index=i, footprint_clear=r.footprint_clear, path_found=r.path_found,
                        reason=r.reason or None, path_length_m=r.path_length_m, turn_rad=r.turn_rad)
                   for i, r in enumerate(result.checks)]
        index = result.selected_index
        if len(checked) != len(items) or not -1 <= index < len(items) or (index >= 0 and not checked[index]['path_found']):
            raise Failure('navigation_preview', 'Invalid orbit preview result')
        return (None if index == -1 else index), checked
    finally:
        if not session:
            worker.node.destroy_client(client)


def navigate(worker, start, deadline):
    from action_msgs.msg import GoalStatus
    p = worker.p
    # Project once. Each preview uses the machine's current pose and scan,
    # but the alternative poses and keepout stay fixed in the original frame.
    initial = worker.pose()
    targets = [parking_target(initial, goal) for goal in p.get('goal_candidates') or [p]]
    items = [message(t) for t in targets]
    selected = next((i for i, t in enumerate(items) if t.preferred), None)
    checked = []
    if p['mode'] == 'plan' or (len(items) > 1 and selected is None):
        worker.stage = 'navigation_planning'
        selected, checked = preview(worker, items, deadline)
        if p['mode'] == 'plan':
            return navigation_check_result(initial, targets, checked, selected, time.monotonic()-start)
        if selected is None:
            raise Failure('navigation_goal_blocked', 'No reachable parking pose', {'checked_candidates':checked})
    elif selected is None:
        selected = 0

    if not p['enabled']:
        raise Failure('base_disabled', 'Base motion is disabled')
    checks = {row['index']:row for row in checked}
    attempted = set()
    while True:
        response = dispatch(worker, initial['frame_id'], items[selected], deadline)
        target = targets[selected]
        attempted.add(selected)
        reason = response.result.error
        if response.status == GoalStatus.STATUS_SUCCEEDED and not reason:
            pose = response.result.final_pose
            if not all(map(math.isfinite, (pose.x, pose.y, pose.theta))):
                raise Failure('navigation_frame', 'Invalid final orbit pose')
            final = dict(position_m=[pose.x, pose.y, 0.], yaw_rad=pose.theta)
            result = navigation_result(initial, target, final, time.monotonic()-start)
            if len(items) > 1:
                checks[selected] = dict(checks.get(selected, {}), index=selected, path_found=True,
                                        footprint_clear=True, reason=None, attempt=len(attempted))
                result.update(selected_index=selected, checked_candidates=[checks[i] for i in sorted(checks)])
            return result

        reason = reason or 'Orbit navigation failed'
        details = dict(feedback=worker.feedback, target=target, action_status=response.status)
        if len(items) == 1 or reason not in RESELECT or response.status != GoalStatus.STATUS_ABORTED:
            if len(attempted) > 1:
                details.update(selected_index=selected, checked_candidates=[checks[i] for i in sorted(checks)])
            code = 'navigation_goal_blocked' if reason.endswith(('occupied','blocked','keepout')) else 'navigation_failed'
            raise Failure(code, reason, details)
        checks[selected] = dict(index=selected, attempt=len(attempted), reason=reason,
                                path_found=False, footprint_clear=reason=='orbit_blocked')
        remaining = [i for i in range(len(items)) if i not in attempted]
        if not remaining:
            break
        worker.stage = 'navigation_replanning'
        check_dispatch(worker, deadline)
        index, rows = preview(worker, [items[i] for i in remaining], deadline)
        for i, row in zip(remaining, rows):
            checks[i] = dict(row, index=i)
        if index is None:
            break
        selected = remaining[index]
    details.update(selected_index=selected, checked_candidates=[checks[i] for i in sorted(checks)])
    raise Failure('navigation_goal_blocked', 'No remaining reachable parking pose', details)


def check_dispatch(worker, deadline):
    if worker.interrupted:
        raise Failure('base_cancelled', 'Navigation cancelled before dispatch')
    if time.monotonic() >= deadline:
        raise Failure('navigation_timeout', 'Navigation deadline expired before dispatch')


def dispatch(worker, frame, item, deadline):
    from unique_identifier_msgs.msg import UUID
    ready(worker, worker.client.wait_for_server, deadline)
    check_dispatch(worker, deadline)
    goal = worker.goal_type.Goal(frame_id=frame, target=item,
                                 timeout_s=deadline-time.monotonic())
    goal_id = UUID(uuid=list(uuid.uuid4().bytes))

    def feedback(msg):
        if worker.goal_id is not goal_id:
            return
        f = msg.feedback
        worker.feedback = dict(phase=f.phase, distance_remaining_m=f.distance_remaining,
                               heading_error_rad=f.heading_error)

    worker.goal_id = goal_id
    worker.terminal = False
    worker.goal_future = worker.handle = worker.result_future = None
    worker.feedback = {}
    worker.stage = 'navigation_goal'
    previously_sent = worker.sent
    worker.sent = True
    worker.goal_future = worker.client.send_goal_async(goal, feedback_callback=feedback, goal_uuid=worker.goal_id)
    worker.handle = worker.wait(worker.goal_future, deadline)
    if not worker.handle.accepted:
        worker.terminal = True
        worker.sent = previously_sent
        raise Failure('navigation_rejected', 'Orbit navigator rejected the goal')
    worker.stage = 'navigation_execution'
    worker.result_future = worker.handle.get_result_async()
    response = worker.wait(worker.result_future, deadline)
    worker.terminal = True
    return response

"""Single SDK-call scheduling, atomic resource admission and dependency outcomes."""
from agentic.kernel.deadlines import bounded
from agentic.deadlines import execution_deadline
import asyncio
import math
import time
import uuid
from agentic.sdk.errors import AgenticError,failure
from agentic.limits import current,Limits,exceeded
from agentic.kernel.operations import Operation, TERMINAL
from agentic.kernel.resources import Resources
from agentic.kernel.permissions import Permissions
from agentic.kernel.events import EventLog




class Scheduler:
    def __init__(self, registry, *, allow_motion=False, require_motion_confirmation=True, timeout=30, audit=None, policy="fifo", capacities=None, cleanup_timeout=8, queues=None, queue_timeout=None,limits=None):
        self.catalog, self.timeout = registry, timeout
        self.limits=limits or current()
        self.permissions = Permissions(allow_motion,require_motion_confirmation,timeout=self.limits.get("runtime.approval_seconds"))
        self.resources = Resources(policy=policy,capacities=capacities,queues=queues)
        self.admission=self.resources.admission;self.queue_timeout=queue_timeout
        self.cleanup_timeout=cleanup_timeout;self.on_event=None;self.group_for=lambda key:key
        self.operations, self.jobs, self.events = {}, {}, {}
        self.log = EventLog(audit)

    def record(self,op):
        self.log.record(op)
        if self.on_event:self.on_event(op)

    def submit(self, task_id, name, params, *, after=(), timeout=None, source_node=None, app_call=None, scope=None):
        maximum=self.limits.get('runtime.operations')
        if maximum and sum(op.task_id==task_id for op in self.operations.values())>=maximum:
            with self.limits.activate():raise exceeded('runtime.operations',maximum+1)
        capability = self.catalog.get(name)
        from agentic.sdk.schema import json_copy
        params = json_copy(capability.validate(params),code='arguments')
        supplied=set(params)
        if capability.parameter_resolver:params=capability.parameter_resolver(params)
        capability=capability.for_parameters(params)
        self.permissions.check(capability)
        from agentic.sdk.contracts import CONTRACTS
        contract=CONTRACTS.get(name)
        with self.limits.activate():duration=(contract.timeout(params) if contract else self.timeout)
        if timeout is not None:duration=min(duration,timeout) if duration else timeout
        if duration is not None and (isinstance(duration,bool) or not isinstance(duration,(int,float)) or not math.isfinite(duration) or duration<=0):
            raise AgenticError("arguments", "Invalid operation timeout")
        if not isinstance(after, (tuple, list)) or any(not isinstance(x, str) for x in after):
            raise AgenticError("arguments", "Dependencies must be operation IDs")
        for predecessor in after:
            if predecessor not in self.operations or self.operations[predecessor].task_id != task_id:
                raise AgenticError("dependency", "Dependency is missing or belongs to another task")
        usage=capability.usage(params)
        op = Operation(uuid.uuid4().hex, task_id, name, list(after))
        if capability.parameter_resolver:
            op.effective_parameters=params
            op.parameter_sources={key:'call' if key in supplied else 'adapter_default' for key in params}
        op.source_node=source_node;op.app_call=app_call;op.queue=capability.queue;op.kind=capability.kind
        op.owner={"session_id":self.group_for(task_id),"acb_id":task_id,"source":"sdk"}
        op.resource_claims=[c.describe() for c in usage.resources]
        op.uncertain_resources=list(usage.uncertain)
        op.approval = self.permissions.prepare(capability,params)
        self.operations[op.id] = op
        self.events[op.id] = asyncio.Event()
        self.permissions.request(op)
        self.record(op)
        self.jobs[op.id] = asyncio.create_task(self._run(op, capability, params, duration,scope,usage))
        return op.id

    async def _run(self, op, capability, params, timeout,scope,usage):
        async def execute():
            for dependency in op.dependencies:
                await self.events[dependency].wait()
                if self.operations[dependency].state != "succeeded":
                    op.state = "blocked"
                    op.error = {"code": "dependency_failed", "message": "Predecessor did not succeed"}
                    return
            op.ready_at=time.time()
            def waiting(reason):
                if op.waiting_reason!=reason:op.waiting_reason=reason;self.record(op)
            waiting('queue')
            async with self.admission.acquire(usage.resources,owner=op.task_id,group=self.group_for(op.task_id),
                scope=scope,queue=op.queue,key=op.id,on_wait=waiting,kind=op.kind,acb_id=op.task_id,source='sdk',wait_timeout=self.queue_timeout):
                try:
                    op.waiting_reason=None
                    op.state, op.started_at = "running", time.time()
                    op.queue_wait_s=op.started_at-op.ready_at
                    self.record(op)
                    from agentic.kernel.identity import identity
                    token=identity.set({'session':self.group_for(op.task_id),'source':op.task_id})
                    try:
                        with self.limits.activate(),execution_deadline(timeout):result = await bounded(capability.handler(**params),timeout)
                    finally:identity.reset(token)
                    op.result, op.state = capability.validate_result(result), "succeeded"
                except BaseException as error:
                    # Quarantine before releasing a lease, so another lane cannot dispatch
                    # between a failed physical command and its uncertainty being recorded.
                    if isinstance(error,AgenticError) and (error.details or {}).get('device_fault'):
                        self.resources.quarantine(op.uncertain_resources,error.message)
                    raise
        try:
            op.waiting_reason="approval" if op.state=="awaiting_approval" else "dependencies"
            await self.permissions.wait(op)
            await execute()
        except asyncio.TimeoutError:
            op.state,op.error='timed_out',AgenticError('timeout','Operation execution deadline exceeded',{'constraint_id':'operation.deadline','stage':'execution','effective_value':timeout,'capability':op.capability,'operation_id':op.id}).to_dict()
            if capability.motion and op.started_at is not None:op.error.setdefault('details',{}).update(stage='scheduler_timeout',command_may_have_been_sent=True)
        except asyncio.CancelledError:
            op.state, op.error = "cancelled", {"code": "cancelled", "message": "Task ended"}
            if capability.motion and op.started_at is not None:op.error['details']={'stage':'scheduler_cancelled','command_may_have_been_sent':True}
        except AgenticError as error:
            op.state,op.error="failed",failure(error,layer="kernel.scheduler",stage="operation",capability=op.capability,operation_id=op.id,source_node=op.source_node,app_id=op.app_call).to_dict()
        except Exception as error:
            op.state,op.error="failed",failure(error,layer="kernel.scheduler",stage="operation",capability=op.capability,operation_id=op.id,source_node=op.source_node).to_dict()
        finally:
            if capability.motion and op.started_at is not None and op.error and 'details' not in op.error:
                op.error['details']={'command_may_have_been_sent':True,'stage':'backend_failure_unknown'}
            op.waiting_reason=None
            op.finished_at = time.time()
            if op.started_at is not None:op.running_s=op.finished_at-op.started_at
            if op.cancel_requested_at is not None:op.cancellation_s=op.finished_at-op.cancel_requested_at
            self.events[op.id].set()
            self.record(op)

    def approve(self, task_id, operation_id, allow):
        self.get(task_id, operation_id)
        self.permissions.approve(self.operations[operation_id],allow)

    def get(self, task_id, operation_id):
        op = self.operations.get(operation_id)
        if op is None or op.task_id != task_id:
            raise AgenticError("not_found", "Operation does not belong to this task")
        return op.to_dict()

    async def close_task(self, task_id):
        operations=[op for op in self.operations.values() if op.task_id==task_id]
        jobs = [self.jobs[op.id] for op in operations]
        for operation,job in zip(operations,jobs):
            if not job.done():
                if operation.cancel_requested_at is None:operation.cancel_requested_at=time.time()
                job.cancel()
        pending=set()
        if jobs:
            _,pending=await asyncio.wait(jobs,timeout=self.cleanup_timeout)
        for op in operations:
            if self.jobs[op.id] in pending:
                op.waiting_reason='cleanup_pending'
                self.record(op)
            elif op.state not in TERMINAL:
                op.state,op.finished_at='cancelled',time.time()
                if op.cancel_requested_at is not None:op.cancellation_s=op.finished_at-op.cancel_requested_at
                op.error={'code':'cancelled','message':'Task ended before dispatch'}
                self.events[op.id].set();self.record(op)
        return not pending

    async def shutdown(self):
        for task_id in {op.task_id for op in self.operations.values()}:
            await self.close_task(task_id)

    def forget_task(self, task_id):
        for operation_id in [op.id for op in self.operations.values() if op.task_id == task_id]:
            if not self.jobs[operation_id].done():
                raise RuntimeError("Cannot forget a running operation")
            self.jobs.pop(operation_id)
            self.events.pop(operation_id)
            self.operations.pop(operation_id)
            self.permissions.forget(operation_id)

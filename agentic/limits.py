"""Resolved execution limits. The catalogue describes rules; it adds no gate.

Zero disables optional budgets. Hardware ranges and App parameters retain their
own authority and are included by describe(), rather than copied into this file.
"""
from contextlib import contextmanager
from contextvars import ContextVar
from copy import deepcopy
from dataclasses import dataclass
import math
from agentic.sdk.errors import AgenticError


@dataclass(frozen=True)
class Rule:
    default: float | int
    unit: str
    owner: str
    optional: bool = False
    legacy: str | None = None
    fixed: bool = False


RULES = {
    'protocol.message_bytes': Rule(8*1024*1024, 'bytes', 'protocol', fixed=True),
    'data.json_bytes': Rule(4*1024*1024, 'bytes', 'sdk.schema', fixed=True),
    'data.artifact_bytes': Rule(64*1024*1024, 'bytes', 'execution.apps'),
    'runtime.source_bytes': Rule(256*1024, 'bytes', 'execution.policy'),
    'runtime.ast_nodes': Rule(16384, 'nodes', 'execution.policy', True),
    'runtime.operations': Rule(0, 'calls/task', 'kernel.scheduler', True),
    'runtime.memory_bytes': Rule(0, 'bytes', 'execution.worker', True),
    'runtime.cpu_seconds': Rule(0, 'CPU seconds', 'execution.worker', True),
    'runtime.task_seconds': Rule(0, 'seconds', 'kernel.tasks', True, 'kernel.task_timeout'),
    'runtime.queue_seconds': Rule(0, 'seconds', 'kernel.admission', True, 'kernel.queue_timeout'),
    'runtime.cleanup_seconds': Rule(8, 'seconds', 'kernel.lifecycle', legacy='kernel.cleanup_timeout'),
    'runtime.operation_seconds': Rule(0, 'seconds', 'kernel.scheduler', True, 'kernel.call_timeout'),
    'runtime.max_tasks': Rule(0, 'tasks', 'kernel.tasks', True, 'kernel.max_tasks'),
    'runtime.max_workers': Rule(4, 'processes', 'kernel.tasks', legacy='kernel.max_workers'),
    'runtime.approval_seconds': Rule(0, 'seconds', 'kernel.permissions', True),
    'transport.connect_seconds': Rule(5, 'seconds', 'protocol.transport'),
    'transport.request_seconds': Rule(60, 'seconds', 'protocol.transport'),
    'model.request_seconds': Rule(60, 'seconds', 'adapters.llm', legacy='llm.timeout'),
    'model.max_pending': Rule(0, 'requests', 'kernel.models', True),
    'memory.max_facts': Rule(0, 'facts/scope', 'services.memory', True),
    'memory.transaction_seconds': Rule(5, 'seconds', 'services.memory'),

}


from agentic.adapters.control import PARAMETERS
RULES.update({name:Rule(default,unit,owner,legacy=path,fixed=name=='servo.duration_seconds') for name,(default,unit,owner,path) in PARAMETERS.items()})

class Limits:
    def __init__(self, raw=None, *, resolved=None):
        raw=raw or {}; self.values={}; self.sources={}
        overrides={}
        def flatten(value,prefix=''):
            for name,item in value.items():
                key=prefix+name
                if isinstance(item,dict):flatten(item,key+'.')
                else:overrides[key]=item
        flatten(raw.get('limits',{}))
        unknown=set(overrides)-set(RULES)
        if unknown:raise AgenticError('config','Unknown limits: '+', '.join(sorted(unknown)))
        for name,rule in RULES.items():
            value=rule.default;source='builtin'
            if rule.legacy:
                parts=rule.legacy.split('.');section=raw
                for part in parts[:-1]:section=section.get(part,{})
                if parts[-1] in section:value=section[parts[-1]];source=rule.legacy
            if name in overrides:
                if rule.fixed:raise AgenticError('config','Protocol limit is a versioned constant: '+name)
                value=overrides[name];source='limits.'+name
            if resolved and name in resolved:
                item=resolved[name]
                value=item['value'] if isinstance(item,dict) else item
                source=item.get('source','task_snapshot') if isinstance(item,dict) else 'task_snapshot'
            if value is None and rule.optional:value=0
            if type(value) not in (int,float) or not math.isfinite(value) or value<0 or (not rule.optional and value==0):
                raise AgenticError('config','Invalid limit '+name,{'constraint_id':name,'observed':value,'source':source})
            if rule.unit in ('bytes','nodes','calls/task','tasks','processes','plans','requests','facts/scope','pulse') and type(value) is not int:
                raise AgenticError('config','Limit must be integral: '+name)
            self.values[name]=value;self.sources[name]=source

    def get(self,name):
        value=self.values[name]
        return None if RULES[name].optional and value==0 else value

    def snapshot(self):return {name:{'value':number,'source':self.sources[name]} for name,number in self.values.items()}

    def describe(self):
        return {name:{'value':self.get(name),'unit':r.unit,'owner':r.owner,'source':self.sources[name],
                     'optional':r.optional,'fixed':r.fixed} for name,r in RULES.items()}

    @contextmanager
    def activate(self):
        token=_current.set(self)
        try:yield self
        finally:_current.reset(token)


_current=ContextVar('agentic_limits',default=None)
_defaults=None


def current():
    global _defaults
    if _defaults is None:_defaults=Limits()
    return _current.get() or _defaults


def value(name):return current().get(name)


def exceeded(name,observed,*,capability=None,stage='validation',expected=None):
    rule=RULES[name];effective=value(name) if expected is None else expected
    return AgenticError('limit_exceeded','Limit exceeded: '+name,{
        'constraint_id':name,'observed':observed,'effective_value':effective,'unit':rule.unit,
        'owner':rule.owner,'value_source':current().sources[name], 'stage':stage,'capability':capability})


def describe(config, catalog=None):
    from agentic.execution.apps import Apps
    apps=Apps(config.root,None)
    from agentic.sdk.contracts import CONTRACTS
    from agentic.kernel.queues import configuration
    from dataclasses import asdict
    from agentic.adapters.robot_profile import profile
    with config.limits.activate():contracts={name:contract.describe() for name,contract in CONTRACTS.items()}
    from agentic.adapters.control import base_profile
    return {'base_control':base_profile(config),'arm_control':config.robot.get('arm_control',{}),'feedback':config.robot.get('feedback',{}),'limits':config.limits.describe(), 'permissions':deepcopy(config.robot),
            'queues':{name:asdict(row) for name,row in configuration(config.kernel.get('queues'),config.kernel.get('scheduling','fifo')).items()},'device_effective':{**profile(config.ros.get('robot',{})),'workspace_enforced':config.ros.get('robot',{}).get('enforce_workspace',False)},'resource_capacities':config.kernel.get('resources',{}),
            'device':deepcopy(config.ros.get('robot',{})), 'base':deepcopy(config.ros.get('base',{})),
            'apps':{name:apps.configuration(name) for name in apps.entries},
            'contracts':contracts,
            'note':'Optional budgets set to zero are disabled; hardware and App values keep their own declared authority.'}


def explain(report):
    failures=[];nodes={n['id']:n for n in report.get('graph',{}).get('nodes',[])}
    if report.get('error'):failures.append({'level':'task','error':report['error']})
    for op in report.get('operations',[]):
        if op.get('error'):failures.append({'level':'operation','operation_id':op['id'],'capability':op['capability'],
            'app':op.get('app_call'),'source_node':op.get('source_node'),'script_line':nodes.get(op.get('source_node'),{}).get('line'),'error':op['error'],
            'resource_claims':op.get('resource_claims',[])})
    return {'task_id':report.get('task_id'),'state':report.get('state'),'root_error':next((f['error'] for f in failures if f['level']=='operation'),failures[0]['error'] if failures else None),'failures':failures,
            'constraints':report.get('resolved_constraints'), 'operations':len(report.get('operations',[]))}

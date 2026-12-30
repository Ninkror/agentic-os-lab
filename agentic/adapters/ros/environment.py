"""Explicit ROS setup chain and bounded read-only discovery in an isolated child."""
import asyncio
import json
import os
from pathlib import Path, PurePosixPath
import subprocess
import time
import threading
from agentic.deadlines import remaining
from agentic.sdk.errors import AgenticError,failure
from agentic.limits import value as limit

PROBE = '''import json
import time
import uuid
import rclpy
rclpy.init()
node = rclpy.create_node("agentic_probe_"+uuid.uuid4().hex[:12])
try:
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    own = (node.get_name(), node.get_namespace())
    nodes = sorted(set(tuple(item) for item in node.get_node_names_and_namespaces()) - {own})
    print(json.dumps({"backend":"ros", "simulated":False, "read_only":True, "nodes":nodes, "discovery_seconds":2.0}))
finally:
    node.destroy_node()
    rclpy.shutdown()
'''


class RosBackend:
    def __init__(self, config):
        self.config = config
        self._clients={};self._client_lock=threading.Lock()

    async def get_status(self):
        job=asyncio.create_task(asyncio.to_thread(self.probe))
        try:return await asyncio.shield(job)
        except asyncio.CancelledError:
            await asyncio.gather(job,return_exceptions=True)
            raise

    def probe(self):
        return self.run(PROBE)

    def run(self, program, payload=None, timeout=None, cancel_event=None):
        timeout=remaining(self.config.limits.get('ros.operation_seconds') if timeout is None else timeout)
        role=self.reusable_role(program,payload)
        if role:
            from agentic.adapters.ros.client_process import ClientProcess
            with self._client_lock:
                if role not in self._clients:
                    args,env=self.launch('from agentic.adapters.ros.session_worker import main;main('+repr(role)+')',timeout,reusable=True)
                    env['AGENTIC_CLIENT_PARENT']=str(os.getpid());env['RCUTILS_LOGGING_USE_STDOUT']='0'
                    self._clients[role]=ClientProcess(args,env,self.config.root/'var/log'/('ros-client-'+role+'.log'))
                client=self._clients[role]
            result=client.call(payload,self.config.limits.snapshot(),timeout,cancel_event)
            if not result['ok']:raise AgenticError(**result['error'])
            return result['result']
        args,env=self.launch(program,timeout)
        try:
            if cancel_event is None:
                runner = subprocess.run
            else:
                from agentic.adapters.ros.base_process import communicate
                runner = lambda args, **kw: communicate(args, env=kw['env'], input=kw['input'], timeout=kw['timeout'], cancel_event=cancel_event)
            done = runner(args,
                                  env=env, input=json.dumps(payload) if payload is not None else None,
                                  capture_output=True, text=True, timeout=timeout)
            if done.returncode:
                raise AgenticError('ros_unavailable','ROS worker exited unsuccessfully',{'stage':'worker_exit','returncode':done.returncode,'stderr':done.stderr[-8000:]})
            result = json.loads(done.stdout)
            if isinstance(result, dict) and "ok" in result:
                if not result["ok"]:
                    raise AgenticError(**result['error'])
                return result["result"]
            return result
        except (subprocess.TimeoutExpired, OSError, ValueError) as error:
            details={'command_may_have_been_sent':True,'stage':'worker_transport_unknown'} if isinstance(payload,dict) and payload.get('operation') in ('motion','command','drive','move','rotate','navigate') else None
            raise failure(error,layer='adapters.ros',stage=(details or {}).get('stage','worker_transport'),code='ros_unavailable',effective_timeout_s=timeout,command_may_have_been_sent=(details or {}).get('command_may_have_been_sent',False)) from error

    @staticmethod
    def reusable_role(program,payload):
        if not isinstance(payload,dict):return None
        if payload.get('operation')=='navigate' and payload.get('mode')=='plan' and program==Path(__file__).with_name('navigation_worker.py').read_text():
            return 'navigation_plan'
        candidates={'robot':'robot_worker.py','camera':'camera_worker.py','perception':'perception_worker.py','range':'range_worker.py'}
        if payload.get('operation')=='state':candidates['state']='base_worker.py'
        for role,name in candidates.items():
            if program==Path(__file__).with_name(name).read_text():
                if role=='robot' and payload.get('operation')=='arm_forward_kinematics':return 'fk'
                if role=='perception' and payload.get('operation')=='frame_transform_points':return 'transform'
                return role
        return None

    def close(self):
        with self._client_lock:
            clients=list(self._clients.values());self._clients.clear()
        for client in clients:client.close()

    @staticmethod
    def bootstrap(program,package_root,reusable=False):
        code='import sys,os,json;sys.path.insert(0,'+repr(package_root)+');from agentic.limits import Limits;_limits=Limits(resolved=json.loads(os.environ["AGENTIC_LIMITS"]));_limits_context=_limits.activate();_limits_context.__enter__();\n'
        if not reusable:code+='from agentic.deadlines import execution_deadline;_deadline_context=execution_deadline(absolute=float(os.environ["AGENTIC_DEADLINE"]));_deadline_context.__enter__();\n'
        return code+program

    def launch(self,program,timeout,reusable=False):
        if os.name == "nt":
            raise AgenticError("ros_platform", "ROS backend requires a Linux ROS environment")
        setup = self.config.ros.get("setup", [])
        if not isinstance(setup, list) or not setup or any(not isinstance(p, str) or not Path(p).is_absolute() or not Path(p).is_file() or not p.endswith(".bash") for p in setup):
            raise AgenticError("ros_setup", "Configure existing absolute ROS setup.bash files")
        env = dict(os.environ)
        for name in ("BASH_ENV", "ENV", "ZDOTDIR", "VIRTUAL_ENV", "PYTHONHOME", self.config.llm.get("api_key_env", "AGENTIC_LLM_API_KEY")):
            env.pop(name, None)
        python = self.config.ros.get("python", "/usr/bin/python3")
        if not isinstance(python, str) or not PurePosixPath(python).is_absolute() or '\x00' in python:
            raise AgenticError("ros_config", "ros.python must be an absolute Linux Python interpreter path")
        env["AGENTIC_ROS_PYTHON"] = python
        domain = self.config.ros.get("domain_id", 0)
        if isinstance(domain, bool) or not isinstance(domain, int) or not 0 <= domain <= 232:
            raise AgenticError("ros_config", "Invalid ROS domain ID")
        env["AGENTIC_ROS_DOMAIN"] = str(domain)
        rmw = self.config.ros.get("rmw", "")
        if rmw:
            env["AGENTIC_ROS_RMW"] = rmw
        command = ('for setup in "$@"; do source "$setup" >/dev/null || exit; done; '
                   'export ROS_DOMAIN_ID="$AGENTIC_ROS_DOMAIN"; '
                   'if [ -n "$AGENTIC_ROS_RMW" ]; then export RMW_IMPLEMENTATION="$AGENTIC_ROS_RMW"; fi; '
                   'exec "$AGENTIC_ROS_PYTHON" -s -c "$AGENTIC_ROS_PROBE"')
        package_root=str(Path(__file__).resolve().parents[3])
        env['AGENTIC_LIMITS']=json.dumps(self.config.limits.snapshot())
        env['AGENTIC_DEADLINE']=str(time.monotonic()+timeout)
        env["AGENTIC_ROS_PROBE"] = self.bootstrap(program,package_root,reusable)
        env['EGL_PLATFORM'] = 'surfaceless'
        return ["/bin/bash","--noprofile","--norc","-c",command,"agentic-ros",*setup],env

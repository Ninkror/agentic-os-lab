"""Separate task process: receives no provider key or full kernel admin credential."""
import asyncio
import json
import sys
from agentic.execution.apps import Apps
from agentic.execution.compiler import execute
from agentic.sdk.errors import AgenticError,failure
from agentic.protocol.codec import encode
from agentic.sdk.client import SDK
from agentic.protocol.transport import Transport


async def run(payload):
    sdk = SDK(Transport(payload["endpoint"], payload["task"]))
    return await execute(payload["script"], sdk, Apps(payload["root"], sdk, configurations=payload.get("configurations")))


def main():
    from agentic.limits import Limits,value as limit,exceeded
    try:
        payload = json.loads(sys.stdin.buffer.read(limit('protocol.message_bytes')+1))
        limits=Limits(resolved=payload.get('limits'))
        if sys.platform=='linux':
            import resource
            for key,kind in (('runtime.memory_bytes',resource.RLIMIT_AS),('runtime.cpu_seconds',resource.RLIMIT_CPU)):
                amount=limits.get(key)
                if amount:resource.setrlimit(kind,(int(amount),int(amount)))
        with limits.activate():result = {"ok": True, "result": asyncio.run(run(payload))}
        output = encode(result)
        if len(output)>limit('data.json_bytes'):
            raise exceeded('data.json_bytes',len(output),stage='task_result')
    except AgenticError as error:
        output = encode({"ok": False, "error": error.to_dict()})
    except Exception as error:
        import traceback
        frames=traceback.extract_tb(error.__traceback__)
        line=next((frame.lineno for frame in reversed(frames) if frame.filename=='<task-policy>'),None)
        output=encode({'ok':False,'error':failure(error,layer='execution.worker',stage='policy_execution',code='policy_execution',exception_type=type(error).__name__,source_line=line).to_dict()})
    sys.stdout.buffer.write(output)


if __name__ == "__main__":
    main()

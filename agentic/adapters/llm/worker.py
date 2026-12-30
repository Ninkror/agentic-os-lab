"""Trusted model transport process; close its process group to abort local I/O."""
import json,sys
from pathlib import Path
from agentic.config import Config
from agentic.adapters.llm.completions import Completions
from agentic.sdk.errors import AgenticError,failure
from agentic.limits import Limits,value as limit

def main():
    value=json.loads(sys.stdin.buffer.read(limit('protocol.message_bytes')))
    def emit(event):print(json.dumps(event,ensure_ascii=False),flush=True)
    try:
        callback=(lambda text:emit({'delta':text})) if value.get('stream') else None
        config=Config(Path(value['root']))
        with config.limits.activate():result=Completions(config)._request(value['messages'],callback,json_mode=value.get('json_mode',False))
        emit({'result':result})
    except Exception as error:emit({'error':failure(error,layer='adapters.llm',stage='request').to_dict()})
if __name__=='__main__':main()

"""Independent read-only range sensor adapter; safe to query during base motion."""
from pathlib import Path
import asyncio
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit
from agentic.adapters.ros.reads import retry_read

class RangeSensor:
    def __init__(self,backend):self.backend=backend
    async def lidar_scan(self):
        cfg=self.backend.config.ros.get('base',{})
        if not isinstance(cfg,dict):raise AgenticError('configuration','ros.base must be a table')
        topic=cfg.get('scan_topic','/scan');frame=cfg.get('base_frame','base_footprint')
        if not isinstance(topic,str) or not topic.startswith('/') or not isinstance(frame,str) or not frame:
            raise AgenticError('configuration','Invalid range sensor topic/frame')
        program=Path(__file__).with_name('range_worker.py').read_text()
        job=asyncio.create_task(asyncio.to_thread(lambda:retry_read(lambda:self.backend.run(program,{'topic':topic,'frame':frame},limit('ros.operation_seconds')))))
        try:return await asyncio.shield(job)
        except asyncio.CancelledError:
            await asyncio.gather(job,return_exceptions=True);raise

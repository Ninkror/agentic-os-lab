"""One framed JSON request per connection; only loopback endpoints are accepted."""
import asyncio
import json
from agentic.sdk.errors import AgenticError,failure
from agentic.limits import value as limit
from agentic.protocol.codec import MAX_MESSAGE, encode
from agentic.deadlines import bounded


class Transport:
    def __init__(self, endpoint, task=None):
        if endpoint.get("host") != "127.0.0.1":
            raise AgenticError("endpoint", "Kernel endpoint must be loopback")
        self.endpoint, self.task = endpoint, task

    async def request(self, method, **params):
        data = {"token": self.endpoint["token"], "method": method, **params}
        if self.task:
            data.update(task_id=self.task["id"], task_secret=self.task["secret"])
        raw = encode(data)
        if len(raw) > MAX_MESSAGE:
            raise AgenticError("request_size", "Request too large")
        writer = None
        try:
            reader, writer = await bounded(asyncio.open_connection("127.0.0.1", self.endpoint["port"], limit=MAX_MESSAGE), limit('transport.connect_seconds'))
            writer.write(raw)
            await writer.drain()
            response = await bounded(reader.readline(), limit('transport.request_seconds'))
            reply = json.loads(response)
            if not reply["ok"]:
                raise AgenticError(**reply['error'])
            return reply["result"]
        except (OSError, ValueError, KeyError, asyncio.TimeoutError) as error:
            raise failure(error,layer='protocol.transport',stage='rpc',code='kernel_unavailable',method=method) from error
        finally:
            if writer:
                writer.close()
                await writer.wait_closed()

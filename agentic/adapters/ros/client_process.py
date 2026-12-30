"""One reusable ROS client process per role; requests are never replayed."""
import json,os,select,subprocess,threading,time,uuid
from pathlib import Path
from agentic.protocol.codec import MAX_MESSAGE
from agentic.sdk.errors import AgenticError
from agentic.limits import value as limit


class ClientProcess:
    def __init__(self,args,env,log_path):
        self.args,self.env,self.log_path=args,env,Path(log_path)
        self.lock=threading.Lock();self.process=None;self.stderr=None;self.closing=threading.Event()

    def start(self):
        if self.process is not None and self.process.poll() is None:return
        self.close_unlocked()
        self.log_path.parent.mkdir(parents=True,exist_ok=True)
        self.stderr=self.log_path.open('ab')
        self.process=subprocess.Popen(self.args,env=self.env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                      stderr=self.stderr,bufsize=0)
        os.set_blocking(self.process.stdin.fileno(),False)
        os.set_blocking(self.process.stdout.fileno(),False)

    def call(self,payload,limits,timeout,cancel_event=None):
        deadline=time.monotonic()+timeout
        if not self.lock.acquire(timeout=timeout):raise AgenticError('ros_unavailable','ROS client request expired while waiting for its connection',{'command_may_have_been_sent':False})
        dispatched=False
        try:
            if self.closing.is_set():raise TimeoutError('ROS client is shutting down')
            self.start();request_id=uuid.uuid4().hex
            data=(json.dumps({'id':request_id,'payload':payload,'limits':limits,'deadline':deadline},allow_nan=False)+'\n').encode()
            if len(data)>MAX_MESSAGE:raise AgenticError('arguments','ROS client request exceeds protocol message size')
            sent=0;received=bytearray();p=self.process
            while True:
                if self.closing.is_set():raise TimeoutError('ROS client is shutting down')
                if cancel_event is not None and cancel_event.is_set():raise TimeoutError('ROS client request cancelled')
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError('ROS client response timed out')
                readers,writers,_=select.select([p.stdout],[p.stdin] if sent<len(data) else [],[],min(.05,remaining))
                if writers:
                    sent+=os.write(p.stdin.fileno(),data[sent:]);dispatched=True
                if readers:
                    chunk=os.read(p.stdout.fileno(),65536)
                    if not chunk:raise EOFError('ROS client exited before replying')
                    received.extend(chunk)
                    if len(received)>MAX_MESSAGE:raise ValueError('ROS client reply exceeds protocol message size')
                    if b'\n' in received:
                        result=json.loads(received)
                        if result.pop('id',None)!=request_id:raise ValueError('ROS client reply does not match its request')
                        return result
        except (OSError,EOFError,TimeoutError,ValueError) as error:
            self.close_unlocked()
            motion=isinstance(payload,dict) and payload.get('operation') in ('motion','command','arm_move_to','arm_move_by')
            raise AgenticError('ros_unavailable',str(error),{'stage':'persistent_client_transport','command_may_have_been_sent':bool(dispatched and motion),'log_path':str(self.log_path)}) from error
        finally:self.lock.release()

    def close_unlocked(self):
        process=self.process;self.process=None
        if process is not None:
            if process.stdin is not None:process.stdin.close()
            try:process.wait(timeout=limit('runtime.cleanup_seconds'))
            except subprocess.TimeoutExpired:
                process.terminate()
                try:process.wait(timeout=.5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            if process.stdout is not None:process.stdout.close()
        if self.stderr is not None:self.stderr.close();self.stderr=None

    def close(self):
        self.closing.set()
        with self.lock:self.close_unlocked()

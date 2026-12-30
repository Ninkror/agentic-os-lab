"""JSON wire encoding. No backend dependencies."""
from dataclasses import fields,is_dataclass
import json
from agentic.limits import RULES
MAX_MESSAGE=RULES['protocol.message_bytes'].default

def to_data(value):
    if is_dataclass(value) and not isinstance(value,type):
        return {f.name:to_data(getattr(value,f.name)) for f in fields(value)
                if not (f.metadata.get('omit_none') and getattr(value,f.name) is None)}
    if isinstance(value,dict):return {k:to_data(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [to_data(v) for v in value]
    return value

def encode(value):
    return (json.dumps(to_data(value),ensure_ascii=False,allow_nan=False)+'\n').encode()

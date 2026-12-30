"""Failures retain their original identity across process and RPC boundaries."""
import re
import sys
import uuid


def redact(text):
    return re.sub(r'(?i)(bearer\s+)[^\s"\']+|\bsk-[A-Za-z0-9_-]+',lambda m:(m.group(1) or '')+'<redacted>',str(text))


class AgenticError(Exception):
    def __init__(self, code: str, message: str, details: dict | None = None, *, error_id=None):
        self.code, self.message, self.details = code, message, details
        self.error_id=error_id or (details or {}).get('error_id') or uuid.uuid4().hex
        self.origin={'file':sys._getframe(1).f_code.co_filename,'line':sys._getframe(1).f_lineno}
        super().__init__(f"{code}: {message}")

    def to_dict(self):
        details=dict(self.details or {})
        details.setdefault('origin',self.origin)
        details.setdefault('error_id',self.error_id)
        return {'code':self.code,'message':self.message,'details':details}


def failure(error, *, layer, stage, code='backend_error', **facts):
    if isinstance(error,AgenticError):
        details=dict(error.details or {});details.setdefault('origin',error.origin)
        details.setdefault('layer',layer);details.setdefault('stage',stage);details.update(facts)
        return AgenticError(error.code,error.message,details,error_id=error.error_id)
    import traceback
    frames=traceback.extract_tb(error.__traceback__)
    origin={'file':frames[-1].filename,'line':frames[-1].lineno} if frames else {}
    if isinstance(getattr(error,'code',None),str) and isinstance(getattr(error,'message',None),str):
        details={**(getattr(error,'details',None) or {}),'origin':origin,'layer':layer,'stage':stage,**facts}
        return AgenticError(error.code,redact(error.message),details)
    return AgenticError(code,redact(str(error)) or type(error).__name__,{
        'origin':origin,
        'layer':layer,'stage':stage,'cause':{'type':type(error).__name__,'message':redact(str(error))},**facts})

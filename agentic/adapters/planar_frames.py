"""Explicit SE(2) frame calibrations. Never invent a 3D height transform."""
import math
from agentic.sdk.errors import AgenticError

def configured_projection(config,points,source,target):
    if source==target:return [p[:2] for p in points],'identity'
    rows=config.get('planar_transforms',[])
    if not isinstance(rows,list):raise AgenticError('configuration','ros.planar_transforms must be an array of tables')
    matches=[]
    for row in rows:
        if not isinstance(row,dict):raise AgenticError('configuration','Invalid planar transform')
        if (row.get('source_frame'),row.get('target_frame')) in ((source,target),(target,source)):matches.append(row)
    if not matches:return None
    if len(matches)!=1:raise AgenticError('configuration','Ambiguous planar transform calibration')
    row=matches[0];x=row.get('x_m');y=row.get('y_m');yaw=row.get('yaw_rad');provenance=row.get('provenance')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (x,y,yaw)) or provenance not in ('vendor_model','measured'):
        raise AgenticError('configuration','Planar transform needs finite XY/yaw and explicit provenance')
    co=math.cos(yaw);si=math.sin(yaw)
    if row['source_frame']==source:result=[[co*p[0]-si*p[1]+x,si*p[0]+co*p[1]+y] for p in points]
    else:result=[[co*(p[0]-x)+si*(p[1]-y),-si*(p[0]-x)+co*(p[1]-y)] for p in points]
    return result,provenance

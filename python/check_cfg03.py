#!/usr/bin/env python3
"""Read-only cross-check of one CFG03 XZB snapshot and its history, including independent math."""
from pathlib import Path
from contextlib import ExitStack
import csv, json, hashlib, math, sys
from independent_cfg02 import verify,config
if not __debug__:raise RuntimeError('Assertions required')
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
    return h.hexdigest()
def audit(root):
    view=root/'latest'
    md=json.loads((view/'Run_Manifest.json').read_text())
    rid=md['run_id']
    assert rid==(view/'.cfg03-run').read_text() and md['dialect']=='GM5_XZB_CANDIDATE'
    hist=root/'history'/('run-'+rid)
    for d in [hist,hist/'outputs']:
        m=json.loads((d/'Run_Manifest.json').read_text())
        assert {**m,'nc_file':'machining.nc'}==md
        assert digest(d/m['nc_file'])==md['nc_sha256']
        for p in view.iterdir():
            if p.suffix in ('.csv','.ini'):
                assert not p.samefile(d/p.name) and digest(p)==digest(d/p.name)
    assert digest(view/'machining.nc')==md['nc_sha256']
    result=verify(hist)
    c=config(hist/'Effective_Config.ini')
    assert result['nodes']==md['nodes']==md['segments']+1
    assert float(c['workpiece_geometry']['vertex_to_B_axis_center_distance'])==md['vertex_to_B_mm']
    names='Machine_Axis_Trajectory Machine_Axis_Velocity Machine_Axis_Acceleration Contact_Point_Trajectory Spindle_Phase_Diagnostic Full_Diameter_Axis_Trajectory Full_Diameter_Contact_Path Full_Diameter_Motion_Trajectory Kinematic_Compensation_Diagnostic NC_Block_Mapping'
    with ExitStack() as stack:
        rr=[csv.reader(stack.enter_context((hist/(n+'.csv')).open())) for n in names.split()]
        for f in rr:next(f)
        count=0
        for a,v,b,p,s,q,w,m,k,block in zip(*rr):
            assert all(x[0]==a[0] for x in [v,b,p,s,q,w,m,k])
            assert a[1:3]==p[1:3] and q[2:5]==a[3:6] and v[1:4]==a[6:9] and b[1:4]==a[9:12]
            assert m[1:]==q[6:]==v[1:]+b[1:]+s[1:3] and s[3]==q[5] and s[3:5]==block[10:12]
            assert w[1:6]==[a[1],q[1],a[2],p[3],p[4]] and p[7]==a[2]
            assert a[:2]==k[:2] and k[6]=='NONE' and k[7]==a[-1]
            assert float(k[2])==float(a[3])-float(a[1]) and float(k[3])==float(a[4])-float(a[2])
            assert abs(float(p[3])-math.sin(math.radians(float(a[5]))))<1e-12
            assert abs(float(p[4])-math.cos(math.radians(float(a[5]))))<1e-12
            for j in [1,2]:assert s[j]==q[13+j]
            count+=1
        assert count==result['nodes'] and all(next(f,None) is None for f in rr)
    stats={r['metric']:r['value'] for r in csv.DictReader((hist/'Precision_Summary.csv').open())}
    for axis in 'XZB':
        assert abs(float(stats[axis+'_midpoint'])-result['max_errors']['midpoint_'+axis])<1e-9
    return dict(result,rows_crosschecked=count,run=rid,last_attempt=json.loads((root/'Last_Attempt.json').read_text()))
if __name__=='__main__':print(json.dumps(audit(Path(sys.argv[1] if len(sys.argv)>1 else 'outputs')),indent=2))

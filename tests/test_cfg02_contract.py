"""Reproduce the offline acceptance subset using only a single executable."""
import sys, tempfile, subprocess, json, csv, hashlib, re, math
from pathlib import Path
assert __debug__
binary=Path(sys.argv[1]).resolve(); repo=Path(sys.argv[2]).resolve()
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
original=sha(binary)
def read(name):return (repo/'config'/name).read_text(encoding='utf-8')
def change(s,key,value):
    updated,n=re.subn('^'+re.escape(key)+'=.*$',key+'='+str(value),s,flags=re.M)
    assert n==1
    return updated
def rows(p):return list(csv.DictReader(p.open()))
with tempfile.TemporaryDirectory() as path:
    path=Path(path); source=path/'customer.ini'
    def run(text,ok=True):
        source.write_text(text)
        before=set(path.glob('outputs/history/run-*'))
        r=subprocess.run([binary,'--all','--config',source,'--assume-mm-for-simulation'],cwd=path,capture_output=True,text=True)
        after=set(path.glob('outputs/history/run-*'))
        assert before<=after and sha(binary)==original
        if not ok:
            assert r.returncode==2 and after==before and not list(path.glob('outputs/.cfg*')),r
            return
        assert r.returncode==0 and len(after-before)==1,r.stderr
        d=(after-before).pop()
        md=json.loads((d/'Run_Manifest.json').read_text())
        assert md['PHYSICAL_MACHINE_STATUS']==md['GM5_NATIVE_COMPATIBILITY_STATUS']=='BLOCKED'
        assert md['PRODUCTION_APPROVAL']=='NO-GO' and md['EXPORT_SCOPE']=='SIMULATION_ONLY'
        assert md['nc_sha256']==sha(d/'CUSTOMER_VSIM_001_SIM_ONLY.nc')
        assert md['effective_config_sha256']==sha(d/'Effective_Config.ini')
        assert md['original_config_sha256']==sha(source)
        for f in ['Machine_Axis_Acceleration','Machine_Axis_Velocity','Machine_Axis_Trajectory','NC_Block_Mapping','Spindle_Phase_Diagnostic','Contact_Point_Trajectory','Kinematic_Compensation_Diagnostic']:
            assert sum(1 for _ in (d/(f+'.csv')).open())==md['nodes']+1
        return d
    default=run(read('legacy/customer_cfg01_frozen.ini'))
    nc=default/'CUSTOMER_VSIM_001_SIM_ONLY.nc'
    assert nc.read_bytes()==next((repo/'evidence/CFG01_fresh/outputs').glob('*.nc')).read_bytes()
    assert not rows(default/'Tool_Center_Trajectory.csv')
    g=rows(default/'Profile_Research.csv')[0]
    assert abs(float(g['mismatch_mm'])-.018476317869619)<1e-12
    assert float(g['asp_signed_k'])>0>float(g['arc_signed_k'])
    for h in ('C_DRAWING_CUT','A_HORIZONTAL'):
        pts=[r for r in rows(default/'Composite_Research_Only.csv') if r['hypothesis']==h]
        assert len(pts)==1001 and float(pts[0]['signed_meridian_mm'])==-9.5
        assert all(abs(float(a['z_mm'])-float(b['z_mm']))<1e-12 for a,b in zip(pts,reversed(pts)))
    base=change(read('examples/b_axis.ini'),'machining_diameter',.2)
    d=run(base)
    x=rows(d/'Machine_Axis_Trajectory.csv');mid=x[len(x)//2]
    assert float(x[0]['B_deg'])>0>float(x[-1]['B_deg']) and float(mid['B_deg'])==0 and abs(float(mid['X_relative_mm']))<1e-12
    m=rows(d/'NC_Block_Mapping.csv')
    assert [r['nc_line'] for r in m[:2]]==['15','20'] and m[0]['X_mm']!=m[1]['X_mm']
    assert float(m[1]['modal_positive_E'])>0>float(m[1]['modal_negative_E'])
    for k,v in [('compensation','APPLIED'),('effective_contact_radius',2),('model','PHYSICAL'),('vertex_to_B_axis_center_distance','NaN'),('vertex_to_B_axis_center_distance',-1),('axis_mapping','VERIFIED'),('pass_count',2),('machining_diameter',19),('allow_machine_export','true')]:
        run(change(base,k,v),False)
    # Force the same model into the acceleration-limited branch.
    times=[]
    for L in (0,100):
        limited=change(change(base,'X_max_acceleration',20),'vertex_to_B_axis_center_distance',L)
        rd=run(limited);times.append(json.loads((rd/'Run_Manifest.json').read_text())['duration_s'])
    assert times[1]>times[0]
    # Even coordinated digest changes cannot make a corrupt datum pass the NC parser.
    f=d/'outputs/CUSTOMER_VSIM_001_XZB_CANDIDATE_SIM_ONLY.nc'
    h=sha(f); f.write_text(f.read_text().replace('G56','G55',1))
    (d/f'CUSTOMER_VSIM_001_SIM_ONLY.nc').write_bytes(f.read_bytes())
    mf=d/'outputs/Run_Manifest.json'; mf.write_text(mf.read_text().replace(h,sha(f)))
    r=subprocess.run([binary,'--verify','--config',d/'Effective_Config.ini','--run-dir',d,'--assume-mm-for-simulation'],capture_output=True,text=True)
    assert r.returncode==2 and 'datum' in r.stderr,r
    assert sha(binary)==original
    print('PASS: CFG01 bytes, R01 conflicts, V05 conditional checks, independent datum rejection, dynamics and safety')

"""One-variable tests always start from a fixed historical example."""
import tempfile, hashlib, csv, json, os, re, subprocess, sys
from pathlib import Path
if not __debug__:raise RuntimeError('Assertions required')
exe,repo=map(Path,sys.argv[1:])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
original=sha(exe)
with tempfile.TemporaryDirectory() as td:
    os.chdir(td)
    ini=Path("config/examples/b_axis.ini")
    ini.parent.mkdir(parents=True)
    text=(repo/ini).read_text().replace('machining_diameter=8.3','machining_diameter=0.2')
    ini.write_text(text)
    def single(k='',v=''):
        change=text
        if k:
            change,n=re.subn('^'+k+'=.*$',k+'='+v,change,flags=re.M)
            assert n==1
        ini.write_text(change)
        p=subprocess.run([exe,'--all','--config','config/customer_b_hypothesis.ini','--assume-mm-for-simulation'],text=True,capture_output=True)
        assert not p.returncode and 'MIGRATED_CONFIG_WARNING' in p.stderr,p
        d=Path(re.search('^RUN_DIRECTORY=(.*)$',p.stdout,re.M)[1])
        m=json.loads((d/'Run_Manifest.json').read_text())
        stats={row['parameter']:float(row['value']) for row in csv.DictReader((d/'Derived_Parameters.csv').open())}
        result=m['nc_sha256'],stats,sha(d/'Workpiece_Profile.csv')
        assert sha(exe)==original
        print(k,v,m['duration_s'],m['nodes'],stats['constraint_points_per_scan'],stats['workpiece_phase'],stats['tool_phase_diagnostic'],result[0])
        return result
    h,r,g=single()
    for k,v in [('virtual_feed_mm_s','0.08'),('X_max_velocity','2'),('X_max_acceleration','20')]:
        new,y,_=single(k,v)
        assert new!=h and y['duration']>r['duration']
    new,y,_=single('sample_period_s','0.0004')
    assert y['node_count']>r['node_count'] and new!=h and y['duration']==r['duration']
    new,y,z=single('geometry_sample_count','401')
    assert new==h and z!=g and y['node_count']==r['node_count']
    new,y,z=single('constraint_check_count','4001')
    assert y['constraint_points_per_scan']==4001 and r['constraint_points_per_scan']==2001
    for k,metric,other in [('tool_rpm','tool_phase_diagnostic','workpiece_phase'),('workpiece_rpm','workpiece_phase','tool_phase_diagnostic')]:
        new,y,_=single(k,'300')
        assert abs(y[metric]-1.5*r[metric])<1e-8 and y[other]==r[other] and h==new
    Path('config/customer_b_hypothesis.ini').write_text(text)
    p=subprocess.run([exe,'--validate-config','--config','config/customer_b_hypothesis.ini'],capture_output=True,text=True)
    assert p.returncode==0 and 'MIGRATED_CONFIG_WARNING' not in p.stderr

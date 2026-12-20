#!/usr/bin/env python3
"""Reproducible, one-binary sensitivity experiment. Standard library only.
Writes only inside --work; no historical outputs modified. Every completed run is
checked by the C++ independent parser and the Decimal reference, from the effective
snapshot. The reference fixture is intentionally not an independent constrained-planner solver.
"""
import argparse, csv, hashlib, json, os, re, subprocess, time
from pathlib import Path

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read_rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
def edit(text,changes):
    for key,value in changes.items():
        pattern=r'(?m)^'+re.escape(key)+r'=[^\r\n]*$'
        text,n=re.subn(pattern,key+'='+str(value),text)
        if n!=1:raise ValueError(f'not exactly one {key}: {n}')
    return text

def run_one(binary,script,work,base,name,changes,independent=True,override=None):
    case=work/name;case.mkdir(parents=True,exist_ok=False)
    config=case/'customer.ini';config.write_text(edit(base,changes),encoding='utf-8')
    cmd=[str(binary),'--all','--config',str(config),'--assume-mm-for-simulation']
    if override is not None:cmd+=['--virtual-feed-mm-s',str(override)]
    start=time.perf_counter();r=subprocess.run(cmd,cwd=case,text=True,capture_output=True,timeout=60);elapsed=time.perf_counter()-start
    (case/'run.log').write_text('COMMAND '+repr(cmd)+'\nEXIT '+str(r.returncode)+'\n'+r.stdout+r.stderr,encoding='utf-8')
    row={'case':name,'requested_changes':json.dumps(changes,ensure_ascii=False),'cpp_exit':r.returncode,'cpp_wall_seconds':elapsed,'binary_sha256':digest(binary),'independent_exit':'NOT_TESTED','independent_status':'NOT_TESTED'}
    metrics=re.findall(r'^MIDPOINT_METRICS X_mm=([^ ]+) Z_mm=([^ ]+) B_deg=([^ ]+) C_deg=([^\r\n]+)$',r.stdout,re.M)
    if metrics:
        row.update(dict(zip(['cpp_midpoint_x_mm','cpp_midpoint_z_mm','cpp_midpoint_b_deg','cpp_midpoint_c_deg'],map(float,metrics[-1]))))
    if r.returncode!=0:
        row['cpp_status']='REJECTED';row['reason']=r.stderr.strip().splitlines()[-1] if r.stderr.strip() else 'no stderr'
        if list((case/'outputs').glob('history/run-*')):raise ValueError('failed run published')
        return row,None
    row['cpp_status']='PASS';run=Path(re.search(r'^RUN_DIRECTORY=(.+)$',r.stdout,re.M)[1]);out=run/'outputs';man=json.loads((out/'Run_Manifest.json').read_text());nc=out/man['nc_file'];eff=out/'Effective_Config.ini';raw=out/'Input_Config.ini'
    assert digest(config)==digest(raw)==man['original_config_sha256'];assert digest(eff)==man['effective_config_sha256'];assert digest(nc)==man['nc_sha256']
    from configparser import ConfigParser
    cfg=ConfigParser();cfg.read(eff,encoding='utf-8');row.update({'input_config_sha256':digest(config),'effective_config_sha256':digest(eff),'nc_sha256':digest(nc),'nc_bytes':nc.stat().st_size,'nc_lines':sum(1 for _ in nc.open()),'nodes':man['nodes'],'segments':man['nodes']-1,'requested_period_s':man['requested_sample_period_s'],'actual_period_s':man['actual_sample_period_s'],'requested_feed_mm_s':man['requested_feed_mm_s'],'feasible_feed_mm_s':man['feasible_feed_limit_mm_s'],'actual_accel_mm_s2':man['actual_acceleration_mm_s2'],'duration_s':man['duration_s'],'start_x':man['start_x'],'end_x':man['end_x'],'workpiece_rpm':float(cfg['spindles']['workpiece_rpm']),'tool_rpm':float(cfg['spindles']['tool_rpm']),'derived_c_deg_s':float(cfg['virtual_motion']['C_speed_deg_s']),'cli_feed_override':man['cli_feed_override'],'geometry_samples':sum(1 for _ in (out/'Full_Diameter_Workpiece_Profile.csv').open())-1})
    trajectory=read_rows(out/'Full_Diameter_Axis_Trajectory.csv');row['end_c_deg']=float(trajectory[-1]['c_unwrapped_deg']);row['center_count']=sum(float(q['x_virtual_mm_assumption'])==0 for q in trajectory);row['center_velocity_mm_s']=float(trajectory[len(trajectory)//2]['x_velocity_mm_s']);row['max_x_velocity_mm_s']=max(abs(float(q['x_velocity_mm_s'])) for q in trajectory);row['max_z_velocity_mm_s']=max(abs(float(q['z_velocity_mm_s'])) for q in trajectory);row['max_b_velocity_deg_s']=max(abs(float(q['b_velocity_deg_s'])) for q in trajectory);row['max_c_velocity_deg_s']=max(abs(float(q['c_velocity_deg_s'])) for q in trajectory);row['max_x_acceleration_mm_s2']=max(abs(float(q['x_acceleration_mm_s2'])) for q in trajectory);row['max_z_acceleration_mm_s2']=max(abs(float(q['z_acceleration_mm_s2'])) for q in trajectory);row['max_b_acceleration_deg_s2']=max(abs(float(q['b_acceleration_deg_s2'])) for q in trajectory);row['max_c_acceleration_deg_s2']=max(abs(float(q['c_acceleration_deg_s2'])) for q in trajectory)
    if independent:
        r2=subprocess.run([os.environ.get('PYTHON','python3'),str(script),'--root',str(run),'--effective'],text=True,capture_output=True,timeout=90)
        (case/'independent.log').write_text('EXIT '+str(r2.returncode)+'\n'+r2.stdout+r2.stderr,encoding='utf-8');row['independent_exit']=r2.returncode;row['independent_status']='PASS' if r2.returncode==0 else 'FAIL'
        result=run/'reports/INDEPENDENT_R02_RESULTS.json'
        if result.exists():
            info=json.loads(result.read_text());row.update(info['max_errors']);row['independent_detail']=info['status']
        else:row['reason']=r2.stderr.strip().splitlines()[-1] if r2.stderr.strip() else 'independent no results'
    return row,run

def write_csv(path,rows):
    keys=list(dict.fromkeys(k for row in rows for k in row));path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='',encoding='utf-8') as f:w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);ap.add_argument('--work',type=Path,required=True);ap.add_argument('--cases',nargs='*',help='subset of case names; separate invocation may resume completed rows');ap.add_argument('--cpp-only',action='store_true',help='only execute C++; independent result NOT_TESTED');a=ap.parse_args();binary=a.binary.resolve();root=a.root.resolve();work=a.work.resolve();work.mkdir(parents=True,exist_ok=True);start=digest(binary);base=(root/'config/examples/virtual.ini').read_text(encoding='utf-8');script=root/'python/independent_r02.py'
    # one variable at a time; baseline reused across groups. All inputs are synthetic virtual settings.
    cases=[('baseline',{}),('sample_2p5ms',{'sample_period_s':'0.0025'}),('sample_10ms',{'sample_period_s':'0.01'}),('sample_20ms',{'sample_period_s':'0.02'}),('feed_0p05',{'virtual_feed_mm_s':'0.05'}),('feed_0p2',{'virtual_feed_mm_s':'0.2'}),('spindle_100',{'workpiece_rpm':'100'}),('spindle_300',{'workpiece_rpm':'300'}),('spindle_400',{'workpiece_rpm':'400'}),('tool_300',{'tool_rpm':'300'}),('diameter_4',{'machining_diameter':'4'}),('diameter_6',{'machining_diameter':'6'}),('diameter_19',{'machining_diameter':'19'}),('combined',{'virtual_feed_mm_s':'0.2','sample_period_s':'0.0025','workpiece_rpm':'300'}),('high_feed_10',{'virtual_feed_mm_s':'10'})]
    rows=read_rows(work/'all_results.csv') if (work/'all_results.csv').exists() else []
    if rows and any(row['binary_sha256']!=start for row in rows):raise ValueError('resume with different binary rejected')
    completed={row['case'] for row in rows}
    if a.cases and set(a.cases)-{name for name,_ in cases}:raise ValueError('unknown case selection')
    for name,changes in cases:
        if name in completed or (a.cases and name not in a.cases):continue
        if (work/name).exists():
            (work/name).rename(work/(name+'.interrupted-'+str(time.time_ns())))
        row,run=run_one(binary,script,work,base,name,changes,independent=not a.cpp_only);rows.append(row);write_csv(work/'all_results.csv',rows)
        print(name,row['cpp_status'],row['independent_status'],row.get('nodes'),row.get('midpoint_z_mm'),row.get('reason',''),flush=True)
        assert digest(binary)==start
    print('binary SHA unchanged',start,flush=True)
if __name__=='__main__':main()

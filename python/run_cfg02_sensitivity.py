#!/usr/bin/env python3
"""Run unchanged binary in isolated case dirs, save input, logs, actual NC/CSV and independent results."""
import argparse, csv, hashlib, json, pathlib, subprocess, time, concurrent.futures, re, sys
from independent_cfg02 import verify

def main():
 p=argparse.ArgumentParser();p.add_argument('binary');p.add_argument('project');p.add_argument('destination');p.add_argument('--jobs',type=int,default=2);p.add_argument('--group',choices=['all','full','short'],default='all');a=p.parse_args()
 binary=pathlib.Path(a.binary).resolve();project=pathlib.Path(a.project).resolve();dest=pathlib.Path(a.destination).resolve();dest.mkdir(parents=True,exist_ok=True);binary_hash=hashlib.sha256(binary.read_bytes()).hexdigest()
 b=(project/'config/examples/b_axis.ini').read_text();cap=(project/'config/examples/tool_cap.ini').read_text();small=b.replace('machining_diameter=8.3','machining_diameter=1').replace('sample_period_s=0.0005','sample_period_s=0.001');smallcap=cap.replace('machining_diameter=4','machining_diameter=1')
 cases=[]
 def add(name,group,base,key=None,val=None,expected='PASS'):
  if a.group!='all' and a.group!=group:return
  t=base
  if key:
   t,n=re.subn(r'^'+re.escape(key)+r'=.*$',lambda m:key+'='+str(val),t,flags=re.M);assert n==1,(key,n)
  cases.append((name,group,t,key or 'baseline',val,expected))
 for L in [0,84.899,85,90,100]:add('L_'+str(L),'full',b,'vertex_to_B_axis_center_distance',L)
 add('L_84_1ms_reject','full',b,'sample_period_s','0.001','REJECT')
 add('cap_full_reject','full',b.replace('tool_hypothesis=NONE','tool_hypothesis=HYPOTHETICAL_CAP_R2_OD_CHORD_FIXED_GAUGE'),expected='REJECT')
 add('cap_D4','short',cap)
 add('cap_base','short',smallcap)
 for key,val,name in [('cantilever_distance_mm',68,'cap_arm68'),('tool_shape_R2',1.95,'cap_radius195'),('outer_diameter',3.1,'cap_OD31'),('installation_angle_deg',40,'cap_angle40')]:add(name,'short',smallcap,key,val)
 add('cap_bad_angle','short',smallcap,'installation_angle_deg',60,'REJECT')
 add('cap_bad_chord','short',smallcap,'outer_diameter',5,'REJECT')
 add('small_base','short',small)
 for key,val,name in [('R0',2.38,'R0'),('K',-.70,'K'),('A2',1e-5,'A2'),('A4',-.00562,'A4'),('A6',-.00081,'A6'),('A8',.00011,'A8'),('A10',-8.6e-6,'A10'),('A12',3.8e-7,'A12'),('A14',-8e-9,'A14'),('A16',1e-6,'A16'),('A18',1e-5,'A18'),('A20',1e-4,'A20'),('machining_diameter',.8,'diameter'),('virtual_feed_mm_s',.2,'feed'),('workpiece_rpm',300,'workpiece_rpm'),('tool_rpm',300,'tool_rpm'),('X_max_velocity',2,'x_v_limit'),('X_max_acceleration',20,'x_a_limit'),('Z_max_velocity',.2,'z_v_limit'),('B_max_velocity',1,'b_v_limit'),('Z_max_acceleration',2,'z_a_limit'),('B_max_acceleration',5,'b_a_limit'),('virtual_radial_acceleration_mm_s2',.5,'radial_accel'),('sample_period_s',.0005,'sample_period'),('geometry_sample_count',101,'geometry_points'),('constraint_check_count',4001,'constraint_points'),('velocity_search_max_iterations',100,'iterations'),('acceleration_safety_factor',.25,'safety_factor')]:add(name,'short',small,key,val)
 add('D19','short',small,'machining_diameter',19,'REJECT')
 add('strict_precision','short',small,'target_x_midpoint_error_mm','0.000000001','REJECT')
 add('bad_resource','short',small,'max_trajectory_segments',20,'REJECT')
 add('protected','short',small,'allow_machine_export','true','REJECT')
 add('legacy_XZB','short',small.replace('model=PARAMETRIC_KINEMATICS_SIM','model=LEGACY_VIRTUAL').replace('hypothesis=HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET','hypothesis=NONE'))
 for key,val,name in [('connection_radius',2.01,'arc'),('platform_start_diameter',11.61,'platform'),('polish_diameter',18.9,'polish'),('tool_workface_inclination_deg',44,'face'),('b_axis_actual_rotation_center_offset_um',8,'b_offset'),('workpiece_axis_actual_rotation_center_offset_um',8,'c_offset'),('controller_sync_compensation_ms',.7,'sync'),('removal_amount_um_per_time_unit',.02,'removal'),('source_revision','R1','revision'),('source_image','other.png','image')]:
  add(name,'short',small,key,val)
 for key,val,name in [('target_z_midpoint_error_mm','1e-12','strict_z'),('conditional_asphere_end_radius',.4,'scope_limit'),('connection_radius_start_diameter',8,'asp_limit'),('effective_contact_radius',2,'physical_radius'),('compensation','APPLIED','duplicate_compensation')]:
  add(name,'short',small,key,val,'REJECT')
 clipped=small.replace('X_max_acceleration=1250','X_max_acceleration=20')
 add('clipped_L100','short',clipped,'vertex_to_B_axis_center_distance',100)
 add('clipped_safety','short',clipped,'acceleration_safety_factor',.25)
 for it in (80,100):
  add('search'+str(it),'short',small.replace('virtual_feed_mm_s=0.1','virtual_feed_mm_s=10').replace('Z_max_acceleration=1250','Z_max_acceleration=15'),'velocity_search_max_iterations',it)
 # A deliberate search trigger. First test the same high request without the tight Z limit.
 add('high_small','short',small,'virtual_feed_mm_s',10)
 def run(case):
  name,group,t,key,val,expected=case;d=dest/name;d.mkdir(exist_ok=True);conf=d/'customer.ini';start=time.monotonic();existing=list((d/'outputs').glob('history/run-*'));
  if (d/'result.json').exists():
   prior=json.loads((d/'result.json').read_text());assert prior['binary_sha256']==binary_hash and conf.read_text(encoding='utf-8')==t;return prior
  if existing and not (d/'execution.log').exists():
   raise RuntimeError(f'Interrupted case {name}: move directory aside before resuming')
  if conf.exists():assert conf.read_text(encoding='utf-8')==t
  else:conf.write_text(t,encoding='utf-8')
  if existing:
   assert len(existing)==1;old=(d/'execution.log').read_text();assert 'XZB_CANDIDATE=PASS' in old;r=subprocess.CompletedProcess([],0,old,'')
  else:r=subprocess.run([str(binary),'--all','--config',str(conf),'--assume-mm-for-simulation'],cwd=d,capture_output=True,text=True);(d/'execution.log').write_text(r.stdout+r.stderr)
  elapsed=time.monotonic()-start;row={'case':name,'group':group,'key':key,'value':val,'expected':expected,'exit_code':r.returncode,'runtime_s':elapsed,'binary_sha256':binary_hash,'config_sha256':hashlib.sha256(conf.read_bytes()).hexdigest()}
  if r.returncode==0:
   rd=next((d/'outputs').glob('history/run-*'));row['run_relative']=str(rd.relative_to(dest));out=rd/'outputs';row['nc_bytes']=(out/'CUSTOMER_VSIM_001_XZB_CANDIDATE_SIM_ONLY.nc').stat().st_size
   try:
    refpath=d/'independent.json';rr=subprocess.run([sys.executable,'-B',str(project/'python/independent_cfg02.py'),str(rd),'--json',str(refpath)],capture_output=True,text=True);(d/'independent.log').write_text(rr.stdout+rr.stderr);assert rr.returncode==0,rr.stderr;ref=json.loads(refpath.read_text());row.update({k:ref[k] for k in ['nodes','duration_s','first','last','F_min','F_max','E_positive','E_negative','nc_sha256','max_abs_velocity','max_abs_acceleration']});row.update({k:ref['max_errors'][k] for k in ['X','Z','B','VX','VZ','VB','AX','AZ','AB','decimal_X','decimal_Z','midpoint_X','midpoint_Z','midpoint_B','nominal_block_time']});row['fk_mm']=ref['max_errors'].get('fk_mm');row['nc_fk_mm']=ref['max_errors'].get('nc_fk_mm');row['contact_mm']=ref['max_errors'].get('cap_contact_reference');row['status']='PASS' if expected=='PASS' else 'UNEXPECTED_ACCEPT'
   except Exception as e:row['status']='REFERENCE_FAIL';row['error']=repr(e)
  else:
   row['status']='EXPECTED_REJECT' if expected=='REJECT' and not list(d.rglob('*.nc')) else 'UNEXPECTED_REJECT';row['error']=r.stderr.strip().splitlines()[-1]
  assert hashlib.sha256(binary.read_bytes()).hexdigest()==binary_hash;(d/'result.json').write_text(json.dumps(row,indent=2));print(name,row['status'],flush=True);return row
 with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex: rows=list(ex.map(run,cases))
 fields=list(dict.fromkeys(k for r in rows for k in r));
 with (dest/'SENSITIVITY_RESULTS.csv').open('w',newline='') as f:w=csv.DictWriter(f,fields);w.writeheader();w.writerows(rows)
 (dest/'SENSITIVITY_RESULTS.json').write_text(json.dumps(rows,indent=2));print('SUMMARY',len(rows),{s:sum(r['status']==s for r in rows) for s in set(r['status'] for r in rows)})
if __name__=='__main__':main()

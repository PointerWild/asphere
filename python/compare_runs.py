"""Pair all actual experiments, using only saved runs. Requires numpy for analysis."""
from pathlib import Path
import numpy as np
import csv,sys,json,os,shutil,hashlib,configparser
assert __debug__
p=Path(__file__).resolve().parents[1]
cases,audit,dest=map(lambda x:Path(x).resolve(),sys.argv[1:4])
roots={d.name:d for root in [cases,audit] for d in root.iterdir() if (d/'result.json').is_file()}
def run(d):
 return next(d.glob('outputs*/history/run-*'),None)
def config(d):
 c=configparser.ConfigParser(interpolation=None);c.optionxform=str;c.read(d/'customer.ini')
 return {key:v for sec in c.sections() for key,v in c[sec].items()}
def base(n):
 if n in ('small_base','L_84.899','cap_base','legacy_control','default'):return n
 if n in ('legacy_full_L100','path_change_only','legacy_high','half'):return 'default'
 if n.startswith('lock_') or n.startswith('legacy_'):return 'legacy_control'
 if n.startswith('L_'):return 'L_84.899'
 if n=='cap_full_reject':return 'L_84.899'
 if n.startswith('cap_'):return 'cap_base'
 if n.startswith('clipped'):return 'x_a_limit'
 if n=='search100':return 'search80'
 if n=='search80':return 'high_small'
 return 'small_base'
def load(r):
 def data(f,cols):return np.loadtxt(r/(f+'.csv'),skiprows=1,usecols=cols,delimiter=',',ndmin=2)
 a=data('NC_Block_Mapping',[1,2,3,4,5,6,10,11])
 b=data('Contact_Point_Trajectory',[3,4])
 m=data('Machine_Axis_Trajectory',[6,7,8,9,10,11])
 with (r/'NC_Block_Mapping.csv').open() as f:
  rd=csv.DictReader(f);next(rd)
  F=np.array([[float(x['F_xz_candidate'] or x['F_inverse_min']),float(x['modal_positive_E'] or 'nan'),float(x['modal_negative_E'] or 'nan')] for x in rd])
 assert np.isfinite(a).all() and np.isfinite(b).all() and np.isfinite(m).all() and np.all(np.diff(a[:,0])>0)
 meta=json.loads((r/'Run_Manifest.json').read_text())
 assert meta['PHYSICAL_MACHINE_STATUS']==meta['GM5_NATIVE_COMPATIBILITY_STATUS']=='BLOCKED' and meta['EXPORT_SCOPE']=='SIMULATION_ONLY' and meta['PRODUCTION_APPROVAL']=='NO-GO'
 info={x['metric']:x['value'] for x in csv.DictReader((r/'Precision_Summary.csv').open())}
 der={x['parameter']:x['value'] for x in csv.DictReader((r/'Derived_Parameters.csv').open())}
 g=next(csv.DictReader((r/'Profile_Research.csv').open()))
 info.update(n=len(a),T=a[-1,0],C=a[-1,6],spin=a[-1,7],F_peak=F[:,0].max(),E_pos=F[0,1] if np.isfinite(F[0,1]) else '',E_neg=F[0,2] if np.isfinite(F[0,2]) else '',iterations=der['velocity_search_iterations_executed'],scan=der['constraint_points_per_scan'],geo_rows=sum(1 for _ in (r/'Workpiece_Profile.csv').open())-1,arc_end=g['tangent_r'],platform_r=g['requested_r'],outer_r=g['outer_r'],nc_sha=meta['nc_sha256'],A=der['actual_acceleration'],feed_limit=der['feasible_feed_limit'])
 info.update(zip(['vx','vz','vb','ax','az','ab'],np.max(abs(m),axis=0)))
 return a,b,F,info
def copy(a,b):
 if not b.exists():
  try:os.link(a,b)
  except OSError:shutil.copyfile(a,b)
def save(file,rows):
 with file.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
  w.writeheader();w.writerows(rows)
from functools import lru_cache
load=lru_cache(4)(load)
rows=[]
for n,d in sorted(roots.items()):
 before=roots[base(n)];c1=config(before);c2=config(d)
 changed=[k for k in c1 if c1[k]!=c2[k]]
 result=json.loads((d/'result.json').read_text())
 t=dest/n;t.mkdir(exist_ok=True,parents=True)
 row=dict(case=n,control=base(n),changed_keys='|'.join(changed),old='|'.join(c1[k] for k in changed),new='|'.join(c2[k] for k in changed),outcome=result['status'],binary_sha256=result['binary_sha256'],safety='SIMULATION_ONLY;BLOCKED;BLOCKED;NO-GO' if run(d) else 'NO_PUBLICATION')
 for folder,label in [(before,'Before'),(d,'After')]:
  copy(folder/'customer.ini',t/(label+'_Config.ini'))
  rd=run(folder)
  if rd:
   copy(rd/'CUSTOMER_VSIM_001_SIM_ONLY.nc',t/(label+'.nc'))
   copy(rd/'Machine_Axis_Trajectory.csv',t/(label+'_Trajectory.csv'))
   a,b,F,info=load(rd)
   row.update({label+'_'+k:v for k,v in info.items()})
   if label=='Before':aa,bb,FF=a,b,F
   else:
    # Pair same normalized block fraction. Never assume equal timestamps
    # or subtract unlike feed units, e.g. inverse minutes and XZ mm/s.
    def diff(X,Y):
     return [np.max(abs(x-np.interp(np.linspace(0,1,len(x)),np.linspace(0,1,len(y)),y))) for x,y in zip(X.T,Y.T)]
    row.update(zip(['delta_u','delta_sag','delta_X','delta_Z','delta_B','delta_C','delta_spin'],diff(a[:,1:],aa[:,1:])))
    row.update(zip(['delta_nx','delta_nz'],diff(b,bb)))
    if np.isfinite(FF[0,1])==np.isfinite(F[0,1]):
     row['delta_F']=diff(F[:,:1],FF[:,:1])[0]
     if np.isfinite(F[0,1]):row.update(delta_Epos=abs(F[0,1]-FF[0,1]),delta_Eneg=abs(F[0,2]-FF[0,2]))
    row['same_grid']=np.array_equal(aa[:,0],a[:,0])
  else:row['error']=result['error']
 for name in ['result.json','execution.log','independent.json']:
  if (d/name).exists():copy(d/name,t/name)
 save(t/'Parameter_Sensitivity_Result.csv',[row]);rows.append(row)
assert len({r['binary_sha256'] for r in rows})==1
save(dest/'PARAMETER_SENSITIVITY_RESULTS.csv',rows)
print(len(rows),'pairs including control cases; identical binary',rows[0]['binary_sha256'])
print('multi',[(r['case'],r['changed_keys']) for r in rows if '|' in r['changed_keys']])

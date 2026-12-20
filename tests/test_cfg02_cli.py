#!/usr/bin/env python3
import hashlib, json, pathlib, subprocess, sys, tempfile
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'python'))
from independent_cfg02 import verify
binary=pathlib.Path(sys.argv[1]).resolve();root=pathlib.Path(sys.argv[2]).resolve();digest=hashlib.sha256(binary.read_bytes()).hexdigest()
with tempfile.TemporaryDirectory(prefix='cfg02_test_') as d:
 d=pathlib.Path(d)
 base=(root/'config/examples/b_axis.ini').read_text().replace('machining_diameter=8.3','machining_diameter=1').replace('sample_period_s=0.0005','sample_period_s=0.001')
 def run(name,text,ok=True):
  p=d/name;p.mkdir();cfg=p/'customer.ini';cfg.write_text(text)
  r=subprocess.run([str(binary),'--all','--config',str(cfg),'--assume-mm-for-simulation'],cwd=p,capture_output=True,text=True)
  if not ok:
   assert r.returncode!=0 and not list(p.rglob('*.nc')),(name,r.stdout,r.stderr);return r.stderr
  assert r.returncode==0,(name,r.stderr,r.stdout);rd=next((p/'outputs').glob('history/run-*'));result=verify(rd)
  r2=subprocess.run([str(binary),'--verify','--config',str(cfg),'--run-dir',str(rd),'--assume-mm-for-simulation'],cwd=p,capture_output=True,text=True);assert r2.returncode==0,r2.stderr
  return rd,result
 a,ra=run('L84',base);b,rb=run('L100',base.replace('vertex_to_B_axis_center_distance=84.899','vertex_to_B_axis_center_distance=100'))
 assert abs(ra['first'][0]-rb['first'][0])>1 and ra['nc_sha256']!=rb['nc_sha256'];assert ra['first'][2]==rb['first'][2]
 cap=base.replace('tool_hypothesis=NONE','tool_hypothesis=HYPOTHETICAL_CAP_R2_OD_CHORD_FIXED_GAUGE');c,rc=run('cap',cap);e,re=run('arm',cap.replace('cantilever_distance_mm=67','cantilever_distance_mm=68'));assert rc['nc_sha256']!=re['nc_sha256'];assert (c/'outputs/Tool_Center_Trajectory.csv').is_file()
 assert abs((rc['last'][0]-rc['first'][0])-(re['last'][0]-re['first'][0]))<3e-9
 assert 'hypothetical topology' in run('no_hyp',base.replace('hypothesis=HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET','hypothesis=NONE'),False)
 assert 'curvature' in run('cap_full',cap.replace('machining_diameter=1','machining_diameter=8.3'),False)
 assert 'cap boundary' in run('cap_angle',cap.replace('installation_angle_deg=45','installation_angle_deg=60'),False)
 assert 'protected' in run('safety',base.replace('production_approved=false','production_approved=true'),False)
 assert 'BLOCKED' in run('D19',base.replace('machining_diameter=1','machining_diameter=19'),False)
 # Test stale/corrupt NC rejection. Manifest digest protects the binding.
 nc=a/'outputs/CUSTOMER_VSIM_001_XZB_CANDIDATE_SIM_ONLY.nc';txt=nc.read_text();nc.write_text(txt.replace('N15 G56','N15 G55',1))
 r=subprocess.run([str(binary),'--verify','--config',str(d/'L84/customer.ini'),'--run-dir',str(a),'--assume-mm-for-simulation'],cwd=d,capture_output=True,text=True);assert r.returncode!=0
 assert hashlib.sha256(binary.read_bytes()).hexdigest()==digest
 print('CFG02 candidate CLI, independent algebraic/Decimal, L/arm, fail-closed and same binary tests PASS')

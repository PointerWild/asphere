#!/usr/bin/env python3
import configparser,csv,hashlib,json,re,subprocess,sys,tempfile
from pathlib import Path

def require(c,m):
    if not c:raise RuntimeError(m)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    binary=Path(sys.argv[1]).resolve();project=Path(sys.argv[2]).resolve();original=(project/'config/examples/virtual.ini').read_text(encoding='utf-8');sha=digest(binary);checks=[]
    def checked(condition,label):require(condition,label);checks.append(label)
    with tempfile.TemporaryDirectory() as td:
        work=Path(td);cfg=work/'input.ini';cfg.write_text(original,encoding='utf-8')
        def cli(*args):return subprocess.run([str(binary),*map(str,args)],cwd=work,capture_output=True,text=True,timeout=45)
        def run(text=original,extra=(),expected=0):
            cfg.write_text(text,encoding='utf-8');before=set((work/'outputs').glob('history/run-*'));p=cli('--all','--config',cfg,'--assume-mm-for-simulation',*extra)
            checked(p.returncode==expected,'run expected exit '+str(expected)+' '+p.stderr[-120:])
            if expected:
                checked(set((work/'outputs').glob('history/run-*'))==before,'failed run publishes nothing');checked(not list((work/'outputs').glob('.cfg01-stage-*')),'failed staging removed');return p,None,None
            m=re.search(r'^RUN_DIRECTORY=(.+)$',p.stdout,re.M);checked(m is not None,'run path printed');path=Path(m[1]);out=path/'outputs';man=json.loads((out/'Run_Manifest.json').read_text());nc=out/man['nc_file'];checked(path not in before,'fresh run directory');checked(man['original_config_sha256']==digest(cfg)==digest(out/'Input_Config.ini'),'input digest');checked(man['effective_config_sha256']==digest(out/'Effective_Config.ini'),'effective digest');checked(man['nc_sha256']==digest(nc),'NC digest');checked(man['inherited_midpoint_fixture']=='PASS' and man['EXPORT_SCOPE']=='SIMULATION_ONLY' and man['PRODUCTION_APPROVAL']=='NO-GO','manifest safety and midpoint gate');return p,path,man
        checked(cli('--validate-config','--config',cfg).returncode==0,'validate-config')
        checked(not (work/'outputs').exists(),'validate-config no output')
        shown=cli('--show-config','--config',cfg);checked(shown.returncode==0 and 'C_speed_deg_s=1200' in shown.stdout,'show-config derived value')
        checked(cli('--all','--config',cfg).returncode==2,'missing explicit mm assumption rejected')
        _,path0,m0=run();old_nc=path0/'outputs'/m0['nc_file'];old_sha=digest(old_nc)
        changed=original.replace('virtual_feed_mm_s=0.1','virtual_feed_mm_s=0.2').replace('sample_period_s=0.005','sample_period_s=0.0025').replace('workpiece_rpm=200','workpiece_rpm=300').replace('geometry_sample_count=501','geometry_sample_count=101')
        _,path1,m1=run(changed);checked(m1['duration_s']<m0['duration_s'] and m1['actual_sample_period_s']<=.0025,'same program feed and sampling actual')
        with (path1/'outputs/Full_Diameter_Axis_Trajectory.csv').open() as f:rows=list(csv.DictReader(f));checked(float(rows[-1]['c_unwrapped_deg'])==1800*float(rows[-1]['time_s']),'new C phase actual');checked(all(float(r['tool_rpm_virtual'])==200 for r in rows),'tool remains independent');checked(sum(float(r['x_virtual_mm_assumption'])==0 for r in rows)==1,'one center')
        checked(sum(1 for _ in (path1/'outputs/Full_Diameter_Workpiece_Profile.csv').open())==102,'geometry sampling actual')
        checked(digest(binary)==sha,'executable SHA unchanged');checked(digest(old_nc)==old_sha,'previous result unchanged')
        _,path2,m2=run(extra=('--virtual-feed-mm-s','0.2'));checked(m2['cli_feed_override'] and abs(m2['requested_feed_mm_s']-.2)<1e-14,'CLI feed override recorded');checked('virtual_feed_mm_s=0.20000000000000001' in (path2/'outputs/Effective_Config.ini').read_text(),'CLI effective snapshot')
        verify=cli('--verify','--config',path2/'outputs/Effective_Config.ini','--assume-mm-for-simulation','--run-dir',path2);checked(verify.returncode==0,'verify exact snapshot')
        nc2=path2/'outputs'/m2['nc_file'];nc2.write_bytes(nc2.read_bytes()+b'\n');checked(cli('--verify','--config',path2/'outputs/Effective_Config.ini','--assume-mm-for-simulation','--run-dir',path2).returncode==2,'tampered NC digest rejected')
        run(original.replace('machining_diameter=8.3','machining_diameter=19'),expected=2)
        run(original.replace('sample_period_s=0.005','sample_period_s=0.02'),expected=2)
        run(original.replace('target_x_midpoint_error_mm=UNSPECIFIED','target_x_midpoint_error_mm=1e-10'),expected=2)
        run(original.replace('target_z_midpoint_error_mm=UNSPECIFIED','target_z_midpoint_error_mm=0.00005').replace('sample_period_s=0.005','sample_period_s=0.02'),expected=2)
        run(original.replace('max_trajectory_segments=2000000','max_trajectory_segments=100'),expected=2)
        run(original.replace('production_approved=false','production_approved=true'),expected=2)
        run(original,extra=('--virtual-feed-mm-s','0.1oops'),expected=2)
        run(original.replace('output_directory=outputs','output_directory=../escape'),expected=2)
        p,_,_=run(original.replace('virtual_feed_mm_s=0.1','virtual_feed_mm_s=10').replace('velocity_search_max_iterations=80','velocity_search_max_iterations=120'),expected=2);checked('search iterations=120' in p.stderr,'advanced search count executed on inherited rejection branch')
        # The limit genuinely clips progress; no claim that the independent unconstrained fixture solves this case.
        _,_,limited=run(original.replace('X_max_velocity=250','X_max_velocity=0.08'));checked(abs(limited['feasible_feed_limit_mm_s']-.08)<1e-14,'axis constraint actual clipped feed')
        # A2 is consumed by the actual geometry kernel and changes the emitted trajectory.
        _,changedpath,am=run(original.replace('A2=0','A2=0.0001').replace('machining_diameter=8.3','machining_diameter=4'))
        _,controlpath,cm=run(original.replace('machining_diameter=8.3','machining_diameter=4'));checked(am['nc_sha256']!=cm['nc_sha256'],'asphere coefficient actually changes NC')
        # Tool evidence can change its report but does not enable compensation.
        _,_,em=run(original.replace('outer_diameter=3','outer_diameter=3.1'));checked(em['nc_sha256']==m0['nc_sha256'],'unapplied tool evidence does not silently alter trajectory')
        # Valid stricter target and output directory are real controls, not aliases.
        text=original.replace('target_x_midpoint_error_mm=UNSPECIFIED','target_x_midpoint_error_mm=0.000004').replace('output_directory=outputs','output_directory=outputs_test')
        cfg.write_text(text,encoding='utf-8');p=cli('--all','--config',cfg,'--assume-mm-for-simulation');checked(p.returncode==0 and len(list((work/'outputs_test').glob('history/run-*')))==1,'configured output dir and attainable target')
        # Legacy half mode is exercised via unified schema, then independently compared with original legacy CLI output below.
        half=original.replace('path_mode=FULL_DIAMETER','path_mode=LEGACY_HALF_DIAMETER').replace('machining_diameter=8.3','machining_diameter=0');_,halfpath,hm=run(half);checked(hm['start_x']==0 and hm['end_x']==4.15,'unified legacy half path')
        compat=work/'compat';compat.mkdir();p=subprocess.run([str(binary),'--all','--config',str(project/'config/legacy/customer_part_a.ini'),'--assume-mm-for-simulation','--virtual-feed-mm-s','0.1'],cwd=compat,capture_output=True,text=True,timeout=45);checked(p.returncode==0,'legacy original config CLI');checked(digest(halfpath/'outputs'/hm['nc_file'])==digest(compat/'outputs/CUSTOMER_VSIM_001_SIM_ONLY.cn'),'unified half exact legacy NC')
        checked(digest(binary)==sha,'final executable SHA unchanged')
    print('CFG01 CLI checks=',len(checks),'PASS; same binary SHA=',sha)
    for label in checks:print('PASS',label.splitlines()[0])
if __name__=='__main__':main()

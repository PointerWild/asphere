"""Destructive cases are restricted to a temporary directory."""
import fcntl, hashlib, json, os, re, resource, signal, subprocess, sys, tempfile
from pathlib import Path
if not __debug__:raise RuntimeError('Assertions required')
exe, driver, repo=map(Path,sys.argv[1:])
sha=lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
def tree(p):return {str(f.relative_to(p)):sha(f) for f in p.rglob('*') if f.is_file()}
def short_write():
    signal.signal(signal.SIGXFSZ,signal.SIG_IGN)
    resource.setrlimit(resource.RLIMIT_FSIZE,(16384,16384))
def change(s,k,v):
    result,n=re.subn('^'+k+'=.*$',k+'='+str(v),s,flags=re.M)
    assert n==1,k
    return result
def call(*args,error=None,inject='',limit=False,code=2):
    p=subprocess.run([driver if inject else exe,*args],text=True,capture_output=True,
        env={**os.environ,'CFG03_INJECT':inject},preexec_fn=short_write if limit else None)
    if error is not None:
        assert p.returncode==code and error in p.stderr+p.stdout,(error,p)
        print('Rejected',repr(error),p.returncode,p.stderr.splitlines()[-1])
    else:assert p.returncode==0,p
    return p.stdout
def read(p):return json.loads(p.read_bytes())
def run(*a,**kw):return call('--all',mm,*a,**kw)
def verify(*a,**kw):return call('--verify',mm,'--run-dir',history,*a,**kw)
def checked(stdout):
    path=Path(re.search('^RUN_DIRECTORY=(.*)$',stdout,re.M)[1])
    md=read(latest/'Run_Manifest.json')
    assert path.name=='run-'+md['run_id'] and last().get('latest_run_id')==md['run_id']
    assert list(latest.glob('*.nc'))==[nc] and sha(nc)==sha(path/'CUSTOMER_VSIM_001_SIM_ONLY.nc')==md['nc_sha256']
    for f in latest.iterdir():
        if f.name not in ['Run_Manifest.json','machining.nc']:
            assert sha(f)==sha(path/f.name) and not f.samefile(path/f.name)
    return path
def last():return read(root/'Last_Attempt.json')
mm='--assume-mm-for-simulation'
digest=sha(exe)
with tempfile.TemporaryDirectory() as d:
    os.chdir(d)
    root=Path('outputs');latest=root/'latest';nc=latest/'machining.nc'
    conf=Path('config/customer.ini');conf.parent.mkdir()
    fixed=(repo/'config/examples/b_axis.ini').read_text()
    base=change(fixed,'machining_diameter','.2')
    conf.write_text(base)
    call('--all',error='explicit mm')
    assert not latest.exists() and last()['status']=='FAIL'
    first=checked(run())
    original=tree(first)
    conf.write_text(change(base,'vertex_to_B_axis_center_distance',75.227))
    history=checked(call('--generate',mm))
    assert history!=first and original==tree(first)
    verify()
    view=tree(latest);prior=tree(root/'history')
    for cmd in ['--validate-config','--show-config','--geometry']:call(cmd)
    call('--validate-config','--config','config/no_such.ini',error='regular file')
    for k,v,err in [('machining_diameter',19,'BLOCKED'),('model','UNKNOWN','unknown kinematics'),
            ('sample_period_s',0,'nonpositive'),('geometry_sample_count','501.9','integer'),
            ('geometry_sample_count','9'*100,'overflow'),('sample_period_s','1e900','numeric'),
            ('sample_period_s','0.5ms','numeric'),('K','NaN','numeric'),('A4','Inf','numeric'),
            ('simulation_only','1','protected'),('compensation','ON','protected'),
            ('output_directory','../bad','unsafe'),('target_x_midpoint_error_mm','1e-16','target not met')]:
        conf.write_text(change(base,k,v));run(error=err)
    for txt,err in [(base+'\n[unknown]\n','unknown configuration section'),(base+'\nfoo=0\n','unknown configuration key'),
                    (base+'\nline_number_step=10\n','duplicate config key'),(base.replace('A2=0\n',''),'missing required')]:
        conf.write_text(txt);run(error=err)
    conf.write_text(change(base,'virtual_feed_mm_s','1e-1'));call('--validate-config')
    for inject,reason in [('close','injected close'),('readback','readback mismatch')]:
        run(inject=inject,error=reason)
    run(limit=True,error='failed writing file')
    assert tree(latest)==view and tree(root/'history')==prior and last()['status']=='FAIL'
    assert last()['latest_run_id']==history.name[4:]
    conf.write_text(change(base,'output_directory','outputs_alt'))
    checked_alt=run()
    assert 'outputs_alt/history' in checked_alt and tree(latest)==view and tree(root/'history')==prior
    conf.write_text(base)
    run('--config',latest/'Input_Config.ini',error='overlaps')
    Path('outputs_link').symlink_to(root,target_is_directory=True)
    conf.write_text(change(base,'output_directory','outputs_link'));run(error='symlink')
    conf.write_text(base)
    (latest/'personal.txt').write_text('preserve')
    run(error='unexpected latest');assert (latest/'personal.txt').read_text()=='preserve'
    (latest/'personal.txt').unlink()
    nc.write_text('edited')
    assert tree(root/'history')==prior
    fd=os.open(root,os.O_RDONLY)
    fcntl.flock(fd,fcntl.LOCK_EX);run(error='busy');os.close(fd)
    run(inject='interrupt',error='HYPOTHETICAL_SIMULATION',code=71)
    assert nc.read_text()=='edited' and (root/'.cfg03-pending').is_file()
    history=root/'history'/('run-'+(root/'.cfg03-pending').read_text())
    verify(error='history not committed')
    history=checked(run())
    assert len(list(root.glob('.interrupted-*')))==1 and not (root/'.cfg03-pending').exists()
    run(inject='after_commit',error='HYPOTHETICAL_SIMULATION',code=71)
    assert (root/'.cfg03-pending').read_text()==(latest/'.cfg03-run').read_text()
    history=checked(run());assert len(list(root.glob('.interrupted-*')))==1
    # Coordinate two actual writer processes by waiting until the first holds the directory lock.
    conf.write_text(fixed)
    p=subprocess.Popen([exe,'--all',mm],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    import time
    for _ in range(500):
        if list(root.glob('.cfg03-stage-*')):break
        time.sleep(.005)
    run(error='busy')
    stdout,stderr=p.communicate(timeout=150)
    assert p.returncode==0,stderr
    checked(stdout)
    conf.write_text(base)
    h=history/'outputs';md=h/'Run_Manifest.json';file=h/read(md)['nc_file']
    data=file.read_text();manifest=md.read_text()
    def tamper(bad,reason):
        file.write_text(bad)
        (history/'CUSTOMER_VSIM_001_SIM_ONLY.nc').write_text(bad)
        md.write_text(manifest.replace(json.loads(manifest)['nc_sha256'],sha(file)))
        verify(error=reason)
    lines=data.splitlines(True)
    tamper(''.join(lines[:4]+lines[5:]),'G1 numbering')
    tamper(''.join(lines[:4]+lines[3:]),'G1 numbering')
    tamper(data.replace('G56','G55',1),'datum')
    tamper(re.sub(' F[0-9.]+',' F2.000000000000',data,count=1),'E envelope')
    tamper(re.sub(' E[0-9.]+',' E2.000000',data,count=1),'E envelope')
    tamper(re.sub(' X[-0-9.]+',' XNaN',data,count=1),'candidate')
    file.write_text(data);(history/'CUSTOMER_VSIM_001_SIM_ONLY.nc').write_text(data)
    verify(error='digest mismatch')
    md.write_text(manifest);verify()
    (h/'Effective_Config.ini').write_text('wrong');verify(error='effective config differs')
    assert sha(exe)==digest
    print('PASS publication recovery, faults, tamper, lock and input isolation')

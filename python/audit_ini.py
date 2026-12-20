"""One-field authorization/diagnostic tests. All runs use the same compiled executable."""
from pathlib import Path
import configparser,re,sys,hashlib,subprocess,csv,json
assert __debug__
p=Path(__file__).resolve().parents[1]
bin=Path(sys.argv[1]).resolve();out=Path(sys.argv[2]).resolve()
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
original=sha(bin)
def change(s,key,value):
    updated,n=re.subn('^'+re.escape(key)+'=.*$',key+'='+str(value),s,flags=re.M)
    assert n==1
    return updated
def run(name,source,expect):
    d=out/name;d.mkdir(parents=True,exist_ok=False);file=d/'customer.ini';file.write_text(source)
    r=subprocess.run([bin,'--all','--config',file,'--assume-mm-for-simulation'],cwd=d,capture_output=True,text=True)
    (d/'execution.log').write_text(r.stdout+r.stderr)
    assert sha(bin)==original
    assert (r.returncode==0)==expect,(name,r.stderr)
    result={'case':name,'binary_sha256':original,'config_sha256':sha(file),'exit_code':r.returncode}
    if expect:
        rd=next(d.glob('outputs*/history/run-*'));md=json.loads((rd/'Run_Manifest.json').read_text())
        assert sha(rd/'CUSTOMER_VSIM_001_SIM_ONLY.nc')==md['nc_sha256']
        result.update(nodes=md['nodes'],duration_s=md['duration_s'],nc_sha256=md['nc_sha256'],run_relative=str(rd.relative_to(out)),status='PASS')
    else:
        assert not list(d.rglob('*.nc')) and not list(d.rglob('*.cn'))
        result.update(status='EXPECTED_REJECT',error=r.stderr.splitlines()[-1])
    (d/'result.json').write_text(json.dumps(result,indent=2))
    print(name,result['status'])
    return result
default=(p/'config/examples/virtual.ini').read_text();small=change(change(default,'machining_diameter',1),'sample_period_s',.001)
control=run('legacy_control',small,True)
for key in '''config_schema_version direction pass_count geometry_scope speed_status radial_acceleration_status jerk_status axis_mapping contact_profile effective_contact_radius angle_reference compensation additional_data_status object_id approval_status length_unit coordinate_decimals feed_decimals simulation_only production_approved allow_machine_export line_number_start g56_line_number line_number_step'''.split():
    val={'direction':'RIGHT_TO_LEFT','pass_count':2,'production_approved':'true','allow_machine_export':'true','simulation_only':'false','coordinate_decimals':10,'feed_decimals':9,'line_number_start':11,'line_number_step':5,'g56_line_number':14,'compensation':'APPLIED','config_schema_version':2,'effective_contact_radius':2}.get(key,'INVALID')
    run('lock_'+key,change(small,key,val),False)
for key,val in [('model','PARAMETRIC_KINEMATICS_SIM'),('hypothesis','HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET'),('tool_hypothesis','HYPOTHETICAL_CAP_R2_OD_CHORD_FIXED_GAUGE')]:
    run('lock_'+key,change(small,key,val),False)
for key,val in [('output_directory','outputs_trial'),('vertex_to_B_axis_center_distance',100)]:
    result=run('legacy_'+key,change(small,key,val),True)
    assert result['nc_sha256']==control['nc_sha256']
half=change(change(default,'machining_diameter',0),'path_mode','LEGACY_HALF_DIAMETER')
run('half',half,True)
run('path_change_only',change(default,'path_mode','LEGACY_HALF_DIAMETER'),False)
run('legacy_high',change(default,'virtual_feed_mm_s',10),False)
run('default',default,True)
run('legacy_full_L100',change(default,'vertex_to_B_axis_center_distance',100),True)
run('legacy_format',change(small,'dialect','GM5_XZB_CANDIDATE'),True)
print('binary sha256',original)

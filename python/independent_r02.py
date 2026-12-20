#!/usr/bin/env python3
"""Independent Decimal geometry, time-law and strict NC text checks. No C++ imports.
Run from anywhere: python3 python/independent_r02.py --root .
CTest uses --binary to generate in a fresh temporary directory.
"""
import argparse, configparser, csv, hashlib, json, math, re, subprocess, tempfile
from decimal import Decimal as D, localcontext
from pathlib import Path

NAME='CUSTOMER_VSIM_001_R02_FULL_DIAMETER_SIM_ONLY.nc'

def check(ok,msg):
    if not ok: raise ValueError(msg)

def verify(root, cfgpath, feed):
    ini=configparser.ConfigParser(); check(bool(ini.read(cfgpath,encoding='utf-8')),'configuration readable')
    # CFG01 reference consumes the exact effective snapshot, verifies its digest and NC digest.
    # This independent fixture intentionally checks only cases with an unclipped commanded acceleration/feed.
    if 'project' in ini and ini['project'].get('config_schema_version')=='1':
        manifest=json.loads((root/'outputs/Run_Manifest.json').read_text())
        check(hashlib.sha256((root/'outputs/Input_Config.ini').read_bytes()).hexdigest()==manifest['original_config_sha256'],'input snapshot digest')
        check(hashlib.sha256(cfgpath.read_bytes()).hexdigest()==manifest['effective_config_sha256'],'effective snapshot digest')
        check(hashlib.sha256((root/'outputs'/NAME).read_bytes()).hexdigest()==manifest['nc_sha256'],'NC digest')
        check(D(ini['motion']['virtual_feed_mm_s'])==D(feed),'effective feed agreement')
        check(manifest['EXPORT_SCOPE']=='SIMULATION_ONLY' and manifest['PRODUCTION_APPROVAL']=='NO-GO','manifest safety')
        check(abs(D(str(manifest['feasible_feed_limit_mm_s']))-D(feed))<D('1e-12'),'reference fixture feed not clipped')
        check(abs(D(str(manifest['actual_acceleration_mm_s2']))-D(ini['virtual_motion']['virtual_radial_acceleration_mm_s2']))<D('1e-12'),'reference fixture acceleration not clipped')
    radius=D(ini['toolpath']['machining_diameter'])/2
    c=1/D(ini['asphere']['R0']); k=D(ini['asphere']['K'])
    coeff={n:D(ini['asphere'][f'A{n}']) for n in range(2,21,2)}
    accel=D(ini['virtual_motion']['virtual_radial_acceleration_mm_s2']); v=D(feed)
    # This independent fixture is for the historical demonstration where requested
    # feed and configured acceleration are not clipped by derived virtual limits.
    distance=2*radius; peak=min(v,(distance*accel).sqrt()); ta=peak/accel
    tc=(distance-peak*peak/accel)/peak; total=2*ta+tc
    rpm=D(ini['spindles']['workpiece_rpm']); toolrpm=D(ini['spindles']['tool_rpm'])
    if 'project' in ini:
        check(abs(D(ini['virtual_motion']['C_speed_deg_s'])-6*rpm)<D('1e-9'),'derived C speed')
    def sag(x):
        q=1-(1+k)*c*c*x*x
        if q<=0: raise ValueError('domain')
        # Different algebraic form from runtime, evaluated at 60 digits.
        z=(1-q.sqrt())/((1+k)*c) if (1+k)*c else c*x*x/2
        return z+sum(a*x**n for n,a in coeff.items())
    def slope(x):
        h=D('1e-20'); return (sag(x+h)-sag(x-h))/(2*h)
    def ref_x(t):
        if t<=ta: return -radius+accel*t*t/2
        if t>=total-ta: return radius-accel*(total-t)**2/2
        return -radius+peak*(t-ta/2)
    def ref_vel(t): return min(accel*t,peak,accel*(total-t))
    rows=list(csv.DictReader((root/'outputs/Full_Diameter_Axis_Trajectory.csv').open()))
    contacts=list(csv.DictReader((root/'outputs/Full_Diameter_Contact_Path.csv').open()))
    lines=(root/'outputs'/NAME).read_text().splitlines(); check(len(lines)>17,'file length')
    blocks=[]
    for i,line in enumerate(lines):
        m=re.fullmatch(r'N(\d+) (.+)',line); check(m is not None,f'line {i+1} N number')
        n=int(m[1]);check(n==(10 if i==0 else 15 if i==1 else 10*i) and n<=4294967295,f'line {i+1} numbering');blocks.append(m[2])
    check(blocks[0]=='G90' and blocks[2:4]==['G21','G93'],'modes');
    pattern=r'([+-]?\d+\.\d{9})'
    datum=re.fullmatch(r'G56 X'+pattern+r' Z'+pattern,blocks[1]);check(datum is not None,'G56 grammar')
    check(sum(b.startswith('G56 ') for b in blocks)==1,'one datum')
    for meta in ['STATUS: SIMULATION_ONLY','PRODUCTION_APPROVED = FALSE','ALLOW_MACHINE_EXPORT = FALSE','GM5_NATIVE: NOT_VERIFIED','SCOPE: CONDITIONAL_ASP_ONLY; FULL_POLISH_PROFILE_BLOCKED']:
        check(f'( {meta} )' in blocks,'metadata '+meta)
    i0=next(i for i,b in enumerate(blocks) if b.startswith('G0 ')); check(i0==15,'initial record order')
    re0=r'G0 X'+pattern+r' Z'+pattern+r' B'+pattern+r' C'+pattern
    m=re.fullmatch(re0,blocks[i0]);check(m is not None,'initial record grammar');initial=tuple(D(a) for a in m.groups())
    check((D(datum[1]),D(datum[2]))==initial[:2],'datum matches initial XZ')
    check(blocks[i0+1].startswith('M3 S') and D(blocks[i0+1].split('S')[1])==toolrpm,'tool spindle')
    check(blocks[-2:]==['M5','M30'],'end sequence')
    motion=blocks[i0+2:-2]; check(len(motion)+1==len(rows)==len(contacts),'node counts')
    parsed=[(D(0),*initial)];time=D(0)
    for i,b in enumerate(motion):
        m=re.fullmatch(r'G1 X'+pattern+r' Z'+pattern+r' B'+pattern+r' C'+pattern+r' F(\d+\.\d{6,15})',b)
        check(m is not None,f'G1 grammar {i}');x,z,B,C,F=map(D,m.groups());check(F>0,'positive F');time+=60/F
        parsed.append((time,x,z,B,C))
    check(parsed[0][1]==-radius and parsed[-1][1]==radius,'signed endpoints')
    check(sum(q[1]==0 for q in parsed)==1,'unique center');check(all(b[1]>a[1] and b[0]>a[0] and b[4]>a[4] for a,b in zip(parsed,parsed[1:])),'monotone X/time/C')
    maxima={k:0. for k in ['reference_x_mm','reference_z_mm','reference_b_deg','reference_c_deg','reference_x_velocity_mm_s','normal_vector','nc_x_mm','nc_z_mm','nc_b_deg','nc_c_deg','nc_time_s','midpoint_x_mm','midpoint_z_mm','midpoint_b_deg','midpoint_c_deg']}
    def err(name,a,b): maxima[name]=max(maxima[name],abs(float(a-b)))
    arc=0.;arcprev=None;center=None
    for i,(row,contact,point) in enumerate(zip(rows,contacts,parsed)):
        t,x,z,B,C=map(D,[row['time_s'],row['x_virtual_mm_assumption'],row['z_virtual_mm_assumption'],row['b_virtual_deg'],row['c_unwrapped_deg']]);rv=D(row['r_numeric']);check(abs(rv-abs(x))<D('1e-14'),'radius is abs signed x')
        for a,b,name in zip(point,[t,x,z,B,C],['nc_time_s','nc_x_mm','nc_z_mm','nc_b_deg','nc_c_deg']): err(name,a,b)
        rx=ref_x(t); rz=sag(rx); p=slope(rx); rb=D(str(math.degrees(math.atan2(-float(p),1.))))
        err('reference_x_mm',x,rx);err('reference_z_mm',z,rz);err('reference_b_deg',B,rb);err('reference_c_deg',C,6*rpm*t)
        err('reference_x_velocity_mm_s',D(row['x_velocity_mm_s']),ref_vel(t))
        norm=(1+p*p).sqrt();err('normal_vector',D(contact['normal_x']),-p/norm);err('normal_vector',D(contact['normal_z']),1/norm)
        check(contact['scope']=='GEOMETRIC_CONTACT_CANDIDATE_ONLY','contact scope')
        check(D(row['workpiece_rpm_virtual'])==rpm and D(row['tool_rpm_virtual'])==toolrpm,'spindle evidence')
        for col,limit in [('x_velocity_mm_s','X_max_velocity'),('z_velocity_mm_s','Z_max_velocity'),('b_velocity_deg_s','B_max_velocity'),('x_acceleration_mm_s2','X_max_acceleration'),('z_acceleration_mm_s2','Z_max_acceleration'),('b_acceleration_deg_s2','B_max_acceleration')]:
            check(abs(D(row[col]))<=D(ini['virtual_motion'][limit])+D('1e-7'),'sampled virtual limit '+col)
        if x==0: center={'index_zero_based':i,'time_s':float(t),'x_velocity_mm_s':float(row['x_velocity_mm_s']),'z':float(z),'B_deg':float(B),'C_deg':float(C)}
        if i:
            a=parsed[i-1]; tm=(point[0]+a[0])/2; xx=ref_x(tm);zz=sag(xx);bb=D(str(math.degrees(math.atan2(-float(slope(xx)),1.))))
            for name,j,reference in [('midpoint_x_mm',1,xx),('midpoint_z_mm',2,zz),('midpoint_b_deg',3,bb),('midpoint_c_deg',4,6*rpm*tm)]:err(name,(point[j]+a[j])/2,reference)
    check(center is not None and center['x_velocity_mm_s']>0,'no center stop')
    for n in ['nc_x_mm','nc_z_mm','nc_b_deg','nc_c_deg']: check(maxima[n]<=1.1e-9,n)
    for n in ['reference_x_mm','reference_z_mm','reference_b_deg','reference_c_deg','reference_x_velocity_mm_s','normal_vector']:check(maxima[n]<=1e-9,n)
    check(maxima['nc_time_s']<=1e-8,'time reconstruction')
    midpoint_fixture_pass=maxima['midpoint_z_mm']<1e-5 and maxima['midpoint_b_deg']<1e-3
    # Simpson integration of analytic curve speed, independent diagnostic, NOT an interval bound.
    def length(n):
        dx=2*radius/n
        return float(dx/3*sum((1 if j in (0,n) else 4 if j%2 else 2)*(1+slope(-radius+j*dx)**2).sqrt() for j in range(n+1)))
    l1=length(2000); l2=length(4000)
    stats={'status':'PASS_CONDITIONAL_ASP_ONLY' if midpoint_fixture_pass else 'FAIL_INHERITED_MIDPOINT_FIXTURE','midpoint_fixture_pass':midpoint_fixture_pass,'scope':'SIMULATION_ONLY; full polish D19 BLOCKED; tool center BLOCKED','nodes':len(rows),'g1_blocks':len(motion),'nc_lines':len(lines),'last_N':int(lines[-1].split()[0][1:]),'diameter_mm_assumption':float(2*radius),'contact_candidate_start_x':float(parsed[0][1]),'contact_candidate_end_x':float(parsed[-1][1]),'nc_datum_x':float(datum[1]),'nc_datum_z':float(datum[2]),'duration_s':float(total),'workpiece_phase_deg':float(6*rpm*total),'tool_phase_deg_diagnostic':float(6*toolrpm*total),'center':center,'profile_arc_length_mm_assumption':l2,'simpson_refinement_difference_mm':abs(l2-l1),'tool_center_path_length':None,'max_errors':maxima,'method':'60-digit Decimal alternate sag; centered difference slope h=1e-20; all nodes and segment midpoints; no continuous interval or physical claim'}
    (root/'reports').mkdir(exist_ok=True);(root/'reports/INDEPENDENT_R02_RESULTS.json').write_text(json.dumps(stats,indent=2)+'\n')
    with (root/'reports/INDEPENDENT_R02_ERRORS.csv').open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(['metric','max_abs']);wr.writerows(maxima.items())
    with (root/'outputs/Full_Diameter_Spindle_Phase_Diagnostic.csv').open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(['time_s','workpiece_phase_deg','tool_phase_deg_from_constant_virtual_rpm','scope']);wr.writerows((r['time_s'],r['c_unwrapped_deg'],str(6*toolrpm*D(r['time_s'])),'VIRTUAL_ONLY_NOT_MEASURED') for r in rows)
    print(json.dumps(stats,indent=2)); check(midpoint_fixture_pass,'inherited midpoint fixture tolerances')
    if 'precision_targets' in ini:
        for axis in ['x','z']:
            target=ini['precision_targets']['target_'+axis+'_midpoint_error_mm']
            if target!='UNSPECIFIED':check(D(str(maxima['midpoint_'+axis+'_mm']))<=D(target),'explicit user midpoint target '+axis)
    return stats

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);ap.add_argument('--binary',type=Path);ap.add_argument('--feed',default=None);ap.add_argument('--effective',action='store_true',help='verify a completed CFG01 run using its effective snapshot');a=ap.parse_args();a.root=a.root.resolve();cfg=a.root/'config/legacy/customer_r02.ini'
    if a.effective:
        if a.binary or a.feed is not None: ap.error('--effective reads run snapshot, no CLI feed or binary')
        cfg=a.root/'outputs/Effective_Config.ini';ini=configparser.ConfigParser();ini.read(cfg,encoding='utf-8');a.feed=ini['motion']['virtual_feed_mm_s']
    else: a.feed=a.feed or '0.1'
    with localcontext() as ctx:
        ctx.prec=60
        if a.binary:
            with tempfile.TemporaryDirectory() as td:
                root=Path(td);subprocess.run([str(a.binary.resolve()),'--all','--config',str(cfg),'--assume-mm-for-simulation','--virtual-feed-mm-s',a.feed],cwd=root,check=True);verify(root,cfg,a.feed)
        else: verify(a.root,cfg,a.feed)
if __name__=='__main__':main()

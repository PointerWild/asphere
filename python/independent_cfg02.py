#!/usr/bin/env python3
"""Independent CFG02 evaluator: algebraic rotation, analytic quotient derivatives,
strict NC tokenization, all-node binary64 comparison and selected 60-digit Decimal reference.
Does not import or call C++ geometry. Does not certify GM5 or global collision."""
import argparse, configparser, csv, hashlib, json, math, pathlib, re
from decimal import Decimal as D, localcontext

def config(path):
 c=configparser.ConfigParser(interpolation=None);c.optionxform=str;c.read(path,encoding='utf-8');return c

def verify(run):
 if not __debug__: raise RuntimeError("Independent verification requires enabled assertions")
 out=pathlib.Path(run)/'outputs'; cfg=config(out/'Effective_Config.ini'); md=json.loads((out/'Run_Manifest.json').read_text()); nc=out/'CUSTOMER_VSIM_001_XZB_CANDIDATE_SIM_ONLY.nc'
 assert hashlib.sha256(nc.read_bytes()).hexdigest()==md['nc_sha256']
 assert hashlib.sha256((out/'Effective_Config.ini').read_bytes()).hexdigest()==md['effective_config_sha256']
 assert md['PRODUCTION_APPROVAL']=='NO-GO' and md['EXPORT_SCOPE']=='SIMULATION_ONLY'
 vals={r['parameter']:float(r['value']) for r in csv.DictReader((out/'Derived_Parameters.csv').open())}
 cf=cfg['asphere'];c=1/float(cf['R0']); alpha=(1+float(cf['K']))*c*c; terms=[(int(k[1:]),float(v)) for k,v in cf.items() if k.startswith('A') and float(v)!=0]
 L=float(cfg['workpiece_geometry']['vertex_to_B_axis_center_distance']);kin=cfg['kinematics']['model']=='PARAMETRIC_KINEMATICS_SIM';cap=cfg['kinematics'].get('tool_hypothesis','NONE')!='NONE'
 R=0;ox=oz=0
 if cap:
  R=float(cfg['additional_customer_tool_and_machine_data']['tool_shape_R2']); a=float(cfg['tool']['outer_diameter'])/2;arm=float(cfg['additional_customer_tool_and_machine_data']['cantilever_distance_mm']); ang=math.radians(float(cfg['tool']['installation_angle_deg']));d=math.sqrt(R*R-a*a)
  assert math.cos(ang)>d/R;ox=(d-arm)*math.sin(ang);oz=R-(d-arm)*math.cos(ang)
 def geometry(u):
  q=1-alpha*u*u; assert q>0; root=math.sqrt(q); z=c*u*u/(1+root);m=c*u/root;m1=c/(q*root);m2=3*c*alpha*u/(q*q*root)
  for n,a in terms:
   z+=a*u**n;m+=n*a*u**(n-1);m1+=n*(n-1)*a*u**(n-2)
   if n>=3:m2+=n*(n-1)*(n-2)*a*u**(n-3)
  nrm=math.hypot(1,m);b=-math.degrees(math.atan(m));b1=-math.degrees(m1/nrm**2);b2=math.degrees(-m2/nrm**2+2*m*m1*m1/nrm**4)
  if not kin:return (u,z,b,1,m,b1,0,m1,b2)
  H=z+L;A=u+m*H;Ap=1+m1*H+m*m;App=m2*H+3*m*m1;C=H-m*u;Cp=-m1*u;Cpp=-m2*u-m1
  k=1/nrm;kp=-m*m1/nrm**3;kpp=-(m1*m1+m*m2)/nrm**3+3*m*m*m1*m1/nrm**5
  if cap: assert 1/R-max(m1/nrm**3,m1 if u==0 else m/(u*nrm))>0
  return (A*k+ox,C*k-L+oz,b,Ap*k+A*kp,Cp*k+C*kp,b1,App*k+2*Ap*kp+A*kpp,Cpp*k+2*Cp*kp+C*kpp,b2)
 source=config(out/'Input_Config.ini')
 assert hashlib.sha256((out/'Input_Config.ini').read_bytes()).hexdigest()==md['original_config_sha256']
 def decimal_geometry(u):
  cf=source['asphere'];LL=D(source['workpiece_geometry']['vertex_to_B_axis_center_distance'])
  with localcontext() as ctx:
   ctx.prec=60; x=D(str(u));cc=1/D(cf['R0']);q=1-(1+D(cf['K']))*cc*cc*x*x;root=q.sqrt();z=cc*x*x/(1+root);m=cc*x/root
   for key,v in cf.items():
    if key.startswith('A') and D(v)!=0:
     n=int(key[1:]); z+=D(v)*x**n;m+=n*D(v)*x**(n-1)
   if not kin:return float(x),float(z)
   H=z+LL;norm=(1+m*m).sqrt();return float((x+m*H)/norm+D(str(ox))),float((H-m*x)/norm-LL+D(str(oz)))
 radius=float(cfg['toolpath']['machining_diameter'])/2;distance=2*radius;vlim=vals['feasible_feed_limit'];acc=vals['actual_acceleration'];peak=min(vlim,math.sqrt(distance*acc));ta=peak/acc;tc=max(0,(distance-peak*peak/acc)/peak);T=2*ta+tc
 # Reconstruct the feasible envelope from the independent quotient geometry.
 n=int(cfg['sampling']['constraint_check_count']); lim=cfg['virtual_motion']
 grid=[]
 for k in range(n):
  x=distance*k/(n-1)-radius if kin else radius*k/(n-1)
  g=geometry(x)
  for j,axis in enumerate('XZB'):
   grid.append((abs(g[3+j]),abs(g[6+j]),float(lim[axis+'_max_velocity']),float(lim[axis+'_max_acceleration']),k,axis,x))
 def bounds(speed):
  best=(math.inf,None)
  for slope,curve,vmax,amax,k,axis,x in grid:
   rest=amax-curve*speed*speed
   if rest<0:return -1,(k,axis,x)
   if slope>1e-14 and rest/slope<best[0]:best=(rest/slope,(k,axis,x))
  return best
 request=float(cfg['motion']['virtual_feed_mm_s'])
 top=min([request]+[v/d for d,_,v,*_ in grid if d>1e-14])
 search=0;speed=top
 if bounds(top)[0]<=0:
  low=0.;high=top
  for _ in range(int(cfg['numerical']['velocity_search_max_iterations'])):
   search+=1;trial=(low+high)/2
   if bounds(trial)[0]>1e-8:low=trial
   else:high=trial
  speed=low
 assert search==vals['velocity_search_iterations_executed']
 limit,at=bounds(speed)
 adjusted=min(float(lim['virtual_radial_acceleration_mm_s2']),float(cfg['numerical']['acceleration_safety_factor'])*limit)
 assert abs(speed-vlim)<1e-11 and abs(adjusted-acc)<1e-10,(speed,vlim,adjusted,acc)
 triangle=speed**2>=distance*adjusted
 independent_T=2*math.sqrt(distance/adjusted) if triangle else distance/speed+speed/adjusted
 assert abs(independent_T-T)<1e-5,(independent_T,T)
 plan=dict(grid=n,request=request,top=top,speed=speed,search=search,limit=limit,at=at,acceleration=adjusted,triangular=triangle,
           peak=min(speed,math.sqrt(distance*adjusted)),T=independent_T,dT=independent_T-T,dv=speed-vlim,da=adjusted-acc)
 assert abs(T-md['duration_s'])<1e-10
 N=math.ceil(md['duration_s']/float(lim['sample_period_s'])); N+=N%2
 assert N+1==md['nodes'] and abs(md['duration_s']/N-vals['actual_sample_period'])<1e-14
 special={0,N,N//2-1,N//2,N//2+1}
 for ts in [ta,ta+tc]:
  center=round(ts*N/T)
  special.update(range(center-2,center+3))
 positions={}; extra={};previous=None
 def law(t):
  if t<=0:return -radius,0,acc
  if t>=T-1e-12:return radius,0,0
  if t<ta:return .5*acc*t*t-radius,acc*t,acc
  if t<ta+tc-1e-12:return .5*acc*ta*ta+peak*(t-ta)-radius,peak,0
  dt=T-t;return radius-.5*acc*dt*dt,acc*dt,-acc
 maxima={key:0. for key in ['u','X','Z','B','VX','VZ','VB','AX','AZ','AB','decimal_X','decimal_Z','nc_X','nc_Z','nc_B','nominal_block_time','midpoint_X','midpoint_Z','midpoint_B']}
 def upd(key,error,actual_value=None,ref=None):
  assert math.isfinite(error),key
  if key not in positions or abs(error)>maxima[key]:
   positions[key]=dict(i=i,t=t,line=10*(i+1) if i else 15,actual=actual_value,reference=ref)
  maxima[key]=max(maxima.get(key,0.),abs(error))
 pattern=r'X(-?\d+\.\d{9}) Z(-?\d+\.\d{9}) B(-?\d+\.\d{9})';g1=re.compile(r'N(\d+) G1 '+pattern+r' F(\d+\.\d{12})');first_g1=re.compile(g1.pattern+r' E(\d+\.\d{6}) E(-\d+\.\d{6})');omega=6*float(cfg['spindles']['workpiece_rpm']);toolomega=6*float(cfg['spindles']['tool_rpm']);prev=None;prevf=prevdt=0.;up=down=0.;time_sum=0.;max_arm=0.;count=0;decimal_count=0;centers=0;fmin=math.inf;fmax=0.;ep=en=None;velmax=[0.]*3;accmax=[0.]*3;last_vel=[0.]*3
 with nc.open() as f,(out/'Machine_Axis_Trajectory.csv').open() as dat,(out/'NC_Block_Mapping.csv').open() as mapfile:
  assert f.readline().strip()=='N10 G90';datum=f.readline().strip();mat=re.fullmatch('N15 G56 '+pattern,datum);assert mat;datum_vals=list(map(float,mat.groups()));maps=csv.DictReader(mapfile)
  for i,row in enumerate(csv.DictReader(dat)):
   t=float(row['time_s']);u=float(row['signed_meridian_mm']);U,V,A=law(t);upd('u',u-U);g=geometry(U);actual=[float(row[k]) for k in ['X_relative_mm','Z_relative_mm','B_deg']];vel=[float(row[k]) for k in ['X_velocity_mm_s','Z_velocity_mm_s','B_velocity_deg_s']];ac=[float(row[k]) for k in ['X_accel_mm_s2','Z_accel_mm_s2','B_accel_deg_s2']]
   for j,key in enumerate(['X','Z','B']):
    upd(key,actual[j]-g[j],actual[j],g[j]);upd('V'+key,vel[j]-g[3+j]*V,vel[j],g[3+j]*V);velmax[j]=max(velmax[j],abs(vel[j]));accmax[j]=max(accmax[j],abs(ac[j]));
    if min(abs(t-ta),abs(t-ta-tc),abs(t-T))>1e-10:upd('A'+key,ac[j]-(g[6+j]*V*V+g[3+j]*A),ac[j],g[6+j]*V*V+g[3+j]*A)
   if i in special or i==0 or i==md['nodes']-1 or i%max(1,(md['nodes']-1)//40)==0:
    x,z=decimal_geometry(row['signed_meridian_mm']);upd('decimal_X',actual[0]-x);upd('decimal_Z',actual[1]-z);decimal_count+=1
   assert abs(t-i*md['duration_s']/N)<1e-10
   if u==0:
    centers+=1;assert i==N//2 and abs(V-peak)<1e-10
   if i in (0,N):assert abs(u-(-radius if i==0 else radius))<1e-12
   mrow=next(maps);assert abs(float(mrow['time_s'])-t)<1e-13;assert abs(float(mrow['signed_meridian_mm'])-u)<1e-13
   assert float(mrow['contact_candidate_z_mm'])==float(row['contact_candidate_z_mm'])
   assert mrow['scope']==row['scope'] and mrow['verification']=='PASS_CPP_INDEPENDENT_PARSE'
   assert int(mrow['physical_line'])==i+2 and mrow['command']==('G1' if i else 'G56')
   assert not mrow['F_inverse_min']
   if not cap:assert not mrow['tool_center_X'] and not mrow['tool_center_Z']
   if i==0:
    assert not any(mrow[k] for k in ['F_xz_candidate','modal_positive_E','modal_negative_E'])
    coords=datum_vals;assert int(mrow['nc_line'])==15
   else:
    line=f.readline().strip();ma=(first_g1 if i==1 else g1).fullmatch(line);assert ma and int(ma.group(1))==10*(i+1),(i,line);vv=list(map(float,ma.groups()[1:]));coords=vv[:3];F=vv[3];assert F>0 and int(mrow['nc_line'])==10*(i+1);dt=t-prev[0];ds=math.hypot(coords[0]-prev[1][0],coords[1]-prev[1][1]);assert ds>0;actualdt=ds/F;time_sum+=actualdt;upd('nominal_block_time',actualdt-dt);fmin=min(fmin,F);fmax=max(fmax,F)
    if i==1:ep,en=vv[4:];assert ep>0 and en<0
    af=(F-prevf)/(dt/2 if i==1 else (prevdt+dt)/2);up=max(up,af);down=max(down,-af);prevf=F;prevdt=dt
    mid=geometry(law((t+prev[0])/2)[0]);
    for j,key in enumerate(['X','Z','B']):
     quant=(coords[j]+prev[1][j])/2;raw=(previous[j]+actual[j])/2
     upd('midpoint_'+key,quant-mid[j],quant,mid[j]);upd('raw_midpoint_'+key,raw-mid[j],raw,mid[j])
    upd('F_average',F-ds/dt,F,ds/dt)
    upd('cumulative_clock',time_sum-t,time_sum,t)
   for j,key in enumerate(['X','Z','B']):upd('nc_'+key,actual[j]-coords[j],actual[j],coords[j])
   assert abs(float(mrow['C_phase_deg'])-t*omega)<1e-7;assert abs(float(mrow['tool_phase_deg'])-t*toolomega)<1e-7
   assert all(float(mrow[k])==a for k,a in zip(['X_mm','Z_mm','B_deg'],coords))
   assert mrow['config_sha256']==md['effective_config_sha256']
   if i:
    assert t>prev[0] and u>last_u
    assert float(mrow['F_xz_candidate'])==F and abs(F-ds/dt)<=1e-12
    assert float(mrow['modal_positive_E'])==ep and float(mrow['modal_negative_E'])==en
   if kin:
    # Homogeneous FK in machine coordinates. Undo material azimuth, then
    # spin and tilt, without importing the C++ kinematics implementation.
    cf_rad=math.radians(t*omega);ca,sa=math.cos(cf_rad),math.sin(cf_rad)
    wx,wy=u*ca,-u*sa
    xw,yw=ca*wx-sa*wy,sa*wx+ca*wy
    zw=L+float(row['contact_candidate_z_mm'])
    max_arm=max(max_arm,math.hypot(xw,zw))
    for which,xyz in [('fk_mm',actual),('nc_fk_mm',coords)]:
     theta=math.radians(xyz[2]);cb,sb=math.cos(theta),math.sin(theta)
     dx=cb*xw-sb*zw-xyz[0]+ox
     dz=sb*xw+cb*zw-L-xyz[1]+oz
     res=math.hypot(dx,yw,dz);upd(which,res,res,0)
     rx=xyz[0]-ox;rz=xyz[1]+L-oz
     inv=math.hypot(cb*rx+sb*rz-u,-sb*rx+cb*rz-zw)
     upd('inverse_'+which,inv,inv,0)
    if cap:
     assert abs(float(mrow['tool_center_X'])-(actual[0]-ox))<1e-9
     assert abs(float(mrow['tool_center_Z'])-(actual[1]-oz+R))<1e-9
   previous=actual;last_u=u;prev=(t,coords);count+=1
  assert f.read()=='' and next(maps,None) is None
 down=max(down,2*prevf/prevdt)
 assert ep==math.ceil(up*1e6)/1e6 and -en==math.ceil(down*1e6)/1e6
 assert ep+1e-9>=up and -en+1e-9>=down and ep-up<=1.1e-6 and -en-down<=1.1e-6
 if kin:
  assert maxima['fk_mm']<1e-10
  assert maxima['nc_fk_mm']<math.sqrt(2)*5.01e-10+math.radians(5.01e-10)*max_arm+1e-10
 assert count==md['nodes'] and centers==1 and abs(time_sum-T)<1e-5
 assert all(maxima[k]<1e-9 for k in ['u','X','Z','B','decimal_X','decimal_Z']),maxima
 assert all(maxima[k]<1e-7 for k in ['VX','VZ','VB','AX','AZ','AB']),maxima
 assert all(maxima[k]<=1.1e-9 for k in ['nc_X','nc_Z','nc_B']),maxima
 assert maxima['nominal_block_time']<1e-8 and maxima['midpoint_Z']<1e-5 and maxima['midpoint_B']<1e-3,maxima
 lim=cfg['virtual_motion'];assert all(v<=float(lim[k])+1e-7 for v,k in zip(velmax,['X_max_velocity','Z_max_velocity','B_max_velocity']));assert all(v<=float(lim[k])+1e-6 for v,k in zip(accmax,['X_max_acceleration','Z_max_acceleration','B_max_acceleration']))
 if cap:
  cc=0;worst=0.
  with (out/'Tool_Center_Trajectory.csv').open() as tf:
   for r in csv.DictReader(tf):
    g=geometry(float(r['signed_meridian_mm']));x,z=g[0]-ox,g[1]-oz
    err=max(abs(float(r['point_target_X'])-x),abs(float(r['point_target_Z'])-z),abs(float(r['sphere_center_X'])-x),abs(float(r['sphere_center_Z'])-z-R),abs(float(r['gauge_X'])-g[0]),abs(float(r['gauge_Z'])-g[1]),float(r['contact_residual_mm']))
    worst=max(worst,err);cc+=1
  assert cc==count and worst<1e-9;maxima['cap_contact_reference']=worst
 # High precision samples at the independent limiter and both endpoints of every worst segment.
 targets={r['i'] for r in positions.values()}
 targets.update(k-1 for k in list(targets) if k>0)
 with (out/'Machine_Axis_Trajectory.csv').open() as dat:
  for i,row in enumerate(csv.DictReader(dat)):
   if i not in targets:continue
   t=float(row['time_s']);xx,zz=decimal_geometry(row['signed_meridian_mm'])
   for key,ref in [('X',xx),('Z',zz)]:
    value=float(row[key+'_relative_mm'])
    upd('decimal_'+key,value-ref,value,ref);assert abs(value-ref)<1e-9
   extra[i]=[xx,zz]
 xx,zz=decimal_geometry(str(at[2]));g=geometry(at[2])
 assert max(abs(xx-g[0]),abs(zz-g[1]))<1e-9
 plan.update(limiter_decimal_X=xx,limiter_decimal_Z=zz)
 return dict(plan=plan,worst=positions,decimal_extra=extra,status='PASS_CONDITIONAL_REFERENCE',nodes=count,decimal_nodes=decimal_count,duration_s=T,nominal_time_sum_s=time_sum,center_count=centers,first=datum_vals,last=prev[1],F_min=fmin,F_max=fmax,E_positive=ep,E_negative=en,max_errors=maxima,max_abs_velocity=velmax,max_abs_acceleration=accmax,nc_sha256=md['nc_sha256'],scope='INDEPENDENT_ANALYTICAL_AND_SAMPLED_DECIMAL; NO_GM5_OR_COLLISION_APPROVAL')
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('run');p.add_argument('--json');a=p.parse_args();res=verify(a.run);s=json.dumps(res,indent=2);print(s)
 if a.json:pathlib.Path(a.json).write_text(s+'\n')

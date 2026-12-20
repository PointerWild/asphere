"""Check the signed L response against every point in the unrounded axis CSV.
Usage: python3 python/check_b_pairs.py <extracted pairs folder>
"""
from pathlib import Path
import math,sys,csv,configparser
from itertools import zip_longest

def load(d):
    c=configparser.ConfigParser(interpolation=None)
    c.optionxform=str
    c.read(d/'After_Config.ini',encoding='utf-8')
    return {f'{s}.{k}':v for s in c.sections() for k,v in c[s].items()}

def compare(d,base):
    a=load(d)
    b=load(base)
    key='workpiece_geometry.vertex_to_B_axis_center_distance'
    dl=float(a.pop(key))-float(b.pop(key))
    assert a==b and dl!=0
    mx=[0.0]*6
    centers=0
    with (base/'After_Trajectory.csv').open() as f, (d/'After_Trajectory.csv').open() as g:
        for i,(before,after) in enumerate(zip_longest(csv.DictReader(f),csv.DictReader(g)),1):
            assert before and after
            for key in ['time_s','signed_meridian_mm','contact_candidate_z_mm','B_deg','B_velocity_deg_s','B_accel_deg_s2']:
                assert before[key]==after[key]
            if float(before['signed_meridian_mm'])==0:centers+=1
            ang,v,acc=[math.radians(float(before[k])) for k in ('B_deg','B_velocity_deg_s','B_accel_deg_s2')]
            s,c=math.sin(ang),math.cos(ang)
            # dX = -dL sin(B), dZ = dL (cos(B)-1). Time derivatives use radians.
            target=(-s,c-1,-c*v,-s*v,s*v*v-c*acc,-c*v*v-s*acc)
            fields=('X_relative_mm','Z_relative_mm','X_velocity_mm_s','Z_velocity_mm_s','X_accel_mm_s2','Z_accel_mm_s2')
            for j,name in enumerate(fields):
                e=abs(float(after[name])-float(before[name])-dl*target[j])
                assert math.isfinite(e)
                mx[j]=max(mx[j],e)
    assert i==166201 and centers==1 and max(mx[:2])<1e-10 and max(mx[2:])<1e-7
    return [d.name,base.name,i,dl,*mx,'PASS']

if __name__=='__main__':
    if not __debug__:raise SystemExit('enable Python assertions')
    root=Path(sys.argv[1])
    out=csv.writer(sys.stdout)
    out.writerow('case reference nodes delta_L_mm peak_err_X_mm peak_err_Z_mm peak_err_VX_mm_s peak_err_VZ_mm_s peak_err_AX_mm_s2 peak_err_AZ_mm_s2 result'.split())
    for name in ['L_0','L_85','L_90','L_100']:
        out.writerow(compare(root/name,root/'L_84.899'))

"""Independently evaluate sag and numerical derivatives with mpmath.
Compare both R01 research branches, not the physical workpiece."""
import sys, csv, configparser
from pathlib import Path
import mpmath as mp
assert __debug__
mp.mp.dps=55
D=mp.mpf
rd=Path(sys.argv[1])
c=configparser.ConfigParser();c.optionxform=str;c.read(rd/'Effective_Config.ini')
s=c['asphere'];g=c['workpiece_geometry']
re=D(g['connection_radius_start_diameter'])/2
R=D(g['connection_radius']);rp=D(g['platform_start_diameter'])/2
def sag(x):
 a=1/D(s['R0'])
 return a*x*x/(1+mp.sqrt(1-(1+D(s['K']))*(a*x)**2))+sum(D(s['A'+str(n)])*x**n for n in range(2,21,2))
worst=[0]*4
for r in csv.DictReader((rd/'Workpiece_Profile.csv').open()):
 x=D(r['signed_meridian_numeric'])
 for j,k in enumerate(['sag_numeric','d1','d2','d3']):
  worst[j]=max(worst[j],abs(mp.diff(sag,x,j)-D(r[k])))
print('55 digit max profile errors on requested sampling grid',list(map(float,worst)))
assert max(worst)<D('1e-10')
m=mp.diff(sag,re);theta=mp.atan(m);cx=re+R*mp.sin(theta);cz=sag(re)-R*mp.cos(theta)
def arc(x):return cz+mp.sqrt(R**2-(x-cx)**2)
assert abs(arc(re)-sag(re))<D('1e-48') and abs(mp.diff(arc,re)-m)<D('1e-48')
ka=mp.diff(sag,re,2)*mp.cos(theta)**3
print('nominal tangent radius, drawing cut slope, signed curvatures, implied radius',*[float(q) for q in (cx,mp.diff(arc,rp),ka,-1/R,(rp-re)/mp.sin(theta))])
v=next(csv.DictReader((rd/'Profile_Research.csv').open()))
for k,q in [('tangent_r',cx),('cut_slope',mp.diff(arc,rp)),('mismatch_mm',cx-rp),('fit_radius',(rp-re)/mp.sin(theta)),('asp_signed_k',ka),('arc_signed_k',-1/R)]:
 assert abs(D(v[k])-q)<D('1e-10')
maximum=0;count=0
for row in csv.DictReader((rd/'Composite_Research_Only.csv').open()):
 x=abs(D(row['signed_meridian_mm']));end=cx if row['hypothesis']=='A_HORIZONTAL' else rp
 val=sag(x) if x<=re else arc(min(x,end))
 maximum=max(maximum,abs(val-D(row['z_mm'])));count+=1
assert count==2002 and maximum<D('1e-10')
print('PASS: independent composite point comparison',count,'max sag difference',float(maximum))

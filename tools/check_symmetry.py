"""Read-only, run against a full CFG03 B point-target history root."""
import csv,math,configparser,sys,pathlib,json
if not __debug__:raise SystemExit("Assertions required")
root=pathlib.Path(sys.argv[1])
ini=configparser.ConfigParser(interpolation=None)
ini.read(root/'Effective_Config.ini')
assert ini['kinematics']['tool_hypothesis']=='NONE'
c=1/float(ini['asphere']['r0'])
alpha=(1+float(ini['asphere']['k']))*c*c
A=[(k,float(ini['asphere']['a'+str(k)])) for k in range(2,21,2)]
def jet(u):
    Q=1-alpha*u*u
    assert Q>0
    z=c*u*u/(1+math.sqrt(Q))
    m=c*u/Q**.5
    p=c/Q**1.5
    q=3*alpha*c*u/Q**2.5
    for k,a in A:
        z+=a*u**k
        m+=k*a*u**(k-1)
        p+=k*(k-1)*a*u**(k-2)
        if k>=4:q+=k*(k-1)*(k-2)*a*u**(k-3)
    return z,m,p,q
worst={}
def compare(key,a,b):
    e=abs(a-b)
    assert e<1e-10,(key,i,a,b)
    if key not in worst or e>worst[key]['error']:
        worst[key]=dict(error=e,index=i,time=t,N=15 if i==0 else 10*(i+1),actual=a,reference=b)
prev=None
with (root/'Full_Diameter_Contact_Path.csv').open() as f:
    for i,r in enumerate(csv.DictReader(f)):
        t,u,rad,z,nx,nz=map(float,list(r.values())[:6])
        assert rad==abs(u) and (prev is None or u>prev)
        a=jet(u)
        for k,(x,y) in enumerate(zip(a,jet(-u))):compare('parity_d'+str(k),x,(-1)**k*y)
        compare('sag_mm',z,a[0])
        h=math.hypot(1,a[1])
        compare('normal_x',nx,-a[1]/h)
        compare('normal_z',nz,1/h)
        compare('unit',math.hypot(nx,nz),1.)
        if u==0:assert a[1]==a[3]==nx==0 and nz==1
        prev=u
assert i+1==json.loads((root/'Run_Manifest.json').read_text())['nodes']
print(json.dumps(dict(status='PASS',nodes=i+1,worst=worst),indent=2))

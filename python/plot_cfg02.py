"""Generate offline review plates from the actual output folders."""
import sys, csv, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#c6d1d6','axes.labelcolor':'#30475b','text.color':'#122e47',
                     'svg.fonttype':'none','font.family':'DejaVu Sans','axes.grid':True,'grid.alpha':.22,
                     'axes.prop_cycle':plt.cycler(color=['#007E87','#DE633F','#4D57B4','#B78018','#173867'])})
d=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(exist_ok=True)
def rd(case):return next((d/case/'outputs').glob('history/run-*'))
def arr(case,file,cols):
 return np.loadtxt(rd(case)/(file+'.csv'),skiprows=1,usecols=cols,delimiter=',')
def plate(title,subtitle,k=1):
 fig,axes=plt.subplots(k,1,figsize=(10,4.8+1.6*(k-1)),squeeze=False)
 fig.subplots_adjust(left=.12,right=.96,top=.81,bottom=.18 if k==1 else .13,hspace=.38)
 fig.text(.055,.923,title,weight='bold',size=17)
 fig.text(.055,.867,subtitle,color='#506679')
 fig.text(.055,.042,'CFG02     /     HYPOTHETICAL SIMULATION     /     mm assumed     /     No machine or GM5 approval',size=9,color='#976229')
 return fig,axes[:,0]
def save(name):
 plt.savefig(out/(name+'.svg'));plt.close()
L=['L_0','L_84.899','L_85','L_90','L_100'];c=L[1]
g={l:arr(l,'Machine_Axis_Trajectory',range(12)) for l in L};z=g[c]
note='8.3 mm conditional asphere    /    L = 84.899 mm    /    Point target'
f,(a,)=plate('01     Workpiece profile and unresolved transition','Only the solid teal section enters the path planner. R2 extensions are diagnostic.')
r=arr(c,'Composite_Research_Only',[2,3])
for v,label in [(r[:1001],'A   tangent platform'),(r[1001:],'C   cut at drawing radius')]:a.plot(*v.T,'--',lw=1.6,label=label)
a.plot(z[:,1],z[:,2],color='#007E87',lw=3,label='ASP   left to right')
a.scatter([-4.15,0,4.15],[z[0,2],0,z[-1,2]],c='#183651',zorder=4)
a.set(xlabel='Signed meridian u (mm)',ylabel='Sag (mm)');a.legend(ncol=1,loc='lower right',fontsize=8)
save('Workpiece_Profile')
f,(a,)=plate('02     Surface contact and normal field',note+'    /    Normals displayed at equal scale')
p=arr(c,'Contact_Point_Trajectory',range(5));q=p[np.linspace(0,len(p)-1,21,dtype=int)]
a.plot(p[:,1],p[:,2],lw=2);a.quiver(q[:,1],q[:,2],q[:,3],q[:,4],angles='xy',scale_units='xy',scale=2,color='#df673c')
a.set(xlabel='Signed meridian u (mm)',ylabel='Sag (mm)',ylim=(-.25,3.2));a.set_aspect('equal',adjustable='datalim')
save('Tool_Contact_Trajectory')
f,(a,)=plate('03     Tool chain in the relative XZ plane','4 mm test diameter    /    Hypothetical cap and fixed gauge    /    Three contact poses')
t=arr('cap_D4','Tool_Center_Trajectory',range(8))
for i,label in [(2,'Contact'),(4,'Sphere center'),(6,'Mount gauge')]:a.plot(t[:,i],t[:,i+1],label=label,lw=2)
for i in [0,len(t)//2,-1]:a.plot(t[i,[2,4,6]],t[i,[3,5,7]],':',color='#577088')
a.set(xlabel='Relative X (mm)',ylabel='Relative Z (mm)');a.legend(fontsize=9)
save('Tool_Center_Trajectory')
f,(a,)=plate('04     Relative point-target path',note+'    /    Neutral vertex at the origin')
a.plot(z[:,3],z[:,4],lw=2)
for i,label in [(0,'Start'),(len(z)//2,'Vertex'),(-1,'End')]:
 a.plot(z[i,3],z[i,4],'o',label=label)
a.scatter([0],[-84.899],marker='x',s=55,label='B pivot in X-slide frame')
a.set(xlabel='Relative X (mm)',ylabel='Relative Z (mm)');a.legend(ncol=2,fontsize=9);a.set_aspect('equal',adjustable='datalim')
save('Machine_XZ_Trajectory')
for n,(title,unit,name) in enumerate([('Position','','Machine_XZB_Position'),('Velocity','/s','Machine_Axis_Velocity'),('Acceleration','/s²','Machine_Axis_Acceleration')]):
 f,ax=plate('0'+str(n+5)+'     '+title+' by axis',note+'    /    Nominal time, analytic chain rule',3)
 for i,a in enumerate(ax):
  a.plot(z[:,0],z[:,3+3*n+i],color=['#007E87','#de633f','#4D57b4'][i],lw=1.4)
  a.set_ylabel('XZB'[i]+' ('+('deg' if i==2 else 'mm')+unit+')')
  a.axvline(z[len(z)//2,0],color='#888',ls=':',lw=.8)
 ax[-1].set_xlabel('Nominal time (s)');save(name)
f,ax=plate('08     Effect of pivot distance','Five single-parameter runs    /    L = 84.899 and 85 mm nearly coincide',2)
for a,j in zip(ax,[3,4]):
 for l in L:a.plot(g[l][:,1],g[l][:,j],label=l[2:]+' mm',lw=1.65)
 a.set_ylabel('XZ'[j-3]+' (mm)')
ax[0].legend(ncol=5,fontsize=8);ax[1].set_xlabel('Signed meridian u (mm)');save('B_Center_Distance_Sensitivity')
f,(a,)=plate('09     Gauge translation at the initial pose','1 mm aperture    /    Each input changed separately from H = 67, OD = 3, R = 2, angle = 45°')
def start(name):return np.array(json.loads((d/name/'result.json').read_text())['first'][:2])
v=np.stack([start(n)-start('cap_base') for n in ('cap_arm68','cap_radius195','cap_OD31','cap_angle40')])
for j in range(2):
 bars=a.bar(np.arange(4)+.34*(j-.5),v[:,j],.34,label='Δ'+'XZ'[j])
 a.bar_label(bars,fmt='%.4f',padding=3,fontsize=9)
a.set_xticks(np.arange(4),['H = 68','R = 1.95','OD = 3.1','Angle = 40°']);a.set_ylabel('Gauge shift (mm)');a.margins(y=.16);a.legend()
save('Tool_Offset_Sensitivity')
f,ax=plate('10     Parsed command differences','L = 100 minus L = 84.899    /    Identical time grid and unchanged B profile',2)
v,w=[arr(l,'NC_Block_Mapping',[1,4,5,6]) for l in (L[-1],c)]
for j,a in enumerate(ax):a.plot(v[:,0],v[:,1+j]-w[:,1+j]);a.set_ylabel('Δ'+'XZ'[j]+' (mm)')
ax[-1].set_xlabel('Nominal time (s)');save('Before_After_NC_Comparison')
f,ax=plate('11     Midpoint interpolation checks','All segments sampled once    /    A continuous error certificate has not been established',2)
for key,ax0 in zip(['X','Z','B'],[ax[0],ax[0],ax[1]]):
 y=[json.loads((d/l/'result.json').read_text())['midpoint_'+key] for l in L]
 ax0.plot([l[2:] for l in L],y,'o-',label=key)
 ax0.legend(loc='upper left',ncol=2);ax0.ticklabel_format(style='sci',axis='y',scilimits=(0,0))
ax[0].set_ylabel('Peak (mm)');ax[1].set_ylabel('Peak (deg)');ax[1].set_xlabel('Pivot distance L (mm), categorical')
save('Precision_Analysis')

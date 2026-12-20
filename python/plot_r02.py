#!/usr/bin/env python3
"""Optional plotting utility, does not alter CN or trajectory values. Requires matplotlib."""
from pathlib import Path
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import sys,json
project=Path(__file__).resolve().parents[1]
if len(sys.argv)>1:root=Path(sys.argv[1]).resolve()
else:
    rid=json.loads((project/'outputs/latest/Run_Manifest.json').read_text())['run_id']
    root=project/'outputs/history'/('run-'+rid)
pts=list(csv.DictReader((root/'outputs/Full_Diameter_Contact_Path.csv').open()))

rows=list(csv.DictReader((root/'outputs/Full_Diameter_Axis_Trajectory.csv').open()))
get=lambda key:[float(r[key]) for r in rows]
t=get('time_s');x=[float(r['signed_x_mm_assumption']) for r in pts];z=[float(r['sag_mm_assumption']) for r in pts];b=get('b_virtual_deg');c=get('c_unwrapped_deg');mid=len(t)//2
out=project/'visualization'/root.name;out.mkdir(parents=True,exist_ok=False)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'svg.fonttype':'none'})
def save(fig,name):
    fig.tight_layout();fig.savefig(out/(name+'.svg'));plt.close(fig)
def profile(name,subtitle,contact=False):
    fig,ax=plt.subplots(figsize=(9,4.1));ax.plot(x,z,label='Conditional ASP meridian');ax.scatter([x[0],x[mid],x[-1]],[z[0],z[mid],z[-1]],zorder=3)
    ax.annotate(f'START ({x[0]:g})',(x[0],z[0]),xytext=(0,12),textcoords='offset points');ax.annotate('CENTER (0)',(0,z[mid]),xytext=(8,10),textcoords='offset points');ax.annotate(f'END ({x[-1]:g})',(x[-1],z[-1]),xytext=(-80,12),textcoords='offset points')
    ax.annotate('',xy=(x[-1],-.22),xytext=(x[0],-.22),arrowprops={'arrowstyle':'<->'});ax.text(0,-.37,f'D = {x[-1]-x[0]:g} (mm assumption)',ha='center');ax.set_ylim(min(-.5,min(z)-.3),max(z)+.5);ax.margins(x=.12)
    if contact:
        ii=list(range(0,len(pts),1200));ax.quiver([x[i] for i in ii],[z[i] for i in ii],[float(pts[i]['normal_x']) for i in ii],[float(pts[i]['normal_z']) for i in ii],angles='xy',scale_units='xy',scale=2.8,width=.0025)
    ax.set(title=subtitle,xlabel='Signed meridian X (mm assumption)',ylabel='Sag Z (mm assumption)');ax.grid(alpha=.22);save(fig,name)
profile('Full_Diameter_Workpiece_Profile','R02 | Conditional ASP full diameter (not polish D19)')
profile('Full_Diameter_Contact_Path','Geometric contact candidate and +Z normal | no tool offset',True)
for name,keys,labels in [('Full_Diameter_Axis_Trajectory',['x_virtual_mm_assumption','z_virtual_mm_assumption','b_virtual_deg','c_unwrapped_deg'],['X (mm)','Z (mm)','B (deg)','C cumulative (deg)']),('Full_Diameter_Velocity_Profile',['x_velocity_mm_s','z_velocity_mm_s','b_velocity_deg_s','c_velocity_deg_s'],['X (mm/s)','Z (mm/s)','B (deg/s)','C (deg/s)']),('Full_Diameter_Acceleration_Profile',['x_acceleration_mm_s2','z_acceleration_mm_s2','b_acceleration_deg_s2','c_acceleration_deg_s2'],['X (mm/s²)','Z (mm/s²)','B (deg/s²)','C (deg/s²)'])]:
    fig,axs=plt.subplots(4,1,figsize=(9,7),sharex=True)
    for ax,k,label in zip(axs,keys,labels):
        ax.plot(t,get(k),lw=1);ax.axvline(t[mid],ls='--',lw=.8,color='0.5');ax.set_ylabel(label);ax.grid(alpha=.18)
    axs[0].set_title(name.replace('_',' ')+' | virtual only');axs[-1].set_xlabel('Time (s)');save(fig,name)
fig,ax=plt.subplots(figsize=(8,4));ax.plot(t,c,label='Workpiece virtual C');ax.plot(t,[6*float(r['tool_rpm_virtual'])*float(r['time_s']) for r in rows],ls='--',label='Tool phase diagnostic from rpm');ax.set(title='Separate spindle models | diagnostic only',xlabel='Time (s)',ylabel='Cumulative phase (deg)');ax.legend();ax.grid(alpha=.2);save(fig,'Full_Diameter_Spindle_Phase')
fig,ax=plt.subplots(figsize=(9,4));ax.plot(x,z,lw=2,label='R02: left → center → right');ax.plot(x[mid:],z[mid:],ls='--',lw=1.5,label='Legacy geometric interval: center ↔ right');ax.scatter([x[0],0,x[-1]],[z[0],0,z[-1]],zorder=3);ax.set(title='Conditional ASP path coverage comparison | no tool-center claim',xlabel='Signed X (mm assumption)',ylabel='Sag Z (mm assumption)');ax.grid(alpha=.2);ax.legend();save(fig,'Legacy_vs_Full_Diameter_Comparison')
print('7 SVG figures generated from full diameter run, no physical tool claim')

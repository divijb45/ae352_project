"""Supplementary diagnostic plots, regenerated from the simulation CSVs."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).resolve().parent/'figures'
plt.rcParams.update({'font.size':11,'savefig.dpi':200,'axes.spines.top':False,'axes.spines.right':False,'grid.alpha':.25})
def load(n):
 d=np.loadtxt(p/(n+'.csv'),delimiter=',',skiprows=1);return d[:,0],d[:,1:18],d[:,18:21],d[:,22:26],d[:,26:30]
for name in ['hover_recovery','circle_recovery']:
 t,y,ref,q,pw=load(name);m=t<=15
 fig,ax=plt.subplots(2,2,figsize=(10,6),layout='constrained')
 for j,l in enumerate(['x','y','z']):ax[0,0].plot(t[m],(y[m,j]-ref[m,j])*100,label=l)
 ax[0,0].set_ylabel('Position error (cm)');ax[0,0].legend()
 for j,l in enumerate(['roll','pitch','yaw']):ax[0,1].plot(t[m],np.rad2deg(y[m,j+3]),label=l)
 ax[0,1].set_ylabel('Euler angle (deg)');ax[0,1].legend()
 for j in range(4):ax[1,0].plot(t[m],y[m,j+12]*30/np.pi,label=f'Rotor {j+1}');ax[1,1].plot(t[m],q[m,j])
 ax[1,0].set_ylabel('Rotor speed (rpm)');ax[1,0].legend(ncol=2);ax[1,1].set_ylabel('Shaft torque (N m)')
 for a in ax.flat:a.grid(True);a.set_xlabel('Time (s)')
 fig.suptitle(name.replace('_',' ').title()+': first 15 seconds');fig.savefig(p/(name+'_detail.png'));plt.close(fig)
t,y,ref,q,pw=load('mission');m=t<=26
fig,ax=plt.subplots(3,2,figsize=(10,8),layout='constrained')
for j,l in enumerate(['x','y','z']):ax[0,0].plot(t[m],y[m,j],label=l)
ax[0,0].set_ylabel('Position (m)');ax[0,0].legend()
for j,l in enumerate(['roll','pitch','yaw']):ax[0,1].plot(t[m],np.rad2deg(y[m,j+3]),label=l)
ax[0,1].set_ylabel('Euler angle (deg)');ax[0,1].legend()
for j in range(4):ax[1,0].plot(t[m],y[m,j+12]*30/np.pi,label=f'Rotor {j+1}');ax[1,1].plot(t[m],q[m,j])
ax[1,0].set_ylabel('Rotor speed (rpm)');ax[1,0].legend(ncol=2);ax[1,1].set_ylabel('Shaft torque (N m)')
ax[2,0].plot(t[m],np.linalg.norm(y[m,6:8],axis=1));ax[2,0].set_ylabel('Horizontal speed (m/s)');ax[2,1].plot(t[m],pw[m].sum(axis=1)+8);ax[2,1].set_ylabel('Electrical power (W)')
for a in ax.flat:
 for b in [0,5,6,11,13,16,18,23,26]:a.axvline(b,color='.65',ls=':',lw=.6)
 a.grid(True);a.set_xlabel('Time after liftoff (s)')
fig.suptitle('G3 — startup, takeoff, translation, yaw and stops (detail)');fig.savefig(p/'mission_detail.png');plt.close(fig)

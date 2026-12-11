"""Check generated outputs and algebra. Run after ae352_simulate.py."""
from pathlib import Path
import json
import numpy as np
import ae352_simulate as a
p=Path(__file__).resolve().parent/'figures'
s=json.loads((p/'simulation_summary.json').read_text()); checks=[]
def check(name,ok,details=''):
    checks.append((name,bool(ok),details)); print(('PASS' if ok else 'FAIL')+' | '+name+' | '+str(details))
# Geometry and rotation identities.
for angles in [(0,0,0),(.3,-.2,.8),(-.4,.5,-.6)]:
    R=a.rotation(*angles); check('Proper rotation '+str(angles),np.allclose(R.T@R,np.eye(3),atol=1e-12) and abs(np.linalg.det(R)-1)<1e-12)
A=np.array([[a.K_F]*4,[-a.D*a.K_F,-a.D*a.K_F,a.D*a.K_F,a.D*a.K_F],[-a.D*a.K_F,a.D*a.K_F,a.D*a.K_F,-a.D*a.K_F],[-a.K_M,a.K_M,-a.K_M,a.K_M]])
for rpm in [[6000]*4,[5000,5500,6000,6500]]:
    u=(np.array(rpm)*np.pi/30)**2; T,x,y,z=A@u; aa,bb,cc,ee=T/a.K_F,x/(a.D*a.K_F),y/(a.D*a.K_F),z/a.K_M
    inv=np.array([aa-bb-cc-ee,aa-bb+cc+ee,aa+bb+cc-ee,aa+bb-cc+ee])/4
    check('Mixer inverse '+str(rpm),np.allclose(inv,u,rtol=1e-12))
check('Mass closure',abs(sum(c[1] for c in a.COMPONENTS)-a.M)<1e-12)
check('Positive physical inertia',np.all(a.I>0) and 2*max(a.I)<sum(a.I))
nom=np.zeros(17);nom[2]=1;nom[12:16]=a.HOVER_OMEGA
check('Hover equilibrium',np.linalg.norm(a.eom(0,nom,'hover')[:16])<1e-10)
for name in ['hover','hover_recovery','circle','circle_recovery','mission']:
    d=np.loadtxt(p/(name+'.csv'),delimiter=',',skiprows=1);t=d[:,0];y=d[:,1:18];q=d[:,22:26];pw=d[:,26:30]
    check(name+' finite, strictly increasing time',np.isfinite(d).all() and np.all(np.diff(t)>0))
    check(name+' rotor and torque bounds',y[:,12:16].min()>=-1e-8 and y[:,12:16].max()<=a.OMEGA_MAX+1e-6 and q.min()>=-1e-9 and q.max()<=a.MOTOR_TORQUE_LIMIT+1e-9)
    check(name+' ground and energy bounds',y[:,2].min()>=-1e-8 and np.diff(y[:,16]).min()>=-1e-9 and y[-1,16]<a.E_USABLE)
    est=np.trapezoid(pw.sum(axis=1)+a.AVIONICS_POWER,t)/3600
    check(name+' independent power integral',abs(est-y[-1,16])<.02,f'CSV trapezoid {est:.6f} Wh; ODE {y[-1,16]:.6f} Wh')
    check(name+' current screening',pw.max()/a.V_MIN<30)
    if name=='mission':
        for start,stop in [(6,11),(18,23)]:
            mask=(t>start)&(t<stop); tt=np.r_[start,t[mask],stop]; vv=np.column_stack([np.interp(tt,t,y[:,j]) for j in [6,7]])
            print(f'INFO | leg {start}-{stop}: integrated horizontal path average = {np.trapezoid(np.linalg.norm(vv,axis=1),tt)/5:.7f} m/s')
for name,span in [('hover_recovery',120),('circle_recovery',60)]:
    check(name+' post-acquisition duration and tracking',s[name]['duration_s']-15>=span and s[name]['hold_max_position_error_m']<.01)
check('Circle radius/speed after acquisition',s['circle_recovery']['hold_max_radius_error_m']<.01 and s['circle_recovery']['hold_max_speed_error_mps']<.01)
m=s['mission'];check('G3 two leg distances and speeds',all(abs(m[f'leg{k}_distance_m']-5)<.01 and abs(m[f'leg{k}_avg_speed_mps']-1)<.01 and m[f'leg{k}_alt_error_m']<.01 and m[f'leg{k}_cross_track_m']<.01 for k in [1,2]))
check('G3 stopping and yaw',max(m['first_stop_speed_mps'],m['second_stop_speed_mps'])<.01 and abs(m['yaw_at_second_leg_deg']-90)<1)
check('G3 actual descending ground event',abs(m['touchdown_height_m'])<1e-8 and -.01<=m['touchdown_vz_mps']<0 and m['max_descent_speed_mps']<=.01 and m['landing_horizontal_error_m']<.01)
check('Combined energy screen',s['recovery_combined_energy_Wh']<a.E_USABLE)
r=s['refined_mission'];check('Time-step convergence',abs(r['energy_Wh']-m['energy_Wh'])<.001 and abs(r['leg1_distance_m']-m['leg1_distance_m'])<1e-4 and abs(r['touchdown_vz_mps']-m['touchdown_vz_mps'])<1e-5)
for f,d in s['rotor_inertia_sensitivity'].items():
    check('Sensitivity J x '+f+' landing and energy',d['max_descent_speed_mps']<=.01 and abs(d['touchdown_height_m'])<1e-8 and d['energy_Wh']<a.E_USABLE, f"energy {d['energy_Wh']:.4f} Wh; peak descent {d['max_descent_speed_mps']:.5f} m/s; yaw {d['yaw_at_second_leg_deg']:.3f} deg; pack current {d['max_pack_current_A']:.2f} A")
print(f'\n{sum(c[1] for c in checks)}/{len(checks)} numerical checks passed. These are NOT hardware certification or instructor-approved tolerances.')
if not all(c[1] for c in checks): raise SystemExit(1)

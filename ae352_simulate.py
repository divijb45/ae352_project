

from pathlib import Path
import json

import numpy as np
from scipy.integrate import solve_ivp
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


OUT = Path(__file__).resolve().parent / "figures"
OUT.mkdir(exist_ok=True)

G = 9.80665
M = 2.0
ARM = .17
D = ARM/np.sqrt(2)
PROPELLER_R = .1143
# Component geometry estimates; not CAD measurements. Origin at rotor plane.
COMPONENTS=[]
def part(name,m,xyz,dims): COMPONENTS.append((name,m,np.array(xyz,float),np.array(dims,float)))
for i,(x,y) in enumerate([(D,-D),(-D,-D),(-D,D),(D,D)],1):
    part(f'motor/adapter/prop {i}',.0675+.008+.63*.028349523125,(x,y,0),(.028,.028,.034))
    part(f'arm {i}',.09/4,(x/2,y/2,-.025),(0,0,0))
    part(f'ESC {i}',.006,(x*.7,y*.7,-.025),(.024,.015,.006))
part('central frame',.10,(0,0,-.035),(.14,.14,.012))
part('battery',.322,(0,0,.012),(.139,.043,.026))
part('flight controller',.010,(0,0,.04),(.036,.036,.008))
part('range/flow',.008,(0,0,-.075),(.03,.03,.015))
part('receiver',.0022,(0,0,.045),(.02,.02,.005))
part('power harness/wiring',.050,(0,0,-.015),(.12,.12,.015))
part('fasteners/standoffs',.020,(0,0,-.015),(.12,.12,.06))
part('mounting plate/straps/landing supports',.050,(0,0,-.07),(.14,.12,.05))
DRY_MASS=sum(c[1] for c in COMPONENTS)
PAYLOAD=M-DRY_MASS
BALLAST_T=PAYLOAD/(7850*.12*.10)
part('centered steel test ballast',PAYLOAD,(0,0,-.055),(.12,.10,BALLAST_T))
COM=sum(m*x for _,m,x,_ in COMPONENTS)/M
I=sum(m*((np.sum(dims**2)-dims**2)/12+np.sum((x-COM)**2)-(x-COM)**2) for _,m,x,dims in COMPONENTS)
# azimuth-averaged propeller inertia and intrinsic slender-arm inertia
I+=4*np.array([.5,.5,1.])*(.63*.028349523125*PROPELLER_R**2/3)
I+=.09*ARM**2/12*np.array([.5,.5,1.])
IXX,IYY,IZZ=I
RATED_FORCE = G                 # 1000 gf, N, one rotor
RATED_RPM = 9372.0              # 1000 gf APC9060 / X2216 V3, rpm
RATED_OMEGA = RATED_RPM * 2 * np.pi / 60
K_F = RATED_FORCE / RATED_OMEGA**2
K_M = 0.015 * K_F             # provisional reaction-torque-arm ratio [m]
OMEGA_MAX = RATED_OMEGA
J_ROTOR = 8.5e-5               # kg m^2, provisional plant inertia
J_EST = J_ROTOR                 # controller estimate, held fixed in sensitivity runs
MOTOR_RESPONSE = 0.12          # s, provisional desired-speed response
MOTOR_TORQUE_LIMIT = 0.20      # N m, provisional cap; verify with hardware
E_CAPACITY = 14.8 * 4.0       # Wh, nominal
E_USABLE = 0.8 * E_CAPACITY    # Wh, assumed reserve
AVIONICS_POWER = 8.0           # W, provisional auxiliary load

THRUST_GF = np.array([0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000])
POWER_W = np.array([0,10.36,23.68,41.44,59.20,78.44,100.64,124.32,149.48,179.08,213.12])
LOSS_FACTOR=1.10
ACCEL_EFF=.75
V_MIN=13.2
DESCENT_SPEED=.0075
LAND_START=26.
HOVER_OMEGA=np.sqrt(M*G/(4*K_F))
SPIN_SIGNS = np.array([1, -1, 1, -1])     # observed from above, CCW=+1


def smoothstep(s):
    s = np.clip(s, 0., 1.)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def dsmoothstep(s):
    s = np.clip(s, 0., 1.)
    return 30 * s**2 - 60 * s**3 + 30 * s**4


def d2smoothstep(s):
    s = np.clip(s, 0., 1.)
    return 60 * s - 180 * s**2 + 120 * s**3


def leg(t, start_t, duration, origin, destination):
    """C2 smooth Cartesian motion reference with zero endpoint v and a."""
    s = np.clip((t - start_t) / duration, 0, 1)
    delta = np.asarray(destination, float) - np.asarray(origin, float)
    return (np.asarray(origin) + delta * smoothstep(s),
            delta * dsmoothstep(s) / duration,
            delta * d2smoothstep(s) / duration**2)


def trajectory(case, t):
    """Return reference position, velocity, acceleration, yaw, yaw rate, yaw acceleration."""
    if case == "hover":
        return (np.array([0., 0., 1.]), np.zeros(3), np.zeros(3), 0., 0., 0.)
    if case == "circle":
        w = .5 / 2
        return (np.array([2 * np.cos(w * t), 2 * np.sin(w * t), 1.]),
                np.array([-.5 * np.sin(w * t), .5 * np.cos(w * t), 0.]),
                np.array([-.125 * np.cos(w * t), -.125 * np.sin(w * t), 0.]),
                0., 0., 0.)
    # Airborne mission: climb 0-5, legs 6-11 and 18-23, yaw 13-16, descent from 26.
    segments = [(0., 5., [0, 0, 0], [0, 0, 1]),
                (6., 5., [0, 0, 1], [5, 0, 1]),
                (18., 5., [5, 0, 1], [5, 5, 1]),
                (26., 8., [5, 5, 1], [5, 5, 0])]
    if t < 5:
        pos, vel, acc = leg(t, *segments[0])
    elif t < 6:
        pos, vel, acc = np.array([0., 0., 1.]), np.zeros(3), np.zeros(3)
    elif t < 11:
        pos, vel, acc = leg(t, *segments[1])
    elif t < 18:
        pos, vel, acc = np.array([5., 0., 1.]), np.zeros(3), np.zeros(3)
    elif t < 23:
        pos, vel, acc = leg(t, *segments[2])
    elif t < 26:
        pos, vel, acc = np.array([5., 5., 1.]), np.zeros(3), np.zeros(3)
    else:
        u=max(t-LAND_START,0.); h=min(u/2.,1.)
        ramp=3*h*h-2*h**3
        integral=2*(h**3-.5*h**4)+max(u-2.,0.)
        pos=np.array([5.,5.,1.-DESCENT_SPEED*integral])
        vel=np.array([0.,0.,-DESCENT_SPEED*ramp])
        acc=np.array([0.,0.,-DESCENT_SPEED*(6*h-6*h*h)/2.])
    syaw = np.clip((t - 13) / 3, 0., 1.)
    yaw = np.pi / 2 * smoothstep(syaw)
    yawdot = (np.pi / 6) * dsmoothstep(syaw) if 13 <= t <= 16 else 0.
    yawddot = (np.pi / 18) * d2smoothstep(syaw) if 13 <= t <= 16 else 0.
    return pos, vel, acc, yaw, yawdot, yawddot


def rotation(phi, theta, psi):
    c1, s1 = np.cos(phi), np.sin(phi)
    c2, s2 = np.cos(theta), np.sin(theta)
    c3, s3 = np.cos(psi), np.sin(psi)
    return np.array([[c3*c2, c3*s2*s1-s3*c1, c3*s2*c1+s3*s1],
                     [s3*c2, s3*s2*s1+c3*c1, s3*s2*c1-c3*s1],
                     [-s2, s1*c2, c1*c2]])


def commands(case, t, state):
    pos, angles, vel, rates, omega = state[:3], state[3:6], state[6:9], state[9:12], state[12:16]
    pref, vref, aref, psi_ref, psi_dot_ref, psi_ddot_ref = trajectory(case, t)
    acceleration = aref + np.array([8.0, 8.0, 6.0])*(pref-pos) + np.array([5., 5., 4.5])*(vref-vel)
    # Provisional maximum tilt (<= 20deg), implemented by capping a_horizontal.
    acceleration[2] = np.clip(acceleration[2],-3.,3.)
    acceleration[0:2] *= min(1., max(0., G + acceleration[2])*np.tan(np.deg2rad(20)) /
                                 max(np.linalg.norm(acceleration[:2]), 1.e-9))
    thrust_vector = M * (acceleration + np.array([0., 0., G]))
    thrust = np.linalg.norm(thrust_vector)
    bz = thrust_vector / max(thrust, 1.e-9)
    cp, sp = np.cos(psi_ref), np.sin(psi_ref)
    desired_phi = np.arcsin(np.clip(sp*bz[0] - cp*bz[1], -.99, .99))
    desired_theta = np.arctan2(cp*bz[0] + sp*bz[1], bz[2])
    phi, theta, psi = angles
    yawerr = (psi_ref - psi + np.pi) % (2*np.pi) - np.pi
    angle_err = np.array([desired_phi-phi, desired_theta-theta, yawerr])
    # Reference attitude feedforward from the prescribed acceleration, not measured state.
    def ref_angles(time):
        _,_,ar,yr,_,_=trajectory(case,time)
        v=ar+np.array([0.,0.,G]);v=v/np.linalg.norm(v)
        c,s=np.cos(yr),np.sin(yr)
        return np.array([np.arcsin(np.clip(s*v[0]-c*v[1],-.99,.99)),np.arctan2(c*v[0]+s*v[1],v[2]),yr])
    eps=.005; a0=ref_angles(t); am=ref_angles(t-eps); ap=ref_angles(t+eps)
    euler_rate=(ap-am)/(2*eps); euler_acc=(ap-2*a0+am)/eps**2
    def body_map(a):
        f,h,_=a
        return np.array([[1,0,-np.sin(h)],[0,np.cos(f),np.sin(f)*np.cos(h)],[0,-np.sin(f),np.cos(f)*np.cos(h)]])
    desired_rates=body_map(a0)@euler_rate
    desired_acc=body_map(a0)@euler_acc+((body_map(ap)-body_map(am))/(2*eps))@euler_rate
    torques=np.array([1.15,1.15,.070])*angle_err+np.array([.34,.34,.075])*(desired_rates-rates)+I*desired_acc+np.cross(desired_rates,I*desired_rates)
    a = thrust / K_F
    b = torques[0] / (D*K_F)
    c = torques[1] / (D*K_F)
    e = torques[2] / K_M
    omega_cmd_sq = .25 * np.array([a-b-c-e, a-b+c+e, a+b+c-e, a+b-c+e])
    omega_cmd = np.sqrt(np.clip(omega_cmd_sq, 0., OMEGA_MAX**2))
    motor_torque = np.clip(K_M*omega**2 + J_EST*(omega_cmd-omega)/MOTOR_RESPONSE,
                           0., MOTOR_TORQUE_LIMIT)
    return motor_torque, thrust, torques, omega_cmd


def eom(t, state, case):
    phi, theta, psi = state[3:6]
    p, q, r = state[9:12]
    omega = state[12:16]
    motor_torque, _, _, _ = commands(case, t, state)
    forces = K_F*omega**2
    total_thrust = np.sum(forces)
    body_torque = np.array([D*(-forces[0]-forces[1]+forces[2]+forces[3]),
                            D*(-forces[0]+forces[1]+forces[2]-forces[3]),
                            -np.dot(SPIN_SIGNS, motor_torque)])
    acc = rotation(phi, theta, psi)[:, 2]*total_thrust/M - np.array([0., 0., G])
    euler_dot = np.array([p + np.tan(theta)*(q*np.sin(phi)+r*np.cos(phi)),
                          q*np.cos(phi) - r*np.sin(phi),
                          (q*np.sin(phi)+r*np.cos(phi))/np.cos(theta)])
    rate_dot = (body_torque - np.cross(np.array([p,q,r]), I*np.array([p,q,r])))/I
    omega_dot = (motor_torque-K_M*omega**2)/J_ROTOR
    power = electrical_power(omega,motor_torque).sum() + AVIONICS_POWER
    return np.r_[state[6:9], euler_dot, acc, rate_dot, omega_dot, power/3600]


def electrical_power(omega,torque):
    static=np.interp(K_F*omega**2/G*1000,THRUST_GF,POWER_W)
    extra=np.maximum(0.,(torque-K_M*omega**2)*omega)/ACCEL_EFF
    # Additional resistive loss proxy from equivalent torque current (not a BLDC circuit model).
    kt=60/(2*np.pi*880); extra+=.089*np.maximum(0.,(torque/kt)**2-(K_M*omega**2/kt)**2)
    return LOSS_FACTOR*(static+extra)

def integrate(fun,span,initial,step=.025,events=None,rtol=3e-7):
    sol=solve_ivp(fun,span,initial,rtol=rtol,atol=1e-9,max_step=step,dense_output=True,events=events)
    if not sol.success: raise RuntimeError(sol.message)
    return sol

def sample(sol,dt=.05):
    t=np.linspace(sol.t[0],sol.t[-1],int(np.ceil((sol.t[-1]-sol.t[0])/dt))+1)
    return t,sol.sol(t).T

def spool_commands(omega):
    return np.clip(K_M*omega**2+J_EST*(HOVER_OMEGA*1.05-omega)/MOTOR_RESPONSE,0,MOTOR_TORQUE_LIMIT)

def spool_rhs(t,state):
    omega=state[12:16]; torque=spool_commands(omega)
    # Ideal level ground: reaction mg-T while T<=mg, no pose motion.
    return np.r_[np.zeros(12),(torque-K_M*omega**2)/J_ROTOR,(electrical_power(omega,torque).sum()+AVIONICS_POWER)/3600]

def liftoff(t,state): return K_F*np.sum(state[12:16]**2)-M*G
liftoff.terminal=True; liftoff.direction=1

def touchdown(t,state):
    # Ignore the initial ground point, then detect ANY descending crossing.
    return state[2] if t>1e-4 else 1e-6
touchdown.terminal=True; touchdown.direction=-1

def simulate(case,duration,disturbed=False,step=.025,rtol=3e-7):
    initial=np.zeros(17);initial[12:16]=HOVER_OMEGA
    if case=='hover':
        initial[2]=1.
        if disturbed: initial[:3]=[.08,-.05,1.10]; initial[3]=np.deg2rad(5)
    if case=='circle':
        initial[:3]=[2.,0.,1.];initial[6:9]=[0.,.5,0.];initial[4]=np.arctan2(-.125,G)
        initial[12:16]=np.sqrt(M*np.hypot(.125,G)/(4*K_F))
        if disturbed: initial[:3]=[2.15,0.,1.08];initial[6:9]=0.;initial[3:6]=0.
    if case=='mission':
        initial[12:16]=0.
        ground=integrate(spool_rhs,(0,5),initial,step,liftoff,rtol)
        if not ground.t_events[0].size: raise RuntimeError('No liftoff')
        offset=ground.t[-1]
        flight=integrate(lambda t,y:eom(t,y,case),(0,duration),ground.y[:,-1],step,touchdown,rtol)
        if not flight.t_events[0].size: raise RuntimeError('No touchdown')
        if flight.t[-1]<LAND_START: raise RuntimeError(f'Early ground contact at {flight.t[-1]:.3f} s')
        t0,y0=sample(ground);t,y=sample(flight)
        return np.r_[t0-offset,t[1:]],np.vstack([y0,y[1:]])
    return sample(integrate(lambda t,y:eom(t,y,case),(0,duration),initial,step,None,rtol))

def style():
    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":10,
                         "axes.spines.top":False,"axes.spines.right":False,
                         "axes.labelcolor":"#243148","text.color":"#243148",
                         "axes.titleweight":"semibold","savefig.dpi":170,
                         "grid.alpha":0.24})


def output_plot(name):
    plt.savefig(OUT / name, bbox_inches="tight", pad_inches=.15)
    plt.close()


def diagnostics(case,t,y):
    ref=np.array([trajectory(case,max(0.,ti))[0] for ti in t]);yaw=np.array([trajectory(case,max(0.,ti))[3] for ti in t])
    q=np.array([spool_commands(row[12:16]) if ti<0 else commands(case,ti,row)[0] for ti,row in zip(t,y)])
    pw=np.array([electrical_power(row[12:16],qq) for row,qq in zip(y,q)])
    return ref,yaw,q,pw

def analyze(data):
    summary={'mass_kg':M,'dry_mass_kg':DRY_MASS,'payload_kg':PAYLOAD,'ballast_thickness_m':BALLAST_T,'com_m':COM.tolist(),'inertia_kg_m2':I.tolist(),'rotor_inertia':J_ROTOR,'kf':K_F,'km':K_M,'usable_Wh':E_USABLE}
    for name,(t,y) in data.items():
        case=name.split('_')[0];ref,yaw,q,pw=diagnostics(case,t,y)
        speed=np.linalg.norm(y[:,6:8],axis=1);err=np.linalg.norm(y[:,:3]-ref,axis=1)
        hold=t>=15 if name.endswith('recovery') else np.ones(len(t),bool)
        d={'duration_s':float(t[-1]-t[0]),'energy_Wh':float(y[-1,16]),'max_position_error_m':float(err.max()),'hold_max_position_error_m':float(err[hold].max()),'hold_max_alt_error_m':float(abs(y[hold,2]-ref[hold,2]).max()),'max_rpm':float(y[:,12:16].max()*30/np.pi),'min_rpm':float(y[:,12:16].min()*30/np.pi),'max_torque_Nm':float(q.max()),'min_torque_Nm':float(q.min()),'max_thrust_gf':float((K_F*y[:,12:16]**2/G*1000).max()),'max_motor_current_A':float(pw.max()/V_MIN),'max_pack_current_A':float((pw.sum(axis=1).max()+AVIONICS_POWER)/V_MIN),'max_tilt_deg':float(np.rad2deg(np.arccos(np.clip(np.cos(y[:,3])*np.cos(y[:,4]),-1,1))).max()),'min_height_m':float(y[:,2].min())}
        if case=='circle':
            rad=np.linalg.norm(y[:,:2],axis=1);d.update(hold_max_radius_error_m=float(abs(rad[hold]-2).max()),hold_mean_speed_mps=float(np.trapezoid(speed[hold],t[hold])/(t[hold][-1]-t[hold][0])),hold_max_speed_error_mps=float(abs(speed[hold]-.5).max()))
        if case=='mission':
            def at(tm,idx):return float(np.interp(tm,t,y[:,idx]))
            for k,start,stop,axis in [(1,6,11,0),(2,18,23,1)]:
                dist=at(stop,axis)-at(start,axis);d[f'leg{k}_distance_m']=dist;d[f'leg{k}_avg_speed_mps']=dist/(stop-start)
                mask=(t>=start)&(t<=stop);d[f'leg{k}_alt_error_m']=float(abs(y[mask,2]-1).max());d[f'leg{k}_cross_track_m']=float(abs(y[mask,1-axis]-(0 if k==1 else 5)).max())
            d.update(first_stop_speed_mps=float(np.hypot(at(13,6),at(13,7))),second_stop_speed_mps=float(np.hypot(at(26,6),at(26,7))),yaw_at_second_leg_deg=float(np.rad2deg(at(18,5))),touchdown_s=float(t[-1]),touchdown_height_m=float(y[-1,2]),touchdown_vz_mps=float(y[-1,8]),max_descent_speed_mps=float(abs(y[t>=LAND_START,8]).max()),landing_horizontal_error_m=float(np.linalg.norm(y[-1,:2]-[5,5])),liftoff_spool_s=float(-t[0]),final_x_m=float(y[-1,0]),final_y_m=float(y[-1,1]))
        summary[name]=d
        np.savetxt(OUT/f'{name}.csv',np.c_[t,y,ref,yaw,q,pw],delimiter=',',comments='',header='t_s,x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad,vx_mps,vy_mps,vz_mps,p_rad_s,q_rad_s,r_rad_s,omega1,omega2,omega3,omega4,energy_Wh,xref,yref,zref,yawref,Q1,Q2,Q3,Q4,P1_W,P2_W,P3_W,P4_W')
    if 'hover' in summary: summary['nominal_combined_energy_Wh']=sum(summary[k]['energy_Wh'] for k in ['hover','circle','mission'])
    if 'hover_recovery' in summary: summary['recovery_combined_energy_Wh']=sum(summary[k]['energy_Wh'] for k in ['hover_recovery','circle_recovery','mission'])
    return summary

def create_plots(data):
    style();palette=['#176c94','#c97020','#287e63','#7954a1']
    for name,(t,y) in data.items():
        case=name.split('_')[0];ref,yaw,q,pw=diagnostics(case,t,y)
        fig,ax=plt.subplots(2,3,figsize=(11,5.1),layout='constrained')
        for j,label in enumerate(['x','y','z']):
            ax[0,j].plot(t,ref[:,j],'--',color='.55',lw=1.5,label='Reference');ax[0,j].plot(t,y[:,j],color=palette[0],lw=1,label='Actual');ax[0,j].set_ylabel(label+' (m)')
            ax[1,j].plot(t,np.rad2deg(y[:,3+j]),color=palette[1],lw=1);ax[1,j].set_ylabel(['Roll','Pitch','Yaw'][j]+' (deg)')
        ax[0,0].legend(fontsize=8)
        for a in ax.flat:a.grid(True);a.set_xlabel('Time after liftoff (s)' if case=='mission' else 'Time (s)')
        fig.suptitle(name.replace('_',' ').title()+': rigid-body coordinates');output_plot(name+'_pose.png')
        fig,ax=plt.subplots(1,3,figsize=(11,3.15),layout='constrained')
        for j in range(4):
            ax[0].plot(t,y[:,12+j]*30/np.pi,label=f'Rotor {j+1}',color=palette[j],lw=1);ax[1].plot(t,q[:,j],color=palette[j],lw=1)
        ax[0].set_ylabel('Rotor speed (rpm)');ax[0].legend(fontsize=7,ncol=2);ax[1].set_ylabel('Motor torque (N m)');ax[2].plot(t,pw.sum(axis=1)+AVIONICS_POWER,color=palette[0]);ax[2].set_ylabel('Electrical power (W)')
        for a in ax:a.set_xlabel('Time (s)');a.grid(True)
        fig.suptitle(name.replace('_',' ').title()+': actual actuator histories');output_plot(name+'_actuators.png')
    t,y=data['circle_recovery'];ref,_,_,_=diagnostics('circle',t,y)
    fig,ax=plt.subplots(1,3,figsize=(10.8,3.0),layout='constrained')
    ax[0].plot(ref[:,0],ref[:,1],'--',color='.6');ax[0].plot(y[:,0],y[:,1],color=palette[0]);ax[0].set_aspect('equal');ax[0].set_xlabel('x (m)');ax[0].set_ylabel('y (m)');ax[1].plot(t,np.linalg.norm(y[:,:2],axis=1)-2);ax[1].set_ylabel('Radius error (m)');ax[2].plot(t,np.linalg.norm(y[:,6:8],axis=1));ax[2].axhline(.5,ls='--',color='.5');ax[2].set_ylabel('Horizontal speed (m/s)')
    for a in ax[1:]:a.set_xlabel('Time (s)');a.axvline(15,color='.5',ls=':')
    for a in ax:a.grid(True)
    output_plot('circle_tracking.png')
    t,y=data['mission'];ref,_,_,_=diagnostics('mission',t,y)
    fig,ax=plt.subplots(1,3,figsize=(10.8,3.1),layout='constrained')
    ax[0].plot(ref[:,0],ref[:,1],'--',color='.5');ax[0].plot(y[:,0],y[:,1]);ax[0].set_aspect('equal');ax[0].set_xlabel('x (m)');ax[0].set_ylabel('y (m)');ax[1].plot(t,np.linalg.norm(y[:,6:8],axis=1));ax[1].set_xlim(0,26);ax[1].set_xlabel('Time after liftoff (s)');ax[1].set_ylabel('Horizontal speed (m/s)')
    mask=t>=LAND_START;ax[2].plot(t[mask],y[mask,8]);ax[2].axhline(-.01,ls='--',color='#a33');ax[2].plot(t[-1],y[-1,8],'o');ax[2].set_xlabel('Time after liftoff (s)');ax[2].set_ylabel('Descent velocity (m/s)')
    for a in ax:a.grid(True)
    output_plot('mission_tracking.png')
    fig,ax=plt.subplots(figsize=(8,3),layout='constrained')
    for name in ['hover','circle','mission','hover_recovery','circle_recovery']:
        t,y=data[name];ax.plot(t-t[0],y[:,16],label=name.replace('_',' '))
    ax.axhline(E_USABLE,ls='--',color='#a33',label='Usable capacity');ax.set_xlabel('Elapsed test time (s)');ax.set_ylabel('Energy used (Wh)');ax.legend(ncol=3,fontsize=8);ax.grid(True);output_plot('energy.png')

def main():
    global J_ROTOR
    data={name:simulate(case,duration,dist) for name,case,duration,dist in [('hover','hover',120,False),('hover_recovery','hover',135,True),('circle','circle',60,False),('circle_recovery','circle',75,True),('mission','mission',180,False)]}
    summary=analyze(data);(OUT/'simulation_summary.json').write_text(json.dumps(summary,indent=2));create_plots(data)
    nominal=J_ROTOR;sensitivity={}
    for factor in [.5,1.5]:
        J_ROTOR=nominal*factor;name=f'mission_J{factor}';sensitivity[str(factor)]=analyze({name:simulate('mission',180)})[name]
    J_ROTOR=nominal
    summary['rotor_inertia_sensitivity']=sensitivity;summary['refined_mission']=analyze({'mission_tight':simulate('mission',180,step=.0125,rtol=1e-8)})['mission_tight']
    (OUT/'simulation_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
    import runpy
    runpy.run_path(str(OUT.parent/'make_metrics.py'))
    runpy.run_path(str(OUT.parent/'plot_details.py'))

if __name__=='__main__': main()

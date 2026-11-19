"""AE 352 quadrotor preliminary design simulation.

Reproducible 6-DOF rigid-body flight model with four rotating motor states,
individual applied motor torques, and a battery-energy accumulator. Static
propeller power is interpolated from original SunnySky X2216/APC9060 data.
The approximate rotor-speed thrust calibration is sourced from a separate
X2216 V3/APC9060 test and is identified as provisional in the report.

Run: python ae352_simulate.py
"""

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
M = 2.0                         # kg, fully loaded design mass
ARM = 0.17                      # m, center to each of four motors
D = ARM / np.sqrt(2)
PROPELLER_R = 0.1143            # m, APC 9x6 radius
MOTOR_PROP = 0.072 + 0.63 * 0.028349523125
CENTRAL_MASS = M - 4 * MOTOR_PROP
BODY_WIDTH = 0.14              # m, *provisional* central-mass envelope
BODY_HEIGHT = 0.07             # m
IXX = 2 * MOTOR_PROP * ARM**2 + CENTRAL_MASS * (BODY_WIDTH**2 + BODY_HEIGHT**2) / 12
IYY = IXX
IZZ = 4 * MOTOR_PROP * ARM**2 + CENTRAL_MASS * (2 * BODY_WIDTH**2) / 12
I = np.array([IXX, IYY, IZZ])

RATED_FORCE = G                 # 1000 gf, N, one rotor
RATED_RPM = 9372.0              # 1000 gf 9x6 APC V3 proxy, rpm
RATED_OMEGA = RATED_RPM * 2 * np.pi / 60
K_F = RATED_FORCE / RATED_OMEGA**2
K_M = 0.015 * K_F             # provisional reaction-torque-arm ratio [m]
OMEGA_MAX = RATED_OMEGA
J_ROTOR = 1.0e-5               # kg m^2, provisional
MOTOR_RESPONSE = 0.08          # s, provisional desired-speed response
MOTOR_TORQUE_LIMIT = 0.20      # N m, provisional cap; verify with hardware
E_CAPACITY = 14.8 * 4.0       # Wh, nominal
E_USABLE = 0.8 * E_CAPACITY    # Wh, assumed reserve
AVIONICS_POWER = 8.0           # W, provisional auxiliary load

THRUST_GF = np.array([0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000])
POWER_W = np.array([0, 11.84, 26.64, 44.40, 63.64, 87.32, 113.96,
                    139.12, 168.72, 201.28, 224.96])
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
    # Takeoff [0,5]; first 5 m leg [6,11]; 3-second stop, left yaw
    # [14,17]; second 5 m leg [18,23]; 3-second stop; land [26,34].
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
    elif t < 34:
        pos, vel, acc = leg(t, *segments[3])
    else:
        pos, vel, acc = np.array([5., 5., 0.]), np.zeros(3), np.zeros(3)
    syaw = np.clip((t - 14) / 3, 0., 1.)
    yaw = np.pi / 2 * smoothstep(syaw)
    yawdot = (np.pi / 6) * dsmoothstep(syaw) if 14 <= t <= 17 else 0.
    yawddot = (np.pi / 18) * d2smoothstep(syaw) if 14 <= t <= 17 else 0.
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
    acceleration[0:2] *= min(1., (G + acceleration[2])*np.tan(np.deg2rad(20)) /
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
    desired_r = psi_dot_ref * np.cos(desired_theta) * np.cos(desired_phi)
    desired_rates = np.array([0., 0., desired_r])
    torques = np.array([1.40, 1.40, .070])*angle_err + np.array([.25, .25, .075])*(desired_rates-rates)
    torques[2] += IZZ*psi_ddot_ref
    a = thrust / K_F
    b = torques[0] / (D*K_F)
    c = torques[1] / (D*K_F)
    e = torques[2] / K_M
    omega_cmd_sq = .25 * np.array([a-b-c-e, a-b+c+e, a+b+c-e, a+b-c+e])
    omega_cmd = np.sqrt(np.clip(omega_cmd_sq, 0., OMEGA_MAX**2))
    motor_torque = np.clip(K_M*omega**2 + J_ROTOR*(omega_cmd-omega)/MOTOR_RESPONSE,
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
    power = np.sum(np.interp(forces/G*1000., THRUST_GF, POWER_W)) + AVIONICS_POWER
    return np.r_[state[6:9], euler_dot, acc, rate_dot, omega_dot, power/3600]


def simulate(case, duration, time_step=.10):
    initial = np.zeros(17)
    initial[12:16] = np.sqrt(M*G/(4*K_F))
    if case == "hover":
        initial[2] = 1.
    if case == "circle":
        initial[:3] = [2., 0., 1.]
        initial[6:9] = [0., .5, 0.]
        # Circular path requires an inward centripetal force at startup.
        init_acc = np.array([-.125, 0, G])
        initial[4] = np.arctan2(init_acc[0], init_acc[2])
        initial[12:16] = np.sqrt(M*np.linalg.norm(init_acc)/(4*K_F))
    t_eval = np.linspace(0., duration, round(duration/time_step)+1)
    sol = solve_ivp(eom, (0, duration), initial, args=(case,), t_eval=t_eval,
                    max_step=.025, rtol=3e-7, atol=1e-8)
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.t, sol.y.T


def style():
    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":10,
                         "axes.spines.top":False,"axes.spines.right":False,
                         "axes.labelcolor":"#243148","text.color":"#243148",
                         "axes.titleweight":"semibold","savefig.dpi":170,
                         "grid.alpha":0.24})


def output_plot(name):
    plt.savefig(OUT / name, bbox_inches="tight", pad_inches=.15)
    plt.close()


def create_plots(data):
    style()
    palette = ["#136b9d", "#e78328", "#3d947a"]
    fig, axes = plt.subplots(1, 3, figsize=(11.7, 3.2))
    t, y = data["hover"]
    for i, lbl in enumerate(["x", "y", "z"]):
        axes[0].plot(t, y[:, i], label=lbl, color=palette[i])
    axes[0].set_title("Position")
    axes[0].set_ylabel("m"); axes[0].legend(ncol=3, loc="lower right")
    for i,lbl in enumerate(["roll", "pitch", "yaw"]):
        axes[1].plot(t, np.rad2deg(y[:, i+3]), color=palette[i], label=lbl)
    axes[1].set_title("Attitude")
    axes[1].set_ylabel("deg"); axes[1].legend(ncol=1,loc="upper right")
    axes[2].plot(t, y[:,16], color="#28658f", lw=2)
    axes[2].set_title("Battery energy")
    axes[2].set_ylabel("Wh")
    for ax in axes:
        ax.set_xlabel("Time (s)")
        ax.grid(True)
    fig.suptitle("Goal 1 | 120 s hover at z = 1 m", y=1.05)
    fig.tight_layout()
    output_plot("hover.png")

    t,y=data["circle"]
    ref=np.array([trajectory("circle",t0)[0] for t0 in t])
    fig, axes=plt.subplots(1,2,figsize=(9,3.55))
    axes[0].plot(ref[:,0], ref[:,1], "--", color="#8b97a7",lw=1.6,label="Required")
    axes[0].plot(y[:,0], y[:,1], color="#176c94",lw=1.6,label="Simulated")
    axes[0].axis("equal"); axes[0].set_xlabel("x (m)"); axes[0].set_ylabel("y (m)")
    axes[0].legend(loc="lower left"); axes[0].grid(True)
    speed=np.linalg.norm(y[:,6:8],axis=1)
    axes[1].plot(t,speed,color="#176c94",label="Horizontal speed")
    axes[1].plot(t,y[:,2],color="#e78328",label="Altitude")
    axes[1].axhline(.5, ls="--",lw=.8,color="#176c94",alpha=.55)
    axes[1].axhline(1, ls="--",lw=.8,color="#e78328",alpha=.55)
    axes[1].set_xlabel("Time (s)"); axes[1].set_ylabel("Value (m/s or m)")
    axes[1].legend(loc="best");axes[1].grid(True)
    fig.suptitle("Goal 2 | 2 m-radius circle, 0.5 m/s, 60 s", y=1.03)
    fig.tight_layout()
    output_plot("circle.png")

    t,y=data["mission"]
    r=np.array([trajectory("mission",ti)[0] for ti in t]);
    fig,axes=plt.subplots(2,2,figsize=(9.2,6.5))
    for i,lbl in enumerate(["x","y","z"]):
        axes[0,0].plot(t,y[:,i],label=lbl,color=palette[i]);
        axes[0,0].plot(t,r[:,i],"--",alpha=.45,color=palette[i])
    axes[0,0].set_ylabel("Position (m)");axes[0,0].legend(ncol=3)
    axes[0,1].plot(y[:,0],y[:,1],color="#176c94",lw=1.7,label="Simulated")
    axes[0,1].plot(r[:,0],r[:,1],"--",color="#8b97a7",lw=1.1,label="Required")
    axes[0,1].set_xlabel("x (m)");axes[0,1].set_ylabel("y (m)")
    axes[0,1].axis("equal");axes[0,1].legend()
    axes[1,0].plot(t,np.rad2deg(y[:,5]),color="#3d947a",label="Actual yaw")
    axes[1,0].plot(t,[np.rad2deg(trajectory("mission",ti)[3]) for ti in t],"--",color="#394e63",alpha=.7,label="Command")
    axes[1,0].set_xlabel("Time (s)");axes[1,0].set_ylabel("Yaw (deg)");axes[1,0].legend()
    axes[1,1].plot(t,y[:,8],color="#e78328",label="Vertical speed")
    axes[1,1].axhline(0.01,ls="--",color="#9d4d5c",lw=.8)
    axes[1,1].axhline(-0.01,ls="--",color="#9d4d5c",lw=.8)
    axes[1,1].set_xlim(26,37);axes[1,1].set_xlabel("Time (s)")
    axes[1,1].set_ylabel("Vertical speed (m/s)");axes[1,1].legend()
    for ax in axes.ravel():ax.grid(True)
    fig.suptitle("Goal 3 | takeoff, two 5 m legs, 90 deg left yaw, landing",y=1.00)
    fig.tight_layout()
    output_plot("mission.png")

    fig,ax=plt.subplots(figsize=(8.8,3.4))
    for case,c in [("hover",palette[0]),("circle",palette[1]),("mission",palette[2])]:
        t,y=data[case]
        ax.plot(t,y[:,16],color=c,lw=2,label=case.capitalize())
    ax.axhline(E_USABLE,color="#bc5666",ls="--",lw=1.5,label="80% usable battery energy")
    ax.set_ylabel("Electrical energy used (Wh)");ax.set_xlabel("Time (s)")
    ax.legend(ncol=4,loc="upper center");ax.grid(True)
    fig.tight_layout()
    output_plot("energy.png")


def analyze(data):
    summary = {"design_mass_kg":M,"dry_mass_kg":1.0726 - 0.0884 + 4*.63*.028349523125,
               "payload_allowance_kg":M-(1.0726 - 0.0884 + 4*.63*.028349523125),
               "Ixx_kg_m2":IXX,"Iyy_kg_m2":IYY,"Izz_kg_m2":IZZ,
               "kF_N_s2_rad2":K_F,"kM_Nm_s2_rad2":K_M,
               "battery_usable_Wh":E_USABLE,"no_load_tip_Mach_nominal":880*14.8 * np.pi/30 * PROPELLER_R /343,
               "part_cost_usd":sum([75.96,12.88,51.96,95.99,36,34.99,10,5,18.99])}
    for case,(t,y) in data.items():
        pref=np.array([trajectory(case,ti)[0] for ti in t])
        pos_err=np.linalg.norm(y[:,:3]-pref,axis=1)
        horizontal=np.linalg.norm(y[:,6:8],axis=1)
        forces=K_F*y[:,12:16]**2
        summary[case]={"duration_s":float(t[-1]),"energy_Wh":float(y[-1,16]),
                       "max_pos_error_m":float(pos_err.max()),
                       "min_height_m":float(y[:,2].min()),
                       "max_rotor_gf":float((forces/G*1000).max()),
                       "max_total_power_W":float((np.sum(np.interp(forces/G*1000.,THRUST_GF,POWER_W),axis=1)+AVIONICS_POWER).max()),
                       "battery_fraction_usable":float(y[-1,16]/E_USABLE)}
        if case == "hover":
            summary[case]["max_alt_error_m"]=float(np.max(np.abs(y[:,2]-1)))
            summary[case]["max_horizontal_deviation_m"]=float(np.max(np.linalg.norm(y[:,:2],axis=1)))
        if case == "circle":
            radius=np.linalg.norm(y[:,:2],axis=1)
            summary[case].update({"max_radius_err_m":float(np.max(abs(radius-2))),
                                  "max_alt_error_m":float(max(abs(y[:,2]-1))),
                                  "mean_speed_mps":float(horizontal.mean()),
                                  "min_speed_mps":float(horizontal.min()),
                                  "max_speed_mps":float(horizontal.max())})
        if case == "mission":
            def interp_var(tm, idx):return float(np.interp(tm,t,y[:,idx]))
            x6,x11=interp_var(6.,0),interp_var(11.,0)
            y18,y23=interp_var(18.,1),interp_var(23.,1)
            summary[case].update({"first_leg_distance_m":x11-x6,
                                  "first_leg_average_speed_mps":(x11-x6)/5.,
                                  "second_leg_distance_m":y23-y18,
                                  "final_yaw_degrees":float(np.rad2deg(y[-1,5])),
                                  "touchdown_vertical_speed_mps":interp_var(34.,8),
                                  "first_stop_horizontal_speed_mps":float(np.linalg.norm([interp_var(14.,6),interp_var(14.,7)])),
                                  "second_stop_horizontal_speed_mps":float(np.linalg.norm([interp_var(26.,6),interp_var(26.,7)])),
                                  "final_height_m":float(y[-1,2]),
                                  "min_z_26_37_m":float(y[t>=26,2].min()),
                                  "final_vertical_speed_mps":float(y[-1,8])})
    (OUT / "simulation_summary.json").write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))
    return summary


if __name__ == "__main__":
    datasets={"hover":simulate("hover",120),"circle":simulate("circle",60),
              "mission":simulate("mission",37)}
    create_plots(datasets)
    analyze(datasets)

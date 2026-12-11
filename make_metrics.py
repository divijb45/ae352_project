"""Build LaTeX macros directly from generated simulation results."""
import json
from pathlib import Path
p=Path(__file__).resolve().parent
s=json.loads((p/'figures/simulation_summary.json').read_text())
f={}
def val(key,n,fmt='.4f'): f[key]=format(n,fmt)
def sci(key,n):
    if n==0: f[key]='0';return
    a,b=f'{n:.2e}'.split('e');f[key]=r'\ensuremath{'+a+r'\times10^{'+str(int(b))+'}}'
val('COMz',-1000*s['com_m'][2],'.2f')
for k,n in zip(['Ixx','Iyy','Izz'],s['inertia_kg_m2']):val(k,n,'.6f')
val('KF',s['kf']*1e5,'.4f');val('KM',s['km']*1e7,'.4f')
for prefix,name in [('Hover','hover'),('HoverRec','hover_recovery'),('Circle','circle'),('CircleRec','circle_recovery'),('Mission','mission')]:
    d=s[name]
    for label,field,fmt in [('Energy','energy_Wh','.3f'),('RPM','max_rpm','.0f'),('Q','max_torque_Nm','.3f'),('A','max_motor_current_A','.2f')]:val(prefix+label,d[field],fmt)
sci('HoverErr',s['hover_recovery']['hold_max_position_error_m']);sci('CircleRad',s['circle_recovery']['hold_max_radius_error_m']);sci('CircleAlt',s['circle_recovery']['hold_max_alt_error_m']);val('CircleSpeed',s['circle_recovery']['hold_mean_speed_mps'],'.6f')
m=s['mission'];
for label,field,fmt in [('Spool','liftoff_spool_s','.3f'),('LegOne','leg1_distance_m','.5f'),('LegTwo','leg2_distance_m','.5f'),('SpeedOne','leg1_avg_speed_mps','.6f'),('SpeedTwo','leg2_avg_speed_mps','.6f'),('AltOne','leg1_alt_error_m','.5f'),('AltTwo','leg2_alt_error_m','.5f'),('CrossOne','leg1_cross_track_m','.6f'),('CrossTwo','leg2_cross_track_m','.6f'),('StopOne','first_stop_speed_mps','.5f'),('StopTwo','second_stop_speed_mps','.5f'),('YawAtLeg','yaw_at_second_leg_deg','.3f'),('ContactTime','touchdown_s','.3f'),('TouchdownV','touchdown_vz_mps','.6f'),('MaxDescent','max_descent_speed_mps','.6f')]:val(label,m[field],fmt)
sci('LandingError',m['landing_horizontal_error_m'])
val('Combined',s['nominal_combined_energy_Wh'],'.3f');val('CombinedRec',s['recovery_combined_energy_Wh'],'.3f');val('PackA',max(s[k]['max_pack_current_A'] for k in ['hover','hover_recovery','circle','circle_recovery','mission']),'.2f');val('DryMass',s['dry_mass_kg'],'.4f');val('PayloadMass',s['payload_kg'],'.4f');val('BallastThick',s['ballast_thickness_m']*1000,'.2f')
if 'refined_mission' in s:
    sci('EnergyDelta',abs(s['refined_mission']['energy_Wh']-m['energy_Wh']))
    sci('LegDelta',abs(s['refined_mission']['leg1_distance_m']-m['leg1_distance_m']))
    for suffix,factor in [('Low','0.5'),('High','1.5')]:
        d=s['rotor_inertia_sensitivity'][factor]
        val('SensEnergy'+suffix,d['energy_Wh'],'.3f')
        val('SensDescent'+suffix,d['max_descent_speed_mps'],'.5f')
        val('SensYaw'+suffix,d['yaw_at_second_leg_deg'],'.3f')
        val('SensPack'+suffix,d['max_pack_current_A'],'.2f')
(p/'metrics.tex').write_text('% Automatically generated; do not edit numeric results by hand.\n'+''.join(r'\newcommand{\%s}{%s}'%(k,v)+'\n' for k,v in f.items()))

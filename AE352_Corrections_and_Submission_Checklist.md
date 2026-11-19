# AE 352 Fall 2026 — Preliminary Report Technical Audit

Prepared for Divij Butte, Lead Engineer. Based on the six-page project assignment, the 17-page team draft, four supplied teammate-comment screenshots, and manufacturer specification pages checked on November 18–19, 2026. The accompanying corrected report and code are a **reference preliminary design**, not certified flight hardware.

## A. Priority corrections already made in the Overleaf draft

1. **Coordinate-frame contradiction.** One opening table says positive `y` is right; the main derivation says positive `y` is left. For a right-handed body frame with `x` forward and `z` up, use **`y` left** everywhere. This preserves the draft's roll and pitch mixing signs.
2. **Mixed Euler-angle symbols.** The draft initially labels roll as theta and pitch as phi, then reverses them. Use `φ` = roll, `θ` = pitch, `ψ` = yaw everywhere. Positive yaw is left/counterclockwise viewed from above.
3. **Frames' origins.** The inertial frame must not translate with the center of mass: its origin is fixed; the body frame moves with the center of mass. Both have parallel axes only at the chosen reference attitude.
4. **Euler rates versus body angular rates.** `p`, `q`, and `r` are body angular-velocity components; only at special attitudes do they equal `φ̇`, `θ̇`, `ψ̇`. The correct transformation is the yaw–pitch–roll (3-2-1) angular-rate matrix; the inverse is singular at `θ=±90°`. All dots now render correctly in LaTeX (Maya's comment).
5. **Rotation matrix and translation.** Keep `R = R_z(ψ) R_y(θ) R_x(φ)` mapping body vectors into the inertial frame. Use `m r̈ = -mg e₃ + R [0,0,T]ᵀ`. Reserve uppercase `T` exclusively for scalar total thrust, not a force vector or torque.
6. **Transport theorem.** For rotating body axes, `H=Iω` and `τ = (dH/dt)_B + ω × H`, giving `I ω̇ + ω × (Iω) = τ`. This explanation is essential (Maya's explicit comment), and the inertia tensor now appears as a properly formatted matrix.
7. **Diagonal inertia assumption.** `Ixx=Iyy` follows only if the center of mass and mass distribution are symmetric; `Izz` generally differs. A symmetric plan-view arm layout alone does not guarantee a symmetric electronics/payload placement.
8. **12 states versus 6 DOF.** The original list `[position, Euler angles, inertial velocity, body rates]` contains 12 first-order rigid-body states but only 6 mechanical degrees of freedom. To explicitly meet the torque-actuated requirement, the supplied prototype adds four rotor-speed states and an electrical-energy accumulator, totaling **17 states** while remaining 6-DOF.
9. **Rotor numbering and signs.** Defined unambiguously: 1 front-right, 2 rear-right, 3 rear-left, 4 front-left; 1/3 CCW and 2/4 CW (viewed from above). Then `τx=d(-F1-F2+F3+F4)`, `τy=d(-F1+F2+F3-F4)`, `τz≈k_m(-Ω1²+Ω2²-Ω3²+Ω4²)`. Corrected TikZ top-view diagram included (teammate's sketch request).
10. **Allocator typo and units.** The draft's `c=T(omega)/(d C_Tp)` must be **`c=τθ/(d k_f)`**. Define `a=T/k_f`, `b=τφ/(d k_f)`, `c=τθ/(d k_f)`, `e=τψ/k_m`. The four inverse equations themselves are mathematically correct for the adopted geometry; they are now derived from an explicit matrix. Rotor speed must be **capital Ω**, with `Ω_i²` in all equations (Maya's comment).
11. **Torque input missing from original 12-state model.** Four independently specified rotor speeds *alone* do not fully show how motor torque changes them. Add `J_r Ω̇_i = Q_{m,i} − k_m Ω_i²`. Since motor acceleration also reacts on the body, the exact transient yaw torque in this reduced model is `τz=−Σs_i Q_{m,i}`; the squared-speed form is its steady approximation. The prototype uses a bounded torque controller and carries both effects.
12. **Distinguish thrust and propeller torque coefficients.** `k_f` has dimensions N·s²/rad² (with radians treated as a formal angular unit) and `k_m` has N·m·s²/rad² when Ω is rad/s. Neither is a dimensionless propeller efficiency. Both need identification using thrust/RPM/torque data for the *exact* hardware.
13. **Gross mass is not itemized mass.** `2.0 kg` is the **design all-up mass** used in simulation; it cannot simultaneously be claimed as measured component mass. After correcting propeller masses, the listed components total **1.05564 kg**; remaining **0.94436 kg** is an unverified margin for payload, mounts, accessories, and contingencies, not guaranteed payload capability.
14. **Misstated propeller mass.** The draft uses `0.0884 kg` for four 9x6 props. APC lists **0.63 oz each**, which is approximately **0.07144 kg total**. Confirm the exact standard/pusher model and any hub-adapter mass. [APC 9x6E](https://www.apcprop.com/product/9x6e/) and [9x6EP](https://www.apcprop.com/product/9x6ep/).
15. **Incorrect procurement budget.** The nine prices shown in the draft add to **$341.77**, not **$425.26**. These are historical team-entered prices and must be re-quoted before a procurement decision.
16. **`kg` versus `kgf`.** The factor-of-two sizing rule is a **thrust-to-weight design margin**, not a universal law: for 2 kg all-up mass and four rotors, hover is 0.5 kgf/rotor, and roughly 1.0 kgf/rotor available thrust gives overall T/W≈2. Express force in newtons or explicitly in kilogram-force.
17. **Motor efficiency dimension.** 1000 gf at 224.96 W equals **4.45 gf/W**, which is thrust per electrical watt, *not* 0.00445 kgf/W of percent motor efficiency. Electrical-to-mechanical efficiency requires shaft power and is unavailable in the cited table. At the 2 kg hover point, the documented original-model test row is **500 gf, 5.9 A, 87.32 W** per motor. [SunnySky original X2216 880KV](https://sunnyskyusa.com/products/sunnysky-x2216-brushless-motors).
18. **Motor model revisions.** The draft cites an older X2216 whose table has no RPM column. The report's provisional `k_f` uses an APC9060 thrust–RPM point from **X2216 V3**, which is not proven identical to the older model. Do not present this coefficient as experimentally verified for the chosen motor. [X2216 V3](https://sunnyskyusa.com/products/sunnysky-x2216).
19. **Motor Kv interpretation.** **880 rpm/V** gives **13,024 rpm at nominal 14.8 V** as an approximate *unloaded* speed, not the actual maximum RPM at 1 kgf thrust. The fully charged 4S voltage is approximately 16.8 V, yielding a no-load estimate 14,784 rpm, tip speed ≈176.96 m/s, Mach≈0.516 at 343 m/s. APC's thin-electric 9-inch limit is **16,667 rpm**. Bench-test loaded RPM and use relevant air-temperature sound speed. [APC RPM limits](https://www.apcprop.com/technical-information/rpm-limits/).
20. **Rotor geometry formula.** With propeller radius 0.1143 m and a target tip gap `0.1r`, adjacent shaft spacing is `(2+0.1)r=0.2400 m`. For the X layout, diagonal wheelbase is `W=√2(2.1r)≈0.3395 m`, and boom radius `L=W/2≈0.1698 m`. The draft's text `W=2.1r×2` would be 0.480 m, not 0.340 m. At a 340 mm wheelbase, actual nominal prop-to-prop gap ≈**11.8 mm**, leaving limited manufacturing/deflection clearance.
21. **Physical mount incompatibility risk.** HiModel's X340 listing recommends 2204–2212 motors, 8045/9045/9443 props, and a 3S battery; the team's candidate is X2216, 9x6, and 4S. This does *not* prove the package is incompatible, but the claim that everything “fits perfectly” is unsupported. Check arm mounting pattern, hub adapter, battery clearance, frame stiffness, ESC placement, and prop/boom interference. [HiModel X340](https://www.himodel.com/multi_rotors/TRD_CNC_X340_High_Rigidity_Aluminum_Quadcopter_Frame_Kit.html).
22. **ESC and controller claims.** Hobbywing's referenced ESC is **30 A continuous, 40 A peak, 2–4S, 6 g, no BEC**. Matek H743-SLIM-V4 accepts **6–36 V**, has a 5V supply for receiver-class peripherals, but is listed **end-of-life**. Reconfirm stock and locate a supported substitute with matched software. [Hobbywing](https://www.hobbywing.com/en/index.php/products/xrotor-micro-blheli-s-30a-dshot600185.html), [Matek](https://www.mateksys.com/?portfolio=h743-slim-v4).
23. **Battery current and endurance.** 4000mAh 30C gives a *claimed* 120 A continuous upper rating; four motors at the specified 1000 gf operating point draw 60.8 A before auxiliary loads. Nominal energy is **59.2 Wh**, with **47.36 Wh** after an *assumed*, not manufacturer-guaranteed, 20% reserve. Use the power–thrust table to integrate energy over *every mission*, not one full-throttle data point. Model voltage sag, cell imbalance, and ESC losses for final submission.
24. **Realistic inertia needs CAD.** Provisional `(Ixx,Iyy,Izz)=(0.00854,0.00854,0.01575) kg·m²` treats the motor+prop assemblies as point masses 0.17 m from the CoM and the remaining 1.641 kg as a 0.14×0.14×0.07 m centered box. This is a mathematical placeholder; obtain CAD mass properties with actual frame, motor housings, battery location, and payload.
25. **No actual flight-test evidence was present.** The team draft includes a proposed “Test Code” section and placeholders for graphs but **no demonstrated integrated dynamics or battery draw**. The provided prototype performs the three numerical demonstrations; Andrew should reproduce or integrate them with the team's real implementation and put that repository on GitHub.
26. **Benchmark qualifications.** In the reference model: G1 holds 120 s (11.909 Wh), G2 lasts 60 s at mean 0.50004 m/s and max radius error 0.00010 m (5.955 Wh), and G3 runs 37 s and uses 3.680 Wh. G3 covers **4.978 m in each exact commanded 5 s leg** (mean 0.9956 m/s), then settles to 5.000 m during subsequent hover intervals. This is close but not mathematically exact average 1 m/s. The final touchdown condition is numerical, without ground-contact mechanics; a final version should add a contact model and tighten tracking or demonstrate instructor-accepted tolerances.
27. **Circle flight assumption.** The generated circle holds yaw near zero, with the drone tilting inward; this is physically allowed because the project specifies a circular CoM path, not a nose-tangent orientation. Ask the team/instructor if heading is expected to follow velocity; if so, change the yaw reference and rerun the control allocation.
28. **Aerodynamic assumptions and uncertainty.** Rigid mass, constant coefficients, no body drag, no ground effect, instantaneous application of *motor torque commands*, and power interpolation from steady motor tests are admissible preliminary simplifications. Rotor inertia, yaw reaction ratio, 80% usable battery, 8W auxiliary load, motor-torque saturation, and central-body dimensions **are not verified**. Explicitly label them as provisional and vary them in a sensitivity study.

## B. Status of teammate margin comments

| Teammate comment | Treatment |
| --- | --- |
| “Be mindful of the dots …” | Correct `\dot{\phi}`, `\dot{\theta}`, `\dot{\psi}`, `\dot{p}`, etc. in math mode. |
| “transport theorem is needed right” | Transport theorem stated before Euler rigid-body EOM and physically explained. |
| “this is supposed to be a matrix” | True LaTeX `bmatrix` for inertia and the rotation/allocation matrices. |
| “may need another sketch … explain this” | New, numbered rotor/spin/axis TikZ top-view diagram. |
| “this need to be reviewed fs” for the yaw allocation | Checked reaction signs against stated spin directions; retained steady formula and added the transient motor-torque correction. |
| “big omega - Ω” | Capital `\Omega_i` for rotor RPM; bold `\omega` for body angular velocity. |
| “create a test run cell … plot … see if performance requirements” | Independent reproducible Python simulation and four report-ready plots added. Software Lead must verify provenance and rerun them. |

## C. Compliance audit against the assignment

| Requirement | Current status | Required follow-up |
| --- | --- | --- |
| **ER1** six DOF, gravity, four rotor thrusts | Addressed in full model | Verify CAD inertias and physical CoM. |
| **ER2** state changes via motor torques -> rotor speeds | Reference simulator includes rotor torque balance | Verify the actual team's software uses motor torques as inputs. |
| **ER3** all goals with sufficient energy | Modeled energy margin (independent sum ≈21.55 Wh <47.36 Wh usable) | Recheck energy at real voltage/current plus transition and wind margin. |
| **ER4** real off-the-shelf mass/geometry/motors | Extensive itemized bill of materials | Confirm X2216/X340 compatibility, discontinued flight controller replacement, and physical packaging. |
| **G1** hover 1m/120s | Simulated | Add hover stability under perturbation for credibility. |
| **G2** R=2m, z=1m, v=.5m/s, >=60s | Simulated, quantitatively close | Reproduce in team code and check any yaw orientation expectation. |
| **G3** takeoff, two 5m legs, stop/yaw, very slow landing | Simulated with disclosed 0.44% leg-speed and no-contact limitations | Add contact model, refine path speed accuracy, verify intermediate stops. |
| **RR1** sections, page ranges, >6 pages | Report sections complete in 10 pages | Check section page ranges after final team changes; sign off actual contributions. |
| **RR2** 11pt, 1.0 spacing | Main LaTeX body explicitly 11pt, single space | Keep tables/captions readable; do not change document class to 10pt. |
| **RR3** equations/variables defined | Full formulas and nomenclature included | Confirm symbol spelling after merging teammates' edits. |
| **RR4** visualization | Four plots in preliminary report | Retain generated images in Overleaf ZIP and append more plots if requested. |
| **RR5** GitHub repository link | **Not yet fulfilled** | Create and insert a real accessible GitHub URL before submission. Do not leave a placeholder. |
| **RR6** preliminary due **Nov 21, 2026, 11:59pm CT** | PDF source prepared; not uploaded | Set team number, save as `Team XX Preliminary Report.pdf`, upload to Gradescope *and* listed Google Drive. |
| **RR7** three anonymous PDR reviews due **Dec 4, 2026, 11:59pm CT** | Separate later deliverables, **not completed** | Each review 1–3 pages, 2 strengths, 2 weaknesses, unmet goals/ER, improvement plan. Save with prescribed filename and upload to Gradescope and review Drive. |
| **RR8** final due **Dec 11, 2026, 11:59pm CT** | Future deliverable | Save as `Team XX Final Report.pdf`. |
| **RR9** report and work plan uploads by every member | **To coordinate** | Each member uploads per course instructions; group submissions accepted. |
| Course AI/SI policy | Syllabus not provided | Verify the syllabus policy and make any disclosure or provenance acknowledgement it requires. |

## D. Questions for team sign-off before pressing Submit

1. What is the **team number** and Henry's full surname?
2. Has Andrew's solver already been developed independently? Should the supplied reference simulation replace it, or serve as a validation baseline? Which of the plotted runs have Andrew and Maya checked?
3. Who wrote which code/model/results? **Do not credit a teammate with work they did not do.** Review and sign the contribution statements.
4. Is the drone designed to operate at **2.0 kg fully loaded** or near the **1.056 kg itemized unloaded mass**? Is the unused mass allocated to actual payload, safety margin, or unmodeled components?
5. Can the chosen SunnySky X2216 (not V3) and APC 9x6 standard/pusher props physically mount on the X340, with clearance and compatible hub adapters?
6. Is the \(\theta,\phi,\psi\) convention and left-positive inertial \(y\) consistent with what Andrew coded?
7. What is the accessible **GitHub URL**, and is the code in it exactly the version responsible for the plots?
8. What control and actuator constraints, current estimates, motor RPM measurements, battery voltage model, and landing tolerance will the team use for the final submission?

### Files in the Overleaf package

- `main.tex` — complete, compilable preliminary report source. Edit `\teamnumber` and the unresolved contribution/repository items.
- `figures/hover.png`, `circle.png`, `mission.png`, `energy.png` — actual numerical simulation plots.
- `figures/simulation_summary.json` — numerical values used in the report.
- `ae352_simulate.py` — reproducible 17-state prototype (SciPy, NumPy, Matplotlib).
- `AE352_Corrections_and_Submission_Checklist.md` — this audit.

The local PDF is a preview; recompile on Overleaf after updating team identification, contribution signoff, and source-code URL.

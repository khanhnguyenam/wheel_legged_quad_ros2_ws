# B2W integration audit — 2026-11-25

ROS 2 Humble, Gazebo Classic 11.10, Pinocchio 3.9.0. Runs used `ROS_DOMAIN_ID=72`, a separate Gazebo master, and `gui:=false`. The source project at `~/nnk_ws/quad_ros2_ws` was not modified.

## Results

| Check | Evidence | Assessment |
|---|---|---|
| Input timing | In an 8 s flat-world sample, `/joint_states`, `/odom`, contact bridge and `/wheel_kinematics` were 100 Hz; IMU was 200 Hz. Nearest input-to-kinematics timestamp differences were at most 5 ms for joints, 1 ms for IMU, 4 ms for odom, 5 ms for contact bridge. On the 5° world the contact maximum was 10 ms. | Pass against the current 20 ms input-skew limit. These nearest-message statistics are not a proof that each output used that nearest message. |
| FK, fixed stance | Wheel center from Pinocchio against Gazebo `/link_states`: median 0.04–0.05 mm, maximum 0.10–0.16 mm across four legs. `/link_states` has no header timestamp, so comparisons use the latest received pose. | Pass for the fixed stance. |
| FK, moving front-right leg | With target thigh 0.8→1.2 rad and calf −1.6→−2.0 rad, median FR center error 0.28 mm, maximum 1.55 mm during transition; under the larger fold, median 0.98 mm and maximum 3.68 mm during transition. | Good agreement within asynchronous sampling limits. |
| Jacobian, `Jdot*u`, mass and bias | `ctest` for `legged_interface` passed 7/7, including finite differences and independent RNEA for `M,h`. `legged_estimation` passed 30/30, including finite differences of OWCM/contact kinematics. | Mathematical/backend checks pass. `Jdot*u` has not been independently compared against a timestamped Gazebo acceleration trace. |
| Physical contact geometry | Against the nearest Gazebo mesh contact point, ideal endpoint E differed 44.6–45.4 mm and ideal disk point G differed 43.2–43.8 mm on flat terrain. A sample FR contact was about 42 mm laterally from G. | Fails as a physical point-contact calibration. The B2W foot collision mesh contacts at its lateral edge while E/G lie near the ideal wheel center plane. |
| Contact gate during leg fold | In the stronger flat-world fold (FR thigh target 1.9 rad, calf −2.6 rad), Gazebo contact sensor stayed true during the nominal lifted interval, while `confirmed_contact` was true for only about 1% of sampled observations. A smaller fold retained both contact indications. | Contact gate and mesh contact disagree in this configuration. Do not use `confirmed_contact` as validated physical ground truth for force reconstruction. |
| Flat terrain | All four wheels valid/confirmed and terrain estimated true during fixed stance. Fitted normal approximately `[-0.00013, 0.00025, 0.99999996]`. | Pass for a horizontal plane in the fixed stance. |
| Inclined terrain | Explicit SDF plane normal `[-0.0871557, 0, 0.9961947]` (5°); estimated normal `[-0.0876549, 0.0005864, 0.9961507]` after settling, approximately 0.044° apart. Gazebo contact point z changed with x as expected. | Pass for a settled stance. A subsequent large leg-fold run became dynamically unstable, so it does not validate moving operation on the incline. |
| Dynamics residual with Gazebo contact forces | A quasi-static diagnostic using 58 asynchronous snapshots produced median `||h−Sᵀτ−Jᵀf|| ≈ 8.8 kN`, with roughly 143 contact point entries and summed contact-force norms around 7.9 kN; model gravity/bias norm was around 809 N. It omitted measured generalized acceleration and does not establish each Gazebo wrench's frame/sign or independence. | Not validated. These values cannot be used to confirm `M,h` against Gazebo or to validate NCDM/contact-force reconstruction. |

`/wheel_contact_probabilities` is a binary bridge from Gazebo contact sensors, not an estimator's inferred probability. `/joint_states.effort` is the applied PD command from the simulation plugin, not independent torque telemetry. `/odom` and contact sensors are Gazebo ground truth; wheel kinematics and terrain are computed outputs.

## Changes made to enable the audit

- The B2W joint-hold plugin now accepts 16 finite position targets on `/b2w/joint_position_targets` in `FR, FL, RR, RL` order, with `hip, thigh, calf, foot` per leg. It retains its initial hold targets when no command is sent.
- The Gazebo launch accepts a `world` argument. `b2w_incline_5deg.world` uses an explicit inclined plane; applying a pose to an included `ground_plane` did not incline its collision geometry in the first attempted run.

## Before Stage 5

1. Calibrate the B2W wheel collision geometry and the E/G contact model or explicitly define a contact representation for the thick wheel. Recheck the 10 mm `maximum_plane_distance_m` gate over expected joint configurations.
2. Obtain time-aligned joint torque, generalized acceleration and contact wrench data with verified frame, sign, and point association. Re-run the full dynamic residual, including floating-base and actuated rows. The current Gazebo bumper data is not sufficient evidence.
3. For runtime validation of `Jdot*u`, record timestamped wheel-link velocity and acceleration and compare with the Pinocchio prediction under motion. Existing finite-difference unit tests remain valid mathematical checks.

Giai đoạn 5 has not been implemented or validated by this audit.

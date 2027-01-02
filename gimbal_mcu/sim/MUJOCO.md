# MuJoCo for the simulated gimbal: trial

Question: can MuJoCo 4.2.0 (Apache 2.0) replace our own rigid-body solver, which a review found wrong in five ways?
**Yes.** It is right in every case below, and fast enough.

The trial put MuJoCo behind the present `Gimbal_Plant` with the present parameters, and ran the real stabiliser on it
at 4 kHz. Our layer keeps the winding, the delays, the sensor errors and the base's motion.

| Case | Expected | Own solver | MuJoCo, 2 substeps |
|---|---|---|---|
| Yaw speed after pushing on the pitch stop at 0.4 rad roll | 0 | 3.57 rad/s after 0.1 s | 2e-8 rad/s after 1 s |
| Speed after the first tick of 1 V, against the exact solution | 0 % | +33 % (4 substeps), +133 % (1) | -0.002 % (2), -0.006 % (1) |
| Creep of two joints at 75 % of their friction | 0 | 13 urad in 1 s | 2.5 urad in 10 s |
| IMU delay of 16 ticks | 16 | 0 | 16 |
| Impossible inertias | refused | accepted | refused when the model is built |
| Energy of a free, lopsided gimbal over 1 s | constant | | 3e-5 drift |
| Gyro and accelerometer on a turning, accelerating base | formula | | within 1 and 2 counts |

Speed: `sweep_stabiliser 0 6`, 57 simulated seconds with the controller, best of six on one core of a busy i9-14900HX.

| | CPU time | Times real time |
|---|---|---|
| Own solver, 4 substeps | 0.65 s | 88 |
| MuJoCo, 1 substep | 0.51 s | 112 |
| MuJoCo, 2 substeps | 0.85 s | 67 |
| MuJoCo, 4 substeps | 1.44 s | 40 |

Tracking error and noise at rest are the same at 1, 2, 4, 8 and 16 substeps for stable loops.

Settings that matter:

* Stops and friction are soft in MuJoCo. Creep is proportional to `1 - impedance` and to the substep. `solimp` of 0.9999,
  the most that MuJoCo takes, gives the creep above.
* `solref` is two substeps, the stiffest it allows. Friction uses damping 1 and stops a joint in one substep. A stop
  with damping 1 throws the joint back at a quarter of its speed, so stops use 20.
* A joint passes its stop by up to one substep of travel before the stop acts.
* A `mocap` base has no speed in MuJoCo's equations. The base is a ball joint with a huge inertia instead, and is put
  on its path at every substep. Its linear acceleration is added to gravity.
* Back EMF is solved with the bodies: over a substep the exact solution of the winding depends on the joint's acceleration
  like an extra inertia, which goes into `dof_armature`.

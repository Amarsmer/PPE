# `control.py` and `path_generation.py` explained

This document covers the controller (`control.py`) and the trajectory generator
(`_custom_libraries/path_generation.py`): what they do, the physics behind them,
how the physics became code, and a glossary. To run the simulation, see
`LAUNCH_MANUAL.md`.

---

## 1. What the nodes do

`control.py` drives the BlueROV2 Heavy (8 thrusters). Every `dt` seconds
(default 0.05 s) it computes a force for each thruster.

`path_generation.py` answers the question "where should the sub be at time t?".

```
 path_generation.py  <--(service /path_request)-->  control_manager.py
                                                          |
 Gazebo --(/ppe/odom)--> control_manager.py               |  publishes /ppe/InCtrl
                                                          v  (state + 2 target poses)
 /ppe/start_task, /ppe/start_demo  ------------->     control.py
                                                          |  publishes /thruster_input
                                                          v  (8 forces in newtons)
                                              simulation_interface.py
                                                          v
                                                       Gazebo
```

| `control.py` interface | Type | Role |
|---|---|---|
| `/ppe/InCtrl` (in) | `InCtrl` | current state and target path |
| `/ppe/start_task` (in) | `Bool` | `true` starts, `false` pauses |
| `/ppe/start_demo` (service) | `Trigger` | starts or restarts the task |
| `/thruster_input` (out) | `Float32MultiArray` | 8 thruster forces |

---

## 2. The control idea

1. **Target:** get the desired position and orientation.
2. **Wrench:** decide the total push and twist `tau` on the whole vehicle,
   either from a PID (closed loop) or from a fixed timetable (open loop).
3. **Allocation:** split `tau` into 8 thruster forces with a matrix.

---

## 3. Frames and conventions

### One convention everywhere: ENU and FLU

The whole project uses the ROS convention (REP 103), the same as Gazebo:

| Frame | Axes | Used for |
|---|---|---|
| World: **ENU** | x East, y North, z Up | positions, orientations, trajectories |
| Body: **FLU** | x Forward, y Left, z Up | speeds, errors, forces, torques, matrix `B` |

The odometry and the path therefore reach the controller ready to use, with no
frame conversion.

Consequences:
- **+Z points up.** A depth of 0.4 m is `z = -0.4`, and diving needs a negative
  force in Z.
- **Positive yaw is counterclockwise** seen from above.

### Degrees of freedom

The names and symbols follow the marine (SNAME) notation. The positive
directions are those of FLU, so they differ from marine textbooks, which use a
z axis pointing down.

| Index | Name | Force/moment | Speed | Positive direction (FLU) |
|---|---|---|---|---|
| 0 | Surge | X | u | forward |
| 1 | Sway | Y | v | left |
| 2 | Heave | Z | w | up |
| 3 | Roll | K | p | right side goes down |
| 4 | Pitch | M | q | nose goes down |
| 5 | Yaw | N | r | nose goes left |

`kp`, `ki`, `kd`, `error`, `tau` and the matrix rows all use this order.

---

## 4. `path_generation.py`

A service node. `control_manager.py` sends a list of times, and the node returns
one pose per time. Everything here is in **ENU**.

Each trajectory function returns `(x, y, z, roll, pitch, yaw)`.
`single_pose` turns the angles into a quaternion with
`R.from_euler('ZYX', [yaw, pitch, roll])` (yaw first, then pitch, then roll).

| `trajectory` | Motion |
|---|---|
| `tank_demo` | 80 s sequence: dive, then full roll, pitch and yaw turns (below) |
| `station_keeping` | hold the origin, level, yaw 0 |
| `circle` | radius 4 m, 0.08 rad/s (0.32 m/s), z = -1, nose along the path |
| `straight_line` | 0.4 m/s in both x and y, z = 0, yaw 45 degrees |
| `sin` | x at 0.25 m/s, y swings between 0 and 6 m, z = -1, nose along the path |
| `spiral` | circle of radius 2 m at 0.25 rad/s, depth oscillating between 0.5 and 1.5 m |
| `kin_square` | square wave: 5 m legs at 0.45 m/s, z = 0, starts at (0, -2.5) |
| `location_inspection` | mission of about 150 s: seabed scan, sloping dive, one orbit around a location, then a straight climb to a point above the circle (below) |

An unknown name falls back to `tank_demo`. The parameter is read on every
request, so it can be changed while the simulation runs.

Both the node and `Sim_launch.py` default to `tank_demo`.

### The tank demo

| Time (s) | Target |
|---|---|
| 0 to 5 | dive from 0 to 0.40 m depth |
| 5 to 19 | full 360 degree roll |
| 22 to 58 | full 360 degree pitch |
| 61 to 75 | full 360 degree yaw |
| in between and after | level, at 0.40 m |

Pitch is by far the slowest: the vertical thrusters give at most about 16.5 N·m
in pitch, only a little more than the 13 N·m righting torque.

x and y stay at 0. Each move uses a **cosine ramp**:

```
s = 0.5 * (1 - cos(pi * fraction_of_phase))      # goes smoothly from 0 to 1
```

It starts and ends with zero speed, which avoids sudden jerks.

### The location inspection

The inspected location is a point in space at (9, 0, -4). Nothing is modelled there.
All distances are variables at the top of `location_inspection()`.

| Time (s) | Motion |
|---|---|
| 0 to 8 | dive straight down from the start point to 1 m, nose toward +X |
| 8 to 13.9 | move 1 m forward (to x = 1) |
| 13.9 to 54.4 | scan at 0.35 m/s: 5 m straight, left semicircle of radius 1 m, 5 m straight (ends at x = 3, y = 0, nose toward +Y); the turn right from +X to -Y happens during the first 6 s |
| 54.4 to 66.5 | sloping dive: 3 m forward and 3 m down (hypotenuse 4.24 m, 45 degrees), nose tilted down by the slope, turning toward the location during its first 6 s |
| 66.5 to 126.5 | one counterclockwise orbit of radius 3 m, 60 s |
| 126.5 to 141.6 | straight line at 0.35 m/s from the end of the orbit to the point 3 m above the circle centre; the nose tips down gradually and reaches 90 degrees on arrival |
| after 141.6 | holds there, nose down (pitch 90 degrees), until you stop the run |

During the scan the nose follows the path. During the dive, the pitch ramps up
over 4 s, stays at the slope angle, and ramps back to level over the last 4 s.
In the orbit the desired yaw turns at the same rate as the sub goes round, so
the nose always points at the location.
This needs sideways motion, hence holonomic mode with 6 DOF.

---

## 5. Control modes

Parameters read on every cycle, so they can be changed while running:

| Parameter | Default | Meaning |
|---|---|---|
| `dof_mode` | 6 | which DOFs are allocated: 3, 4 or 6 |
| `open_loop` | false | true: timed sequence, no feedback |
| `holonomic` | true | false: turn toward the target and drive forward |

Read only at startup:

| Parameter | Default | Meaning |
|---|---|---|
| `nb_thrusters` | 8 | only 8 is supported by the matrix |
| `dt` | 0.05 | control period (s) |
| `auto_start` | true | false: stay idle until triggered |

### `dof_mode`

| Value | Controlled | Thrusters | Notes |
|---|---|---|---|
| 3 | X, Y, N | 1-4 | no depth control, verticals off |
| 4 | Z, K, M, N | 1-8 | tank tests: X and Y force held at zero, no position control |
| 6 (default) | all | 1-8 | needed to follow a path in x, y and z |

In mode 4 the sub does not try to reach the target's x and y, so it can drift.
Following `circle`, `sin`, `spiral` and the others needs mode 6 (or 3 for flat
paths).

### Start and pause

- With `auto_start` true the controller starts when the first state arrives.
- While inactive it publishes zeros.
- `/ppe/start_demo` and `/ppe/start_task` reset the PID memory and the
  controller's own timer.
- They do **not** restart the path clock, which belongs to
  `control_manager.py`. In closed loop, triggering late joins the trajectory
  partway through.

### Open loop

`compute_open_loop_wrench` is a separate 30 s sequence with small tilts, not the
full turns of `tank_demo`. It ignores the path and applies fixed values, then
stops everything after 30 s (the buoyant sub then floats up):

| Time (s) | Z (N, up) | Torque (N·m) | Effect |
|---|---|---|---|
| 0 to 5 | -5.4 | none | dive to about 0.45 m |
| 5 to 8.5 | -3.2 | K = 6.7 | roll about 27 degrees, then self-rights |
| 10 to 13.5 | -3.2 | M = 6.7 | pitch about 25 degrees, then self-rights |
| 15 to 26.5 | -3.2 | N = 13 | about one yaw turn |
| other | -3.2 | none | hold |

A downward force of 3.2 N cancels the net buoyancy. Without position feedback the sub drifts (about
55 cm in simulation). All values here are tuned to the simulated model.

### Holonomic vs non-holonomic

- **Holonomic:** the position error is rotated into the body frame and the sub
  can move sideways.
- **Non-holonomic:** the sub never tries to move sideways, so it removes a side
  offset by steering (line-of-sight guidance). The surge error is the forward
  part of the position error, negative if the target is behind. The desired
  heading is the path heading plus a correction:

| Distance to target | Desired heading |
|---|---|
| under 0.3 m | path heading, leaning toward the path by `atan(side offset / 0.5 m)` |
| over 1 m | straight at the target |
| in between | a gradual blend of the two |

The lean is reduced when the target moves slower than 0.1 m/s, and is zero for a
fixed target. A sub that cannot move sideways therefore keeps a small side offset
when holding position. The correction is applied by rotating the target
orientation about the vertical axis, so roll and pitch control are unaffected.

---

## 6. Closed loop: physics to code

### 6.1 Position error

The world error `(dx, dy, dz)` in ENU is rotated into the body frame with the
sub's full orientation:

```
ex_body, ey_body, ez_body = rotation(q_state).inverse().apply([dx, dy, dz])
```

This stays correct at any attitude, including upside down during a flip.

### 6.2 Attitude error with quaternions

Euler angles break down near 90 degrees of pitch (gimbal lock), and the tank
demo does full turns. So the attitude error is a quaternion:

```
q_err = conjugate(q_state) * q_target          # rotation still to do, body frame
if q_err.w < 0: q_err = -q_err                 # take the short way round
e_roll, e_pitch, e_yaw = 2 * (q_err.x, q_err.y, q_err.z)
```

`2 * vector part` is close to the angle in radians for small errors. It is
`2*sin(angle/2)` in general. Quaternions here are ordered `(w, x, y, z)`; SciPy
wants `(x, y, z, w)`, hence the reordering in the code.

Because the short way is always taken, a 360 degree turn only works while the
sub stays less than 180 degrees behind the target.

In non-holonomic mode, `q_target` is first rotated about the vertical axis by the
steering correction of section 5.

### 6.3 The PID law

```
tau = kp * error + ki * integral(error) + kd * (desired speed - measured speed)
```

- **P** pulls toward the target, like a spring.
- **I** removes steady offsets (buoyancy, current). It is clipped to
  `integral_limit` (anti-windup).
- **D** damps. It uses `desired speed - measured speed` in the body frame, so
  the target's motion is fed forward. The error is not differentiated, because
  new states arrive less often than the control loop runs.

On top of the PID, `hydrostatic_compensation` adds the force and torque that
cancel the sub's net buoyancy (3.2 N) and self-righting torque
(`0.087 m * 153.8 N`, about 13 N·m at 90 degrees) at its current attitude. These
three numbers come from `bluerov2Heavy.xacro`. Update them if the model changes.

### 6.4 Gains

| | X | Y | Z | K | M | N |
|---|---|---|---|---|---|---|
| `kp` | 100 | 100 | 100 | 15 | 20 | 20 |
| `ki` | 10 | 10 | 10 | 2 | 3 | 3 |
| `kd` | 45 | 35 | 35 | 6 | 10 | 8 |
| `integral_limit` | 5 | 5 | 5 | 1 | 1 | 2 |

The position gains (X, Y, Z) were raised from 30 / 3 / 20-15-15. With the old values
the robot lagged the path by 15 to 45 cm on the location inspection, even though the
thrusters used under half of their power: the controller simply did not ask for more.
It needs about 25 N to move at 0.57 m/s (drag), and with `kp` = 30 N/m the error has
to grow to the point where `kp` times the error matches that force. Tripling `kp`
cut the mean error on the inspection from 17 cm to 4 cm.

---

## 7. Thruster allocation

### 7.1 The matrix

A thruster at position **r** pushing with direction **f** gives the force **f**
and the torque **r × f**. Eight such columns form the 6x8 matrix `B`:

```
tau = B @ u          u = the 8 thruster forces
```

In `control.py` the numbers are typed in by hand, then multiplied by the spin
signs, which flip thrusters 3, 4, 6 and 7:

```python
spin = np.diag([1, 1, -1, -1, 1, -1, -1, 1])
self.B = B @ spin
```

This matches the flipped joint axes in `thrusters_blueROV2Heavy.xacro`. The rows
are expressed in FLU, with torques taken about the robot's `base_link` origin.

### 7.2 Pseudo-inverse

`B` is not square, so `control.py` uses the Moore-Penrose pseudo-inverse, which
picks the smallest set of forces producing the wanted wrench. Two are computed once
at startup: one for 3 DOF and one for 6 DOF. Mode 4 uses the 6 DOF one with X
and Y set to zero.

### 7.3 Saturation

Each thruster is clipped to ±`thrust_limit` (35 N by default) on its own. When
one clips, the resulting push no longer points exactly where `tau` asked.
The demand before clipping is logged too, so the report can show by how much
each thruster exceeded the limit. To provoke saturation, lower `thrust_limit` or
raise `speed` (the path is played faster, so the thrusters work harder). By default the path slows down on its own when the robot cannot keep up (`adaptive_speed`, see the launch manual); set `adaptive_speed:=false` for strict timing when you want to see saturation.

---

## 8. Code map

### `control.py`

| Lines | What |
|---|---|
| 15-17 | `normalize_angle` |
| 25-52 | parameters (including `thrust_limit`) |
| 54-63 | subscribers, service, publishers (including `/ppe/control_log`), timer |
| 65-84 | matrix `B`, spin signs, pseudo-inverses |
| 86-120 | gains, limits, hydrostatic and steering values, state variables |
| 122-152 | time, start/pause callbacks, PID reset |
| 154-171 | `ctrl_callback`: current state and target |
| 173-193 | `compute_open_loop_wrench` |
| 195-257 | `compute_closed_loop_wrench`: errors and PID |
| 259-274 | `steering_correction`: non-holonomic guidance |
| 276-286 | `hydrostatic_compensation` |
| 288-321 | `allocate_thrusters`: pseudo-inverse and saturation |
| 323-333 | `publish_thrusters`: thrusters and report log |
| 335-369 | `move`: the main loop |
| 371-380 | `main` |

### `path_generation.py`

| Lines | What |
|---|---|
| 16-35 | parameters (including `speed`) and `/path_request` service |
| 37-98 | `station_keeping`, `circle`, `straight_line`, `sine_wave`, `spiral` |
| 100-132 | `tank_demo` |
| 134-160 | `kin_square` |
| 162-281 | `location_inspection` |
| 283-315 | `single_pose`: picks the trajectory, builds the pose |
| 317-330 | `generate_path`: service callback |
| 332-341 | `main` |

### `report_generator.py`

Builds the PDF report from the recorded data (section 10).

---|---|
| 15-28 | parameters and `/path_request` service |
| 30-91 | `station_keeping`, `circle`, `straight_line`, `sine_wave`, `spiral` |
| 93-125 | `tank_demo` |
| 127-153 | `kin_square` |
| 155-250 | `location_inspection` |
| 252-283 | `single_pose`: picks the trajectory, builds the pose |
| 285-297 | `generate_path`: service callback |
| 300-309 | `main` |

---

## 9. Glossary

**Allocation.** Turning a wanted wrench into individual thruster forces.

**Anti-windup.** Limiting the integral so it cannot grow without bound.

**Body frame / world frame.** Axes attached to the vehicle / fixed to the pool.

**Conjugate (quaternion).** The reverse rotation.

**Cosine ramp.** A smooth 0-to-1 transition with zero speed at both ends.

**DOF.** Degree of freedom: 3 translations and 3 rotations.

**ENU / FLU.** East-North-Up world frame and Forward-Left-Up body frame, the ROS
standard (REP 103).

**Feed-forward.** Using known values (desired speed, buoyancy) in the command
instead of waiting for an error.

**Gimbal lock.** Loss of one degree of freedom in Euler angles at 90 degrees of
pitch.

**Holonomic.** Able to move in any planar direction whatever the heading.

**Open loop / closed loop.** Without / with feedback from sensors.

**PID.** Proportional-Integral-Derivative feedback law.

**Pseudo-inverse (`pinv`).** Generalised inverse for non-square matrices.

**Quaternion.** Four numbers describing an orientation, without gimbal lock.

**Saturation.** A command hitting the actuator's limit.

**SNAME.** Society of Naval Architects and Marine Engineers, origin of the
X, Y, Z, K, M, N and u, v, w, p, q, r notation (used here with FLU signs).

**Station keeping.** Holding one position and orientation.

**TAM.** Thruster allocation matrix, `B`.

**tau.** The wrench `[X, Y, Z, K, M, N]`.

**Wrench.** Force and torque together.

---

## 10. PDF report

When the simulation stops (`Ctrl+C`), `control_manager.py` writes next to the
raw data (`data/<date>_..._data.npy`) a file `data/<date>_..._data_report.pdf`.
With `report_time:=<seconds>` it is also written at that simulation time, without
stopping anything. `report_language:=fr|en` picks the language.

The controller publishes its internals on `/ppe/control_log`: the wrench
`tau`, the 6 errors, the demand before saturation, the wrench actually
delivered (`B u`) and the limit. `control_manager.py` records them with the
state and the target. To rebuild a report from an old file:

```bash
python3 report_generator.py data/<run>_data.npy en
```

Axis labels in the report: `X0, Y0, Z0` (uppercase, subscript 0) are the fixed earth axes; `xb, yb, zb` (lowercase, subscript b) are the robot's own axes, which turn with it.

| Page | Content |
|---|---|
| 1 | summary: parameters, RMS errors, time saturated |
| 2 | desired and actual trajectory in 3D, top view, depth |
| 3 | speed over time and along the path; xb, yb, zb and the roll, pitch and yaw rates p, q, r (robot frame) |
| 4 | same speeds along the fixed earth axes X0, Y0, Z0, and the angular velocity about those axes (p0, q0, r0) |
| 5 | total thrust over time, along the path, and on the 3D path |
| 6 | thrust of each thruster over time, with the limit |
| 7 | effort per thruster, time saturated, thrust by position |
| 8 | saturation map (demand / limit) |
| 9 | error on the 6 axes (earth frame R0: X0, Y0, Z0 and the rotation about them) |
| 10 | wrench demanded and delivered, 6 axes (robot frame) |

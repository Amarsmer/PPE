# BlueROV2 Heavy simulation: launch manual

How to run the simulation. For how the code works, see `CONTROL_EXPLAINED.md`.

## Before you start

All scripts run **inside the `ros2_jazzy_dev` container**. From your computer,
open a shell in it with:

```bash
ros2_start
```

Each script can be pasted into that shell, or saved as a `.sh` file and run with
`bash name.sh`. Run **one simulation at a time**. Stop it with `Ctrl+C`.

---

## 1. Tank demo

An 80 s sequence: dive to 40 cm, then a full roll (5-19 s), a full pitch flip
(22-58 s) and a full yaw turn (61-75 s). It plays once, then holds.

### Closed loop, holding position (recommended)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=tank_demo dof_mode:=6
```

### Closed loop, 4 DOF (no position control)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=tank_demo dof_mode:=4
```

All turns complete, but in simulation the sub drifts about 1 m and rises close
to the surface at times.

### Open loop (30 s, no feedback)

A different, shorter sequence: dive, a roll tilt, a pitch tilt (about 25 degrees
each) and about one yaw turn. The thrusters then stop and the sub floats up.

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=tank_demo open_loop:=true
```

---

## 2. Location inspection

A mission of about 150 s: dive 1 m, move 1 m forward, turn right and scan 5 m straight, a 1 m
radius left semicircle and 5 m straight, then dive 3 m while moving 3 m forward (45 degrees)
with the nose tilted down along the slope, then circle the location (a point at
x = 9, y = 0, 4 m deep) once at a 3 m radius while facing it.
At the end of the lap the target moves in a straight line, at constant speed, to the point
3 m above the centre of the circle (nose tipping down gradually, reaching 90 degrees on arrival), and it holds there. The simulation does not stop by itself: end it
with `Ctrl+C` and the PDF report is written.
The distances are variables at the top of `location_inspection()` in
`path_generation.py`.
It needs the defaults `dof_mode:=6` and `holonomic:=true`.

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=location_inspection
```

---

## 3. Trajectories

All use 6 DOF and closed loop, which are the defaults.

### Station keeping

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=station_keeping
```

### Circle (radius 4 m, 1 m deep)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle
```

### Spiral

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=spiral
```

### Sine wave

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=sin
```

### Straight line

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=straight_line
```

### Square wave

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=kin_square
```

### Circle, horizontal thrusters only (3 DOF, no depth control)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle dof_mode:=3
```

### Circle, non-holonomic (turns toward the target, no sideways motion)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle holonomic:=false
```

---

## 4. Triggered start

The thrusters stay off until you send a start command.

**Terminal 1:**

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=tank_demo open_loop:=true auto_start:=false
```

**Terminal 2** (open it with `ros2_exec`), start:

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /ppe/start_demo std_srvs/srv/Trigger "{}"
```

Pause:

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic pub --once /ppe/start_task std_msgs/msg/Bool "{data: false}"
```

Start again (the sequence restarts from the beginning):

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic pub --once /ppe/start_task std_msgs/msg/Bool "{data: true}"
```

> This works as expected in **open loop**. In closed loop, the trajectory clock
> starts with the simulation, not with the trigger, so a late start joins the
> trajectory partway through.

---

## 5. Other options

### Headless (no Gazebo window, no RViz)

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle gui:=false rviz:=false
```

### Water current and starting pose

`current` is `x y z`. `spawn_pose` is `x y z roll pitch yaw`. The controller has
not been tested with a current.

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=station_keeping current:='0.2 0.0 0.0' spawn_pose:='1.0 1.0 -0.5 0.0 0.0 0.0'
```

### Name the recorded data

Each run is saved in its own folder inside `~/ros2_workspace/data/`, named `HH-MM-SS - Mon D` (for example `14-09-46 - Dec 11`). The folder holds the .npy data and the PDF report. `comment` is added to the file names.

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle comment:=my_test
```

### Change settings while running

In a second terminal:

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 param set /ppe/control dof_mode 4          # 3, 4 or 6
ros2 param set /ppe/control holonomic false
ros2 param set /path_generation trajectory spiral
```

---

## 6. If the simulation does not close

Run this inside the container to stop leftover processes:

```bash
#!/bin/bash
P="[r]os2 launch ppe_control|[g]z sim|[r]viz2|[p]pe_control/lib|[p]arameter_bridge|[r]obot_state_publisher|[p]ose_to_tf"
pkill -INT -f "$P"
sleep 5
pkill -KILL -f "$P"
```

---

## 7. Saturation test and PDF report

The report is written in the run's folder when you stop the simulation with `Ctrl+C`.
This run asks too much of the thrusters (path twice as fast, 12 N limit):

```bash
#!/bin/bash
cd ~/ros2_workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ppe_control Sim_launch.py trajectory:=circle speed:=0.64 thrust_limit:=12 report_time:=45
```

The limit can also be changed while it runs:
`ros2 param set /ppe/control thrust_limit 10.0`.

---

## 8. Launch arguments

| Argument | Default | Values |
|---|---|---|
| `trajectory` | `tank_demo` | `tank_demo`, `station_keeping`, `circle`, `spiral`, `sin`, `straight_line`, `kin_square`, `location_inspection` |
| `dof_mode` | `6` | `3` = X, Y, yaw; `4` = depth and rotations; `6` = everything |
| `open_loop` | `false` | `true` = timed sequence without feedback |
| `holonomic` | `true` | `false` = no sideways motion |
| `auto_start` | `true` | `false` = wait for a trigger |
| `gui` | `true` | `false` = no Gazebo window |
| `rviz` | `true` | `false` = no RViz window |
| `current` | `0.0 0.0 0.0` | water current |
| `spawn_pose` | all zeros | starting pose |
| `comment` | empty | suffix for the data file |
| `speed` | `0.0` | speed along the trajectory in m/s; `0` keeps the trajectory's own speed. Higher values make the thrusters work harder. Cruise speeds: circle 0.32, straight_line 0.57, sin 0.33, spiral 0.50, kin_square 0.45, location_inspection 0.35 (scan and dive). No effect on station_keeping and tank_demo, which do not travel |
| `adaptive_speed` | `true` | the path slows down (to 20% at worst) when the robot lags, turns or dives, or a thruster nears its limit, and speeds back up once it has caught up. `false` = strict timing |
| `thrust_limit` | `35.0` | saturation limit per thruster, in N; lower it to see saturation |
| `report` | `true` | `false` = save the `.npy` data only, no PDF report |
| `report_time` | `0` | also write the PDF report at this simulation time (s); `0` = only at `Ctrl+C` |
| `path_display_time` | `260` | seconds of the path drawn in RViz; must cover the whole trajectory |
| `report_language` | `fr` | language of the PDF report: `fr` or `en` |

> **RViz camera:** it follows the robot (orbit view centred on `ppe/base_link`).
> Drag to turn around it and scroll to zoom. To fix the view on the world again,
> set `Target Frame` to `<Fixed Frame>` in the Views panel.

> **Real robot:** these scripts are for the simulation only. The controller has
> not been tested on the real vehicle; check every thruster's direction first.

# Humanoid Bartender Robot — ROS 2

A ROS 2 workspace for a humanoid bartender robot: a torso with z-axis yaw rotation
carrying a custom 6-DOF right arm (7 DOF total), with a bar table in front of it.
Runs against real Dynamixel servos or fully in simulation.

All Cartesian coordinates (IK targets, trajectories, FK output) are in the fixed
`world` frame at the bottom of the torso. The arm's workspace is on the **-Y** side,
where the table sits (top surface at z=0.25, centred at y=-0.55).

Joint order everywhere: `torso_joint, joint1 .. joint6`.

## Packages

| Package | What it does |
|---|---|
| `arm_description` | Robot model (URDF: torso + arm + table) and RViz config |
| `arm_hardware` | `arm_driver` — the sole owner of the Dynamixel USB bus; `fake_driver` (no-hardware sim); `servo_monitor` |
| `arm_ik` | 7-DOF damped-least-squares IK (torso + arm) with elbow-configuration options; `coord_input` — type an x y z, the arm goes there |
| `arm_trajectory` | Cartesian trajectories (straight line or parabolic arc via `lift`), trapezoidal velocity execution; terminal (`traj_gen`) and GUI (`traj_gui`) planners |
| `arm_ghost` | Semi-transparent "ghost" robot overlaid in RViz showing **commanded** pose alongside the actual one — also used to preview trajectories without moving hardware |
| `recordings` | Kinesthetic teaching: torque off, hand-guide the arm, record `/joint_states`, replay later; Tk GUI + services |
| `recordings_interfaces` | Service definitions for `recordings` |
| `arm_teleop` | `joint_input` — type joint angles in the terminal; `angle_monitor` |
| `arm_feedback` | `fk_debug` — prints the FK end-effector position from live joint states |
| `arm_debug` | `servo_debug` — interactive terminal commander (torque / move / velocity / read) |
| `arm_bringup` | Launches everything at once |

## Node architecture

Everything flows one way through two topics — nobody but the driver touches USB:

```
commanders ─► /joint_commands ─► arm_driver ─► servos ─► /joint_states ─► RViz
(joint_input, coord_input,       (only USB      (encoder truth; also read by
 traj_exec, player, servo_debug)  owner)         recorder, traj_gen, ghost)
```

- `/joint_commands` = where you *want* the arm to go. Run only **one** commander at a time.
- `/joint_states` = where the arm *actually is* (encoders). RViz always shows reality.
- `arm_driver` also takes `/set_torque` (Bool) and `/set_velocity` (Float64, deg/s).
- No hardware? `fake_driver` echoes commands → states:
  `ros2 launch arm_bringup arm_full.launch.py use_fake:=true`.

### Ghost overlay

`arm_ghost` runs a second, frame-prefixed `robot_state_publisher` fed by
`/ghost/joint_commands` / `/joint_commands`, so RViz shows the commanded pose as a
transparent robot on top of the real one. The trajectory GUI uses it for previews: a
second (remapped) `traj_exec` streams plans to `/ghost/joint_commands` only, so you
watch the full trajectory at real speed before the hardware moves.

## How to run

```bash
cd ~/arm2_ws
colcon build
source install/setup.bash
```

Full bringup (driver + RViz + a commander):
```bash
ros2 launch arm_bringup arm_full.launch.py            # real hardware
ros2 launch arm_bringup arm_full.launch.py use_fake:=true   # simulation
```

Visualizer only, with or without the ghost overlay:
```bash
ros2 launch arm_ghost ghost_display.launch.py    # RViz + ghost overlay
ros2 launch arm_description display.launch.py    # RViz, plain
```

Trajectory planning (GUI, with ghost preview — check "Move REAL arm" to execute):
```bash
ros2 launch arm_trajectory trajectory_gui.launch.py
```

Record / replay hand-guided motions:
```bash
ros2 launch recordings recordings.launch.py
ros2 run recordings gui
```

## Hardware

Five Dynamixel servos (Protocol 2.0) on one USB bus:

| ID | Joint | Servo | Notes |
|---|---|---|---|
| 1 | joint1 | XH540-W270 | upper shoulder |
| 2 | joint2 | XH540-W270 | mid shoulder — neutral beyond one revolution |
| 3 | joint3 | MX-64AR | sign-inverted |
| 4 | joint4 | MX-64AR | elbow — mounted 180° from model zero, flip handled in driver |
| 5 | torso_joint | — | torso yaw through a 5:1 gear (calibration in progress) |

All servos run in Extended (multi-turn) Position mode, enforced by the driver at
startup — plain position mode confines goals to one revolution, which silently
walled off part of the workspace. `joint5`/`joint6` (wrist) are not yet actuated
and are published as 0.

## Dependencies

- ROS 2 Humble
- `numpy`, `xacro`
- `python3-tk` (the recordings and trajectory GUIs)
- `dynamixel-sdk` (only for real hardware — without it the driver runs dry-run)

> Note for WSL2/WSLg users: RViz is launched with `LIBGL_ALWAYS_SOFTWARE=1`
> (the d3d12 GL driver segfaults rviz2); hardware access uses `usbipd`.

# Humanoid Bartender Robot — ROS 2

A ROS 2 workspace for a humanoid bartender robot: a torso with z-axis yaw
rotation carrying a custom 6-DOF right arm (7 DOF total), plus a pan/tilt neck
and head, with a bar table in front of it. Runs against real Dynamixel servos
or fully in simulation.

All Cartesian coordinates (IK targets, trajectories, FK output) are in the fixed
`world` frame at the bottom of the torso. The robot **faces +X** (REP-103
forward), where the bar table sits (top surface at z=0.25, centred at x=0.55).
The arm's reach/workspace side is **-Y** — so the table is the visual "front"
rather than the arm's working side.

Joint order for commands: `torso_joint, joint1 .. joint6`. The driver also
publishes `neck_joint1, neck_joint2` in `/joint_states` (constant 0 — no servo),
because `robot_state_publisher` needs every joint by name or the head links get
no TF.

## Packages

| Package | What it does |
|---|---|
| `arm_description` | Robot model (URDF: torso + arm + neck/head + table) and RViz config |
| `arm_hardware` | `arm_driver` — the sole owner of the Dynamixel USB bus; `fake_driver` (no-hardware sim); `servo_monitor` |
| `arm_ik` | 7-DOF damped-least-squares IK (torso + arm) with elbow-configuration options; `coord_input` — type an x y z, the arm goes there; the shared minimum-jerk `Trajectory` |
| `traj2` | `approach_input` — top-down approach commander: goes to a midpoint above the target, then descends near-vertically onto it (good for setting a glass down). Reuses `arm_ik`'s solver and trajectory rather than forking them |
| `arm_trajectory` | Cartesian trajectories (straight line or parabolic arc via `lift`), trapezoidal velocity execution; terminal (`traj_gen`) and GUI (`traj_gui`) planners |
| `arm_ghost` | Semi-transparent "ghost" robot overlaid in RViz showing **commanded** pose alongside the actual one — also used to preview trajectories without moving hardware |
| `recordings` | Kinesthetic teaching: torque off, hand-guide the arm, record `/joint_states`, replay later; Tk GUI, services, and two plotters |
| `recordings_interfaces` | Service definitions for `recordings` |
| `arm_diagnostics` | Motion-gated episode capture (`episode_recorder`) of current/velocity/position, plus an overlay plotter (`episode_plot`) for comparing runs |
| `arm_teleop` | `joint_input` — type joint angles in the terminal; `angle_monitor` |
| `arm_feedback` | `fk_debug` — prints the FK end-effector position from live joint states |
| `arm_debug` | `servo_debug` — interactive terminal commander (torque / move / velocity / read) |
| `arm_bringup` | Launches everything at once |

## Node architecture

Everything flows one way through two topics — nobody but the driver touches USB:

```
commanders ─► /joint_commands ─► arm_driver ─► servos ─► /joint_states ─► RViz
(joint_input, coord_input,       (only USB      (servo truth; also read by
 approach_input, traj_exec,       owner)         recorder, traj_gen, ghost,
 player, servo_debug)                            episode_recorder)
```

- `/joint_commands` = where you *want* the arm to go. Run only **one** commander
  at a time.
- `/joint_states` = where the arm *actually is*. RViz always shows reality.
- `arm_driver` also takes `/set_torque` (Bool) and `/set_velocity` (Float64, deg/s).
- No hardware? `fake_driver` echoes commands → states:
  `ros2 launch arm_bringup arm_full.launch.py use_fake:=true`.

### What `/joint_states` carries

All three `JointState` fields are populated, converted into the joint frame
(sign-flipped for inverted servos, divided by the gear ratio):

| Field | Units | Notes |
|---|---|---|
| `position` | rad | |
| `velocity` | rad/s | |
| `effort` | **milliamps** | Servo current, **not** the newton-metres the message type nominally wants |

`effort` is deliberately raw current: converting to torque needs a per-model
torque constant nobody here has measured, and inventing one would make the
number look authoritative when it isn't. It is sign-flipped to match position
and velocity, but **not** scaled by gear ratio — so the torso's current maps to
roughly 5× as much joint torque as the same reading on a direct-drive joint.
The consumers that care (`arm_diagnostics` plots, collision detection) want
current anyway.

### Ghost overlay

`arm_ghost` runs a second, frame-prefixed `robot_state_publisher` fed by
`/ghost/joint_commands` / `/joint_commands`, so RViz shows the commanded pose as
a transparent robot on top of the real one. The trajectory GUI uses it for
previews: a second (remapped) `traj_exec` streams plans to
`/ghost/joint_commands` only, so you watch the full trajectory at real speed
before the hardware moves. With torque off, `traj2`'s replay (`r`) works the
same way — a dry run of a path before committing the real arm to it.

### Motion profile

Point-to-point moves (`coord_input`, `traj2`) use a **minimum-jerk quintic**
profile, `s(t) = 10t³ - 15t⁴ + 6t⁵`, rather than the cubic smoothstep this used
to use. Smoothstep starts with acceleration already at its peak, so every move
began and ended with a torque step into the servo — an audible clunk on start
and a shudder on arrival. The quintic has zero velocity *and* zero acceleration
at both endpoints, lowers peak acceleration slightly, and makes jerk finite.
It's also the standard model of human reaching (Flash & Hogan 1985).

Its one cost is 25% higher peak velocity, so `trajectory.min_duration()`
stretches a requested duration when it would push a joint past its speed
ceiling. Those ceilings (`JOINT_VEL_LIMITS`) are **conservative guesses, not
measured** — roughly half of each servo's no-load spec. Raise them once you've
measured real sustained speed under load.

## How to run

```bash
cd ~/arm2_ws
colcon build
source install/setup.bash
```

Full bringup — RViz + ghost, driver, `traj2` commander, record/playback + GUI,
and the debug console:
```bash
ros2 launch arm_bringup arm_full.launch.py            # real hardware
ros2 launch arm_bringup arm_full.launch.py use_fake:=true   # simulation
```

Arguments: `port:=/dev/ttyUSB0`, `save_dir:=~/arm_recordings`, `gui:=false`
(skip the Tk recordings panel).

> ⚠ **Three commanders are launched at once.** `traj2`, `player_node` and
> `servo_debug` all publish `/joint_commands`. Each is quiet unless you ask it
> to move, so leaving them running is safe — but don't start a move on two of
> them at once, or the setpoint streams will fight and the arm will jitter
> between them. `servo_debug`'s `read` / `torque` / `vel` go on separate topics
> and never conflict; its `move` / `home` do.
>
> ⚠ **Recording drops torque.** The GUI's Record button turns torque OFF so the
> arm can be hand-guided — support the arm before pressing it, it will go limp.
> Stop Rec turns it back on.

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

## Plotting and diagnostics

Three separate views, because "the plan" and "what happened" are different
questions:

```bash
ros2 run recordings plotter <move>      # the PLAN: recorded samples + the fitted
                                        # playback curve (same code player_node runs)
ros2 run recordings runplot <move>      # the OUTCOME: commanded vs actual position,
                                        # with servo current behind them
ros2 run arm_diagnostics episode_plot <episode> [<episode> ...]   # current vs motion,
                                        # several runs overlaid to show the spread
```

The GUI exposes the first two as **📈 Plot** and **📉 Output**.

**Run capture is opt-in.** `runplot` reads `<move>.run.json`, which
`player_node` only writes when playback is asked for with `capture: true` — the
GUI's **▶ Play+Log** button, versus the plain **▶ Play**. This default is
load-bearing, not timid: the capture adds a 100 Hz subscription to
`player_node`'s single-threaded executor, where its callbacks interleave with
the playback timer. The servos receive exactly the same bytes either way, but
the setpoints leave at less even intervals, and with profile acceleration
unlimited, uneven spacing is uneven commanded velocity — felt as jitter. Capture
when you want to look at a run, not always.

`arm_diagnostics` is separate from `recordings` on purpose: recordings' JSON is
a *playback* artifact that drives the hardware, and auto-saving diagnostics into
that schema would bury the GUI's move list and put debug data in the path of the
thing that moves the arm. Episodes are gated on the arm both **moving** and
**drawing current**, so hand-guided motion (torque off, ~0 mA however hard you
push) never opens an episode — that signature is exactly what a collision
detector looks for, so those frames would poison the data.

## Hardware

Five Dynamixel servos (Protocol 2.0) on one USB bus at **1 Mbps**:

| ID | Joint | Servo | Notes |
|---|---|---|---|
| 1 | joint1 | XH540-W270 | upper shoulder |
| 2 | joint2 | XH540-W270 | mid shoulder — neutral near a revolution boundary |
| 3 | joint3 | MX-64AR | sign-inverted |
| 4 | joint4 | MX-64AR | elbow — mounted 180° from model zero; neutral near a revolution boundary |
| 5 | torso_joint | — | torso yaw through a 5:1 gear (**calibration in progress**) |

`joint5`/`joint6` (wrist) and both neck joints have no servo and are published
as 0.

**Baud rate.** 57600 was the real feedback ceiling: a 5-servo read+write cycle
was ~30 ms of wire time, about 33 Hz, which is also what made `GroupSyncRead`
look flaky. At 1 Mbps the driver runs feedback at **100 Hz**, matching
`player_node`'s playback rate 1:1 so each setpoint lines up with a measurement
instead of falling between two. The servos' EEPROM (addr 8) and `arm_driver`'s
`baudrate` parameter must agree or nothing answers.

**Extended position mode.** All servos run in Extended (multi-turn) Position
mode, enforced by the driver at startup — plain position mode confines goals to
one revolution, and joint3's off-center neutral put that wall at +175°, silently
walling off part of the workspace. The geared torso needs it too: ±90° of torso
is ±1.25 servo revolutions.

**Revolution wrap.** Extended mode's multi-turn counter can come back a whole
revolution off after a power-cycle — the joint sits in exactly the same place
but every angle is 360° out. joint2 and joint4 have neutrals near a revolution
boundary and have both been bitten by it (joint2 has read both 6900 and 2804).
They're marked `rev_wrap`, and the driver re-bases their neutral against a live
encoder read at startup: a joint that can only travel ±90° is unambiguous, so
the true neutral is the one within half a revolution of what the encoder says.
Don't hand-edit those neutrals — they only have to be correct modulo a
revolution. joint1/joint3 swing the full ±180° and the geared torso legitimately
spans more than one rev, so neither can be disambiguated this way.

**Torso position gains.** The 5:1 reduction multiplies the servo's stiffness as
felt at the joint by 5 — one degree of joint error shows up as five degrees of
servo error. Stock gains that are well damped direct-drive become aggressive
through the gearbox, and with backlash the result is a limit cycle: drive across
the deadband, overshoot, reverse, repeat. That was the torso's jitter (and why
velocity mode looked smooth — no position loop to hunt with). The driver divides
P by the ratio and adds D, which is 0 by default on these servos. These are RAM
registers, so they revert on every power-cycle and are rewritten each startup.

**Current scaling.** The Present Current LSB differs per model (2.69 mA for the
XH540, 3.36 mA for the MX-64), picked from the model number at ping time. A
servo whose model isn't in `CURRENT_MA_PER_LSB` falls back to the default and
logs a warning — a wrong entry only changes the scale, so it will look
plausible. Verify against each model's e-Manual before trusting absolute values.

## Dependencies

- ROS 2 Humble
- `numpy`, `scipy`, `xacro`
- `python3-tk` (the recordings and trajectory GUIs)
- `python3-matplotlib` (the plotters; imported lazily, so a missing matplotlib
  costs you the plot buttons rather than the GUI)
- `dynamixel-sdk` (only for real hardware — without it the driver runs dry-run)

## WSL2 setup

RViz is launched with `LIBGL_ALWAYS_SOFTWARE=1` — the d3d12 GL driver segfaults
rviz2 under WSLg.

WSL2 can't see USB devices on its own, so the U2D2 has to be handed over from
Windows with [`usbipd-win`](https://github.com/dorssel/usbipd-win) before
`/dev/ttyUSB0` exists. Do these in an **Admin PowerShell** on Windows:

1. List devices, find the U2D2 / USB Serial:
   ```powershell
   usbipd list
   ```
   Look for something like *USB Serial Converter* / *FTDI* and note its BUSID
   (e.g. `2-4`).

2. Bind it (one-time per device, needs admin):
   ```powershell
   usbipd bind --busid 2-4
   ```

3. Attach it to WSL:
   ```powershell
   usbipd attach --wsl --busid 2-4
   ```

Then check it landed, in WSL:
```bash
ls -l /dev/ttyUSB0
```

Step 3 has to be repeated after every reboot, and after any unplug — the bind in
step 2 persists, the attach does not. If `arm_driver` reports the port is
missing, this is almost always why.

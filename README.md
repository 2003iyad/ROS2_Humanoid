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
| `traj2` | `approach_input` — top-down approach commander: goes to a midpoint above the target, then descends near-vertically onto it (good for setting a glass down). Reuses `arm_ik`'s solver and trajectory rather than forking them |
| `arm_ghost` | Semi-transparent "ghost" robot overlaid in RViz showing **commanded** pose alongside the actual one — also used to preview a path without moving hardware |
| `recordings` | Kinesthetic teaching: torque off, hand-guide the arm, record `/joint_states`, replay later; Tk GUI + services |
| `recordings_interfaces` | Service definitions for `recordings` |
| `arm_teleop` | `joint_input` — type joint angles in the terminal; `angle_monitor` |
| `arm_debug` | `servo_debug` — interactive terminal commander (torque / move / velocity / read) |
| `arm_bringup` | Launches everything at once: `arm_debug`, `arm_ghost`, `recordings` and `traj2` (plus the driver) |

## How to run

### 1. Attach the U2D2 to WSL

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

### 2. Build

```bash
cd ~/arm2_ws
colcon build
source install/setup.bash
```

### 3. Launch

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

### 4. Check the calibration

Before commanding anything, **compare the real arm against the model in RViz**.
RViz draws `/joint_states`, which is the servos' own encoder feedback, so the
two should agree: if the physical arm is straight down and the RViz arm is
straight down, that joint's neutral is right. Any joint where the digital arm
does not match the actual arm is mis-calibrated, and every coordinate you give
it afterwards will be off by that error.

Read the raw tick counts with `servo_monitor` at the 0° pose to fix one — it
imports the driver's calibration table, so the angle it prints is the angle
`/joint_states` will report.

### 5. Record and play back a move

The Tk panel that comes up with the bringup is the whole workflow — teach the
arm a motion by hand, then replay it.

**To record:**

1. Type a name for the move in the entry box at the top.
2. Click **● Record**. Torque drops so you can move the arm —
   **support it before you click, it will go limp.**
3. Move the arm through the motion you want.
4. Click **■ Stop Rec**. Torque comes back on and the move appears in the list.

**To play it back:** select the move in the list and click **▶ Play**. Torque is
switched on for you first, with a short grace period so the servos are holding
before the first setpoint arrives.

**Ignore ▶ Play+Log and 📉 Output for now** — those capture and draw a run for
diagnosing playback quality, and the capture makes the motion slightly less
smooth. Plain **▶ Play** is the clean path.

If playback is faster or harsher than you want, set **Max velocity** to around
`120` deg/s and click Set. That publishes to `/set_velocity`, capping how hard
the servos chase each setpoint. `0` means no limit.

## Node architecture

Everything flows one way through two topics — nobody but the driver touches USB:

```
commanders ─► /joint_commands ─► arm_driver ─► servos ─► /joint_states ─► RViz
(approach_input, player,         (only USB      (servo truth; also read by
 joint_input, servo_debug)        owner)         the recorder and the ghost)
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

### Ghost overlay

`arm_ghost` runs a second, frame-prefixed `robot_state_publisher` fed by
`/ghost/joint_commands` / `/joint_commands`, so RViz shows the commanded pose as
a transparent robot on top of the real one. With torque off, `traj2`'s replay
(`r`) drives only the ghost — a dry run of a path before committing the real arm
to it.

### Motion profile

Point-to-point moves use a **minimum-jerk quintic** profile,
`s(t) = 10t³ - 15t⁴ + 6t⁵`, rather than the cubic smoothstep this used to use.
Smoothstep starts with acceleration already at its peak, so every move began and
ended with a torque step into the servo — an audible clunk on start and a
shudder on arrival. The quintic has zero velocity *and* zero acceleration at
both endpoints, lowers peak acceleration slightly, and makes jerk finite. It's
also the standard model of human reaching (Flash & Hogan 1985).

Its one cost is 25% higher peak velocity, so `trajectory.min_duration()`
stretches a requested duration when it would push a joint past its speed
ceiling. Those ceilings (`JOINT_VEL_LIMITS`) are **conservative guesses, not
measured** — roughly half of each servo's no-load spec. Raise them once you've
measured real sustained speed under load.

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
- `python3-tk` (the recordings GUI)
- `python3-matplotlib` (the plotters; imported lazily, so a missing matplotlib
  costs you the plot buttons rather than the GUI)
- `dynamixel-sdk` (only for real hardware — without it the driver runs dry-run)

> Note for WSLg users: RViz is launched with `LIBGL_ALWAYS_SOFTWARE=1` — the
> d3d12 GL driver segfaults rviz2.

# Falcon → UR3e teleoperation with admittance control

A Novint Falcon haptic controller teleoperates a Universal Robots UR3e collaborative arm over
ROS 2 Jazzy (Ubuntu 24.04). It was built for a **peg-in-hole** task: guiding a gripper housing
(the "peg", 733 g) into a tapered socket. This is a mock-up of breeding-blanket handling in
tokamak remote maintenance, where an operator manipulates heavy components at a distance and the
robot has to comply with tight-tolerance contact.

The operator holds the Falcon grip like a joystick, feels the contact forces measured by the
robot's wrist force/torque sensor, and can hand the final insertion over to an **admittance
controller** that lets the taper guide the peg in.

**Features:**

- **Three teleoperation modes:** joystick (rate), position, and twist (joystick streamed as
  velocity to the UR, real robot and MuJoCo only).
- **Force feedback** from the UR3e's wrist force/torque sensor (real robot), from contact sensors
  (Gazebo) or from the simulated sensor (MuJoCo).
- **Admittance Insert:** a virtual mass-damper-spring that yields to contact forces, with
  parameters tuned on the real robot. UR force mode is available as an alternative. The theory
  behind it is in [docs/theory/](docs/theory/README.md).
- **Contact limit:** a latching force/torque safety stop, with a recovery mode that only allows
  motion away from the contact.
- **Data collection and analysis:** per-trial recording (bag + CSV + parameters + metadata),
  resampling to 500 Hz, plots, and an admittance-parameter fit from operator demonstrations.
- **MuJoCo simulation** of the peg and socket from the CAD. It can be run offline for
  experiments and videos, or live as a stand-in for the robot, driven by the unchanged teleop
  stack.
- **Desktop launcher** that asks for the target, mode, logging and force feedback in small
  dialogs.

**Current admittance setting:** D = 1000 Ns/m, M = 40 kg, K = 400 N/m sideways (Z: D 1000, M 60,
K 0). It was chosen from 13 real-robot trials; see [Admittance tuning results](#admittance-tuning-results).

---

## Contents

1. [Repository layout](#repository-layout)
2. [System overview](#system-overview)
3. [Hardware and robot setup](#hardware-and-robot-setup)
4. [Installation](#installation)
5. [Running](#running)
6. [Operating the Falcon](#operating-the-falcon)
7. [Control modes in detail](#control-modes-in-detail)
8. [Force feedback](#force-feedback)
9. [Admittance Insert](#admittance-insert)
10. [Safety](#safety)
11. [Parameter reference](#parameter-reference)
12. [ROS interfaces](#ros-interfaces)
13. [Logging](#logging)
14. [Data collection and analysis](#data-collection-and-analysis)
15. [Admittance tuning results](#admittance-tuning-results)
16. [MuJoCo simulation](#mujoco-simulation)
17. [Tests](#tests)
18. [Troubleshooting](#troubleshooting)
19. [Known limitations](#known-limitations)
20. [Licences](#licences)

---

## Repository layout

The repository root is a ROS 2 workspace (`colcon build` from the root). Only the parts below are
tracked; the UR driver is fetched with `vcs` (see `ur3e.repos`), and `build/`, `install/`, `log/`
are ignored.

```
.
├── README.md                     this file
├── ur3e.repos                    UR ROS 2 driver at the pinned version (vcs import src < ur3e.repos)
├── patches/
│   └── ur_driver_twist_timeout.patch   twist_controller: zero velocity if commands stop for 0.1 s
├── cad/                          peg and socket STLs (mm)
├── docs/
│   ├── data-collection-changes.md      spec for the data-collection features
│   ├── admittance-tuning/              real-robot tuning session: write-up, figures, per-trial CSV
│   └── theory/                         Typst document: the theory behind the system (admittance control, ...)
├── src/falcon_ros2/              the ROS 2 package
│   ├── CMakeLists.txt, package.xml
│   ├── src/falcon_node.cpp       Falcon driver node (C++, libnifalcon)
│   ├── scripts/
│   │   ├── falcon_ur_teleop.py   the teleop bridge (all modes, force feedback, Insert, limit, log)
│   │   ├── admittance_insert.py  admittance controller (RK4), shared with the MuJoCo simulation
│   │   ├── contact_limit.py      contact force/torque limit logic (pure Python, unit-tested)
│   │   ├── record_trial.sh       record one data-collection trial
│   │   ├── analyze_trial.py      resample a trial to 500 Hz + force plots
│   │   ├── fit_admittance.py     fit M, D, K to operator demonstrations
│   │   ├── launch_falcon_teleop.sh   desktop launcher (zenity dialogs)
│   │   ├── move_to_ready.py      moves a simulated arm out of its singular start pose (sim only)
│   │   └── position_hold_demo.py Falcon-only test: holds the grip in place with a spring
│   ├── launch/
│   │   ├── ur_real_teleop.launch.py     real UR3e
│   │   ├── ur_mujoco_teleop.launch.py   live MuJoCo peg-in-hole
│   │   ├── ur_sim_teleop.launch.py      RViz, mock hardware
│   │   └── ur_gz_teleop.launch.py       Gazebo with obstacles
│   ├── config/data_collection.yaml      parameter preset for data collection
│   ├── worlds/obstacles.sdf      Gazebo world with contact-sensing obstacles
│   ├── udev/99-novint-falcon.rules      USB access to the Falcon
│   ├── falcon-teleop.desktop     desktop shortcut for the launcher
│   └── test/test_contact_limit.py       unit tests (pytest)
└── mujoco/
    ├── requirements.txt          Python packages for the simulation venv
    ├── peg_in_hole/              simulation: sim.py (offline), sim_ros.py (live), mesh tools, meshes
    └── third_party/ur3e/         UR3e MuJoCo model (Universal Robots, BSD-3)
```

---

## System overview

```mermaid
flowchart LR
    subgraph Operator
        F[Novint Falcon<br/>grip + 4 buttons]
    end
    subgraph PC["Linux PC (ROS 2 Jazzy)"]
        FN[falcon_node<br/>C++, ~1 kHz haptic loop]
        B[falcon_ur_teleop.py<br/>teleop bridge]
        A[admittance_insert.py]
        CL[contact_limit.py]
        D[ur_robot_driver<br/>+ controllers]
        MG[MoveIt move_group<br/>/compute_ik]
    end
    subgraph Robot
        UR[UR3e controller<br/>External Control program]
        FT[wrist F/T sensor]
    end
    F <-- USB --> FN
    FN -- falcon/position, falcon/buttons --> B
    B -- falcon/force --> FN
    B --- A
    B --- CL
    B -- "twist (100 Hz)" --> D
    B -- "IK + trajectory goals (rate/position)" --> MG
    D <-- "Ethernet (RTDE / reverse interface)" --> UR
    FT --> D
    D -- "wrench, joint_states, TF" --> B
```

- **`falcon_node`** talks to the Falcon over USB (libnifalcon). It publishes the grip position
  and buttons, and renders the force the bridge sends. It also adds local haptic effects inside
  its ~1 kHz loop (friction, damping, an optional gravity offset).
- **`falcon_ur_teleop.py`** (the bridge) turns grip motion into robot commands and turns contact
  forces into Falcon forces. It also runs the admittance Insert, the contact limit and the CSV log.
  - In **twist mode** it streams a velocity at 100 Hz to the UR driver's `twist_controller`
    (`speedl` on the robot).
  - In **rate/position modes** it computes IK through MoveIt and sends short trajectory goals
    to `scaled_joint_trajectory_controller`.
  - The force loop runs at 200 Hz.
- **`ur_robot_driver`** (Universal Robots' ROS 2 driver, patched) connects to the External Control
  program on the robot. It provides the controllers, the wrist wrench
  (`/force_torque_sensor_broadcaster/wrench`), joint states and TF.

---

## Hardware and robot setup

| Item | Notes |
|---|---|
| Robot | UR3e (e-Series), PolyScope 5 with the **External Control** URCap installed |
| Haptic device | Novint Falcon with the 4-button grip, USB (VID:PID 0403:cb48) |
| PC | Ubuntu 24.04, ROS 2 Jazzy; developed in a VM (i5-10210U), wired Ethernet to the robot |
| Peg | gripper housing, 733 g, held on the tool flange |
| Socket | tapered blanket-segment socket (`cad/BLANKET_SEGM_OUTBOARD_MIDDLE_GRIPPER_v2.STL`) |

**On the pendant, before teleoperating:**

1. **Network:** give the robot and the PC addresses on the same subnet. In the External Control
   URCap, set the host IP to the PC's address.
2. **TCP:** put the tool centre point at the **peg tip**. Z = the distance from the flange to the
   tip (≥ 225.7 mm for the gripper housing used here). Twist mode, force mode and the analysis
   all assume the TCP is at the point of contact. A wrong TCP makes the arm trip the contact
   limit as soon as the peg touches the socket.
3. **Payload:** 0.733 kg, with the centre of gravity about 77 mm below the top face of the
   housing (along tool Z). A wrong payload shows up as a force offset in the wrist sensor.
4. **Speed slider:** start at 10–20 %. All modes respect it (twist mode scales by it; rate and
   position modes limit how far the command can lead the arm).
5. **Pose:** jog the arm to an open pose with the elbow bent (away from singularities) and the
   peg above the socket.
6. Start the launch file (below), then press **Play** on the External Control program and wait
   for `Robot connected to reverse interface` in the terminal.

---

## Installation

```bash
git clone git@github.com:Benjamin-Hedeby/falcon-ur3e-teleop.git ~/ur3e_ws && cd ~/ur3e_ws

# Tools and ROS dependencies
sudo apt install ros-jazzy-desktop python3-vcstool python3-colcon-common-extensions python3-rosdep \
    cmake build-essential git libusb-1.0-0-dev libboost-all-dev zenity

# UR driver (from source, pinned version, with the twist-timeout patch)
vcs import src < ur3e.repos
git -C src/Universal_Robots_ROS2_Driver apply ../../patches/ur_driver_twist_timeout.patch
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y

# libnifalcon (Falcon driver library), upstream commit f7c727a, unmodified
git clone https://github.com/libnifalcon/libnifalcon /tmp/libnifalcon
git -C /tmp/libnifalcon checkout f7c727aa24403ea10dc1507d7d396eeb7d55564a
cmake -S /tmp/libnifalcon -B /tmp/libnifalcon/build -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5
make -C /tmp/libnifalcon/build -j"$(nproc)" && sudo make -C /tmp/libnifalcon/build install && sudo ldconfig

# USB access to the Falcon, then replug it
sudo cp src/falcon_ros2/udev/99-novint-falcon.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules

# Build
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

- **Without root access,** libnifalcon can be installed to `~/.local`
  (`-DCMAKE_INSTALL_PREFIX=$HOME/.local`); `falcon_ros2`'s CMake looks there too.
- **Gazebo** (optional): `sudo apt install ros-jazzy-ur-simulation-gz`.
- **MuJoCo** (optional, separate Python environment):
  `python3 -m venv mujoco/.venv && mujoco/.venv/bin/pip install -r mujoco/requirements.txt`.

**Why the driver patch:** upstream `twist_controller` re-stamps only commands that arrive with a
zero timestamp, so a sender with a clock offset, or one that dies, could keep the robot moving.
The patch stamps every command on arrival, so the controller commands zero velocity 0.1 s after
the last command. The bridge relies on this as a safety net in twist mode.

**ROS environment:** the launcher uses `ROS_DOMAIN_ID=67` and `rmw_fastrtps_cpp`. Put the same in
`~/.bashrc` so that `ros2 param set ...` from another terminal reaches the nodes:

```bash
echo 'source /opt/ros/jazzy/setup.bash; source ~/ur3e_ws/install/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_fastrtps_cpp' >> ~/.bashrc
```

---

## Running

### Desktop launcher

`src/falcon_ros2/scripts/launch_falcon_teleop.sh` asks, in small dialogs:

1. **Target:** Real UR3e, RViz simulation, Gazebo simulation, or MuJoCo peg-in-hole.
2. **Control mode:** Rate (joystick), Position, or Twist + Insert (real robot and MuJoCo only).
3. **Logging:** whether to write the force-feedback CSV (to `~/ff_logs`).
4. **Force feedback:** on or off (real robot and MuJoCo).
5. **Robot IP** (real robot). If `~/ur3e_calibration.yaml` exists, it is passed as the kinematics
   calibration.

Choices are remembered in `~/.config/falcon_teleop.conf`. The launcher refuses to start a second
session while one is running. To install the shortcut, copy `src/falcon_ros2/falcon-teleop.desktop`
to `~/Desktop`, fix the path in its `Exec=` line, and allow launching it (right-click →
*Allow Launching*).

### Launch files

| Launch file | Target | Arguments (default) |
|---|---|---|
| `ur_real_teleop.launch.py` | real UR3e: driver + RViz, MoveIt, falcon_node, bridge | `robot_ip` (required), `kinematics_params_file`, `mode` (`rate`), `force_feedback` (`true`), `log_file` (`''`), `use_falcon` (`true`), `ur_type` (`ur3e`) |
| `ur_mujoco_teleop.launch.py` | live MuJoCo peg-in-hole (twist mode) | `mujoco_dir` (`~/ur3e_ws/mujoco`), `offset_x` (`0.010`), `offset_y` (`0.006`): hole offset from the start (m), `viewer` (`true`), `force_feedback`, `log_file`, `use_falcon` |
| `ur_sim_teleop.launch.py` | mock hardware in RViz | `mode`, `log_file`, `use_falcon`, `ur_type` |
| `ur_gz_teleop.launch.py` | Gazebo with contact-sensing obstacles | `mode`, `log_file`, `gazebo_gui` (`true`), `use_falcon`, `ur_type` |

```bash
ros2 launch falcon_ros2 ur_real_teleop.launch.py robot_ip:=<IP> mode:=twist   # real UR3e, twist + Insert
ros2 launch falcon_ros2 ur_mujoco_teleop.launch.py                           # MuJoCo peg-in-hole
ros2 launch falcon_ros2 ur_sim_teleop.launch.py                              # RViz, mock hardware
ros2 launch falcon_ros2 ur_gz_teleop.launch.py                               # Gazebo
```

`use_falcon:=false` skips `falcon_node`, for example to run it in its own terminal
(`ros2 run falcon_ros2 falcon_node`). The simulation launch files run `move_to_ready.py` first;
the real-robot launch does not.

---

## Operating the Falcon

1. **Home the Falcon** when its LED is red: pull the grip all the way out, then push it in. The
   LED turns green.
2. **Clutch:** hold any grip button to engage; release to stop. The robot stops where it is,
   and in twist mode the commanded velocity drops to zero. In twist mode the minus button is not
   a clutch button.
3. **Boost:** hold the **plus** button (button 0) for larger and faster movements.
4. **Insert:** in twist mode, tap the **minus** button (button 3) to toggle the Insert on or off.
   Tap it with the clutch released and the peg out of contact, because the force zero is taken
   at that moment.
5. **After a contact-limit trip:** release the clutch and press it again (see [Safety](#safety)).

The Insert stays on until you tap minus again. It also stays on through the end of a recording
and while you lift the peg out, so turn it off when the peg is seated.

---

## Control modes in detail

### Rate (joystick), `mode:=rate`

- The grip position when the clutch is pressed becomes the stick's centre. The further the grip
  is pushed from it, the faster the tool moves that way.
- **Dead zone** 5 mm. **Full speed** at 40 mm of deflection, with a speed curve exponent of 2
  for finer control near the centre.
- **Maximum speed** 0.08 m/s, or 0.2 m/s boosted (`rate_max_speed`, `rate_boost_max_speed`).
- A **centring spring** (`rate_spring`, default 50 N/m) pulls the grip back to centre while the
  clutch is held.
- **How it commands the arm:** MoveIt `/compute_ik`, seeded with the current joint state, then a
  short `FollowJointTrajectory` goal to `scaled_joint_trajectory_controller`; each goal preempts
  the previous one.
- **Guards:**
  - IK solutions that jump more than 0.3 rad on any joint are rejected (solver branch flips).
  - The command may lead the actual tool by at most `max_lead` (5 cm), so a slow speed slider
    can't make the target run away.
  - The commanded tool speed is capped at `max_tcp_speed`.
- falcon_node's position-mode drag (`speed_damping`, clutch friction) is switched off in this mode.

### Position, `mode:=position`

- The tool moves from where it was when the clutch was pressed, following the scaled grip
  displacement: 2.5 m of robot motion per m of grip motion (7.5 boosted).
- The offset is limited to a 0.15 m radius (0.35 m boosted).
- IK and trajectory goals work as in rate mode.

### Twist, `mode:=twist` (real robot and MuJoCo)

- The joystick works as in rate mode, but the velocity is streamed at 100 Hz to
  `/twist_controller/twist` (frame `base`), which runs `speedl` on the robot.
- There is no IK, so the response is smoother and lower-latency.
- The bridge switches the controllers itself: it activates `twist_controller` and
  `force_mode_controller` and deactivates the trajectory and forward controllers.
- The velocity is scaled by the pendant speed slider.
- If commands stop for 0.1 s, the patched `twist_controller` commands zero.
- Orientation is held fixed in all modes.
- This is the mode used for the peg-in-hole task and the only one with the Insert.

---

## Force feedback

| Source | How |
|---|---|
| **Real robot** | wrist F/T sensor (`/force_torque_sensor_broadcaster/wrench`), zeroed when the clutch is pressed, rotated into `base_link`, low-pass filtered (`ft_filter_hz`), deadband `ft_deadband`, scaled by `ft_gain`, capped at `ff_max_force` |
| **Gazebo** | while an obstacle's contact sensor reports contact, the gap between the commanded and actual tool is rendered as a spring (250 N/m in hand space) |
| **MuJoCo** | the simulated wrist sensor, same path as the real robot |
| **All modes** | the joystick centring spring (rate/twist) is added on top |

- `force_feedback:=false`, or `ros2 param set /falcon_ur_teleop force_feedback false`, turns
  contact feedback off; the centring spring stays.
- `ft_sign` flips the direction if the Falcon pushes the wrong way.
- falcon_node clamps the total to its own `max_force` (the Falcon peaks at about 9 N), so raise
  both `ff_max_force` and `/falcon_node max_force` together.

**Recommended for contact work** (from the tuning session):
- `ft_gain 0.4`: the operator yields to contact about twice as fast as at the default 0.2, and
  the feedback stays below a 7 N cap.
- `rate_spring 20`: at the default 50 N/m the centring spring alone pushes about 3 N into the
  hand at full deflection, which masks the contact force.

Both are in the data-collection preset.

---

## Admittance Insert

In twist mode, tapping minus starts the Insert. The zeroed wrist force drives a virtual
mass-damper-spring, separately per translation axis (X, Y, Z in `base_link`):

```
M·a + D·v + K·x = F_contact          (integrated with RK4 every twist tick, 100 Hz)
twist = v_falcon + v_admittance
```

**What the parameters do:**
- **D (damping):** the steady yielding speed is F / D. At D = 1000 Ns/m that's 1 mm/s per newton.
- **K (stiffness):** pulls the tool back towards where the Insert started; steady offset = F / K.
  Z has K = 0, so the operator's push drives the insertion. Pressing on a hard stop at Falcon
  speed v settles at a force F = D_z · v.
- **M (virtual mass):** sets the response time M / D. 40 ms sideways keeps the reaction quick.
- **Input conditioning:** the force is low-pass filtered (`adm_filter_hz` 10 Hz), and forces
  below `adm_deadband` (1 N) are ignored, so sensor noise doesn't make the tool drift.
- **Stops:** the Insert ends if the admittance motion exceeds `adm_max_displacement` (30 mm) or
  `adm_max_speed` (50 mm/s).
- Orientation stays fixed (translation-only).

**Defaults** (live parameters `adm_mass`, `adm_damping`, `adm_stiffness`, each `[x, y, z]`):

| | X | Y | Z |
|---|---|---|---|
| M (kg) | 40 | 40 | 60 |
| D (Ns/m) | 1000 | 1000 | 1000 |
| K (N/m) | 400 | 400 | 0 |

```bash
ros2 param set /falcon_ur_teleop adm_damping "[1000.0, 1000.0, 1000.0]"
```

**UR force mode alternative** (`insert_method:=force_mode`): UR force mode makes the
`insert_axes` (default `x,y,rz`, in the TCP frame at that moment) compliant with a 0 N target,
and the Falcon drives only Z. Tuning parameters: `insert_speed_limit` (0.02 m/s),
`insert_rot_speed_limit` (0.1 rad/s), `insert_damping` (0.1) and `insert_gain_scaling` (0.5;
above 1 is unstable). The TCP must be at the peg tip. This mode is not simulated in MuJoCo.

---

## Safety

**Contact limit** (all modes, `contact_limit.py`):

- **The check:** the contact wrench (wrist sensor minus a zero, low-passed at 50 Hz) is checked
  at 200 Hz against `contact_force_limit` (default 20 N) and `contact_torque_limit` (2 Nm).
  Setting either to 0 disables it.
- **The zero** is taken once, by `~/zero_contact_limit` (which `record_trial.sh` calls at the
  start of a trial) or else at the first clutch press. It is **not** retaken on later presses,
  so a force left over from a contact still counts.
- **On a trip:** the arm stops (trajectory goal cancelled, or zero twist). It optionally backs off
  `contact_backoff` metres along the contact force. The Falcon is then ignored until the clutch
  is released and pressed again.
- **Recovery:** if the contact is still over the limit when the clutch is pressed again, only
  motion *away* from the contact is allowed. Normal control returns automatically once the force
  drops below the limit.
- **Reporting:** the state is published on `~/limit_tripped` and logged in the CSV
  (`limit_tripped`, `limit_recovering`).
- **The torque limit is often the one that trips.** The peg is long, so a moderate sideways force
  at the tip gives a large torque at the wrist. Seating the peg firmly reaches 2 Nm.

**Other safety layers:**
- The clutch is a dead-man: release it and the arm stops.
- The patched twist timeout stops the arm 0.1 s after commands stop (bridge crash, frozen PC).
- The admittance Insert has displacement and speed stops.
- All motion is scaled by the pendant speed slider, and the pendant e-stop and protective stop
  always apply.

**Never use** `ur_sim_teleop`, `ur_gz_teleop` or `move_to_ready.py` with the real robot: they move
the arm to a fixed pose without collision checks. On the real robot, start with the speed slider
at 10–20 %, the TCP at the peg tip and the payload set.

---

## Parameter reference

### Bridge, `/falcon_ur_teleop`

All are live (`ros2 param set /falcon_ur_teleop <name> <value>`) unless marked as start-up only.

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `mode` | `rate` | | `rate`, `position` or `twist` (start-up only) |
| **Motion** | | | |
| `rate_max_speed` | 0.08 | m/s | tool speed at full grip deflection |
| `rate_boost_max_speed` | 0.2 | m/s | same, with plus held |
| `rate_exponent` | 2.0 | | speed curve (>1: finer near the centre) |
| `rate_spring` | 50.0 | N/m | joystick centring spring |
| `max_tcp_speed` | 0.25 | m/s | hard cap on the commanded tool speed |
| `max_lead` | 0.05 | m | how far the command may lead the actual tool (rate/position) |
| **Force feedback** | | | |
| `force_feedback` | true | | contact feedback on/off |
| `ft_gain` | 0.2 | N/N | Falcon force per newton at the tool |
| `ft_deadband` | 4.0 | N | contact force ignored |
| `ft_sign` | 1.0 | | +1: the Falcon is pushed the way the environment pushes the tool |
| `ft_filter_hz` | 5.0 | Hz | low-pass on the sensor force |
| `ff_max_force` | 5.0 | N | cap on the total Falcon force |
| **Contact limit** | | | |
| `contact_force_limit` | 20.0 | N | 0 disables |
| `contact_torque_limit` | 2.0 | Nm | 0 disables |
| `contact_backoff` | 0.0 | m | retreat along the contact force after a trip |
| **Insert** | | | |
| `insert_method` | `admittance` | | `admittance` or `force_mode` |
| `adm_mass` | [40, 40, 60] | kg | virtual mass per axis |
| `adm_damping` | [1000, 1000, 1000] | Ns/m | damping per axis |
| `adm_stiffness` | [400, 400, 0] | N/m | stiffness per axis |
| `adm_filter_hz` | 10.0 | Hz | low-pass on the admittance force (0: off) |
| `adm_deadband` | 1.0 | N | force magnitude ignored |
| `adm_max_displacement` | 0.03 | m | admittance motion that ends the Insert |
| `adm_max_speed` | 0.05 | m/s | admittance speed that ends the Insert |
| `insert_axes` | `x,y,rz` | | force mode: compliant axes (TCP frame) |
| `insert_speed_limit` | 0.02 | m/s | force mode: speed limit on compliant axes |
| `insert_rot_speed_limit` | 0.1 | rad/s | force mode: rotation speed limit |
| `insert_damping` | 0.1 | 0–1 | force mode damping |
| `insert_gain_scaling` | 0.5 | 0–2 | force mode gain scaling (>1 unstable) |
| **Logging** | | | |
| `log_file` | `''` | | CSV path, or a directory for a timestamped file; `''` stops logging |

Fixed constants (at the top of `falcon_ur_teleop.py`):
- position-mode scaling (2.5 robot m per grip m, 7.5 boosted; radius 0.15 / 0.35 m);
- dead zone 5 mm and full deflection 40 mm;
- IK joint-jump guard 0.3 rad;
- force rate 200 Hz and twist rate 100 Hz;
- button indices (plus = 0, minus = 3);
- axis mapping `AXIS_SIGN = (-1, 1, 1)`.

### Falcon driver, `/falcon_node`

| Parameter | Default | Meaning |
|---|---|---|
| `device_index` | 0 | which Falcon |
| `publish_rate` | 500.0 Hz | position/button publish rate |
| `max_force` | 5.0 N | clamp on the rendered force (the Falcon peaks at about 9 N) |
| `force_timeout` | 0.1 s | zero the force if `falcon/force` goes quiet |
| `z_offset` | 0.11 m | centres the workspace |
| `frame_id` | `falcon` | frame of `falcon/position` |
| `hold_force_idle` / `hold_force_active` | 0.8 / 1.2 N | virtual friction with no button / any button held |
| `hold_stiffness` | 300 N/m | stiffness of the friction anchor |
| `gravity_comp` | 0.0 N | constant upward force against the grip's weight |
| `damping` | 3.0 Ns/m | viscous damping at any speed |
| `speed_damping` / `free_speed` | 30 Ns/m / 0.05 m/s | extra damping above `free_speed` while a button is held (off in rate/twist mode) |

---

## ROS interfaces

**Published by the bridge**

| Name | Type | Notes |
|---|---|---|
| `falcon/force` | `geometry_msgs/Vector3` | force for the Falcon (N, Falcon axes) |
| `/twist_controller/twist` | `geometry_msgs/TwistStamped` | twist mode, 100 Hz, frame `base` |
| `~/target` | `geometry_msgs/PoseStamped` | commanded flange pose (rate/position) |
| `~/clutch` | `std_msgs/Bool` | clutch state, every command tick |
| `~/limit_tripped` | `std_msgs/Bool` | contact-limit state, every command tick |

**Subscribed by the bridge:**
- `falcon/position` (`PointStamped`) and `falcon/buttons` (`Joy`);
- `/force_torque_sensor_broadcaster/wrench` (`WrenchStamped`);
- `joint_states`;
- `/speed_scaling_state_broadcaster/speed_scaling`;
- `/io_and_status_controller/robot_program_running`;
- `/obstacle_contacts` (Gazebo).

**Services and actions:**
- **Offered:** `~/zero_contact_limit` (`std_srvs/Trigger`).
- **Used:**
  - `/compute_ik` (MoveIt);
  - `FollowJointTrajectory` on `scaled_joint_trajectory_controller`;
  - `/controller_manager/list_controllers` and `switch_controller`;
  - `/io_and_status_controller/zero_ftsensor`;
  - `/force_mode_controller/start_force_mode` and `stop_force_mode`.
- **MuJoCo only:** `/mujoco/reset` (`std_srvs/Trigger`) puts the arm back at the start.

---

## Logging

Set `log_file` to a `.csv` path, or to a directory for a timestamped `falcon_ff_<time>.csv` in it:
launch argument `log_file:=~/ff_logs`, or live with `ros2 param set /falcon_ur_teleop log_file ...`.
Set it to `''` to stop. The bridge writes one row per force tick (200 Hz). Vectors are in
`base_link`:

| Columns | Unit | Content |
|---|---|---|
| `time`, `ros_time` | s | wall clock; node clock (matches bag timestamps) |
| `clutch`, `boost`, `insert` | 0/1 | button states, Insert active |
| `falcon_x..z` | m | grip position (Falcon axes) |
| `tcp_x..z`, `target_x..z` | m | actual and last commanded tool position |
| `sensor_x..z`, `torque_x..z` | N, Nm | wrist sensor, raw (torque about the TCP) |
| `contact_x..z` | N | sensor minus the clutch-press zero, low-passed |
| `ft_force_x..z`, `force_x..z` | N | contact part of the Falcon force; total Falcon force (spring + contact) |
| `speed_scaling` | % | pendant speed slider |
| `adm_force_x..z`, `adm_x..z`, `adm_vx..vz` | N, m, m/s | admittance input, displacement, velocity |
| `limit_tripped`, `limit_recovering` | 0/1 | contact-limit state |

---

## Data collection and analysis

The workflow used to tune the admittance: record trials, resample them, then fit or compare.

### 1. Load the preset

```bash
ros2 param load /falcon_ur_teleop $(ros2 pkg prefix falcon_ros2)/share/falcon_ros2/config/data_collection.yaml
ros2 param set /falcon_node max_force 7.0
```

`config/data_collection.yaml` sets:
- slow, short-lead motion: 20 mm/s joystick (40 boosted), 50 mm/s cap, 1 cm lead;
- force feedback gain 0.4, no deadband, 5 Hz filter, 7 N cap, 20 N/m centring spring;
- the contact limit at 25 N / 2 Nm.

### 2. Record a trial

```bash
ros2 run falcon_ros2 record_trial.sh <operator> <condition> <repeat> ~/trials   # Ctrl+C to stop
# e.g. record_trial.sh op1 adm_d1000 01 ~/trials  ->  <YYYYMMDD-HHMMSS>_op1_adm_d1000_r01
```

**Start with the arm still and the peg free.** The script:
1. zeroes the wrist sensor (`zero_ftsensor`), then the bridge's contact limit, which keeps that
   zero for the whole trial;
2. saves the bridge parameters (`_params.yaml`) and trial metadata (`_meta.yaml`);
3. points the bridge's CSV log at `<name>.csv`;
4. records a bag of the wrench, TF, joint states, the twist and the bridge topics.

Ctrl+C closes the bag and stops the log. Pass the repeat as `01`; the script adds the `r`. You
can add your own notes (ratings, remarks) to `_meta.yaml` afterwards.

**Habits that avoid wasted trials:**
- Check that the peg is out of the socket before starting (the zero is taken at start).
- Start each trial with the Insert off, and turn it off again at the end.
- Start each insertion from a similar height and alignment.

### 3. Resample and plot

```bash
ros2 run falcon_ros2 analyze_trial.py ~/trials/<name> ~/trials/<name>.csv
```

Writes `<name>_processed.csv` (500 Hz) and `<name>_forces.png`. Columns:

| Columns | Content |
|---|---|
| `t` | time from the first sample, s |
| `clutch`, `limit_tripped` | from the bridge topics |
| `x..z`, `vx..vz`, `ax..az` | tool pose from TF, Savitzky–Golay velocity and acceleration (25 samples, order 3) |
| `fx_raw..tz_raw`, `fx..tz` | wrench in its own frame and rotated into `base_link` |
| `target_x..z` | commanded target (rate/position modes) |
| `cmd_vx..vz` | commanded tool velocity from `/twist_controller/twist` (twist mode) |
| `f_mag`, `in_contact` | force magnitude; contact = above mean + 5 std of the first second |

If the bag lacks robot_state_publisher's joint transforms, the script falls back to the
controller's TCP pose (`tool0_controller`, at the peg tip) and prints a warning.

### 4. Fit M, D, K to operator demonstrations

```bash
ros2 run falcon_ros2 fit_admittance.py ~/trials/*_ff_*_processed.csv --axes x y
```

For trials with the **admittance off and force feedback on**, where the operator acts as the
compliance. The script fits, per sideways axis, `F(t − τ) = M·a + D·v + K·x + c` to the
operator's **commanded** motion. The measured motion isn't used, because the socket constrains
it. It works in two stages:
1. an equation-error least-squares estimate;
2. an output-error refinement that simulates the model and matches positions, searching the
   delay τ on a grid.

It prints D, K, the delay, R², the range of equally good fits, and suggested bridge parameters.
**D and K are reliable; M is not**, because it is confounded with the operator's delay. The script
therefore suggests M from a 40 ms response time (M = 0.04 · D). Z is reported but not trusted,
since the commanded push dominates it.

---

## Admittance tuning results

Full write-up with figures, slide outline and per-trial data:
**[docs/admittance-tuning/README.md](docs/admittance-tuning/README.md)**. The theory behind the
parameters (admittance dynamics, stability, taper mechanics, identification) is in
**[docs/theory/](docs/theory/README.md)** (Typst).

Summary of the session (24 Nov 2026, real UR3e, 13 trials):

1. **Force feedback only (7 trials):**
   - At gain 0.2 the operator's yielding lagged the force by about 0.8 s.
   - At gain 0.4 it lagged by 0.3 s and was 3× stronger.
   - Lowering the centring spring from 50 to 20 N/m removed about 3 N of free-air force from the
     hand.
2. **Fit:** pooling the three best trials gave sideways D ≈ 950 Ns/m (X and Y agreeing) and
   K ≈ 440–630 N/m. M was not identifiable.
3. **Admittance sweep (6 trials, D = 600 / 1000 / 1500, 2 each, mixed order):**
   - All six insertions seated, with only one limit trip before seating.
   - Peak force averaged 11.3 N, against 15.4 N with force feedback only. Mean force was 5.4 N
     against 8.4 N.
   - The three settings performed about equally, and the operator rated the compliance "about
     right" every time.
4. **Decision:** D 1000 / M 40 / K 400 sideways. It is what the demonstrations pointed to, it
   gave the best single trial, and it sits in the middle of a range that all worked.

![Outcomes per condition](docs/admittance-tuning/fig_outcomes.png)

---

## MuJoCo simulation

`mujoco/peg_in_hole/` simulates the UR3e inserting the peg into the socket, using the same
admittance code as the robot (`admittance_insert.py`).

- **Offline** (`sim.py`): scripted insertions with or without admittance, with plots, CSV,
  videos and the viewer.
- **Live** (`sim_ros.py`, via `ur_mujoco_teleop.launch.py`): the simulation stands in for the
  UR3e and its driver, publishing the wrench, joint states and TF, and accepting the twist
  commands. The real teleop stack drives it with the Falcon, Insert and force feedback included.

```bash
cd mujoco/peg_in_hole
../.venv/bin/python sim.py                   # admittance insertion -> outputs/<time>_<label>/
../.venv/bin/python sim.py --no-admittance   # stiff robot, for comparison
../.venv/bin/python sim.py --viewer --video  # watch it, save an mp4
ros2 launch falcon_ros2 ur_mujoco_teleop.launch.py offset_x:=0.015 offset_y:=0.0
```

The socket's collision shape is built from thin tiles along its inner surface, because MuJoCo
collides meshes as their convex hulls, which would fill the hole. On the development laptop the
live stack runs at about half real time. See
[mujoco/peg_in_hole/README.md](mujoco/peg_in_hole/README.md) for the geometry tools, what is
simulated, and its limits.

---

## Tests

```bash
colcon test --packages-select falcon_ros2 && colcon test-result --verbose
# or directly: python3 -m pytest src/falcon_ros2/test
```

The unit tests cover the contact limit: thresholds, disabling, latching, recovery and away-only
motion. The simulation checks its force sensor's sign against the peg's weight and a known push
before every run.

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Falcon LED red, no motion | Home it: pull the grip fully out, then push it in |
| `falcon_node` can't open the device | udev rule not installed or Falcon not replugged; check `lsusb` shows `0403:cb48` |
| Arm doesn't move, terminal waits for the robot | press Play on the External Control program; check the host IP in the URCap and that the robot and PC share a subnet |
| `ros2 param set` says the node isn't found | different `ROS_DOMAIN_ID` / RMW in that terminal; use 67 and `rmw_fastrtps_cpp` as the launcher does |
| Contact limit trips as soon as the peg touches | TCP not at the peg tip, wrong payload, or approaching too fast; check the pendant TCP and payload, lower the speed |
| Arm stuck after a trip | release and re-press the clutch; if still pressed into the contact, move away (recovery mode) |
| Strong force on the grip in free air | the joystick centring spring at full deflection: lower `rate_spring` (20 N/m) or raise the speed so less deflection is needed |
| Insert seems to do nothing, or turns off when tapped | it's a toggle and may still be on from earlier; check the terminal or the `insert` CSV column |
| IK failures or jumps in rate/position mode | the arm is near a singularity (straight elbow or wrist); jog it to a bent pose |
| Launcher refuses twist mode for RViz/Gazebo | twist needs the real robot or the MuJoCo simulation (mock hardware and Gazebo have no `twist_controller`) |
| Launcher says a session is already running | close the other session (Ctrl+C, or close the MuJoCo viewer) |
| `analyze_trial.py`: "Too few TF poses" | the bag has no usable tool transform; the error lists the frames that are present |
| Gripper force reads non-zero with no contact | zero the sensor (`ros2 service call /io_and_status_controller/zero_ftsensor std_srvs/srv/Trigger`) with the arm still |

---

## Known limitations

- **Orientation is held fixed** in every mode. The admittance is translation-only, and UR force
  mode's `rz` is the only rotational compliance.
- **The admittance tuning is based on one operator and two repeats per setting.** Starting
  alignment varied between trials, and M is chosen rather than measured.
- **The 2 Nm torque limit is reached when the peg bottoms out,** so most insertions end with a
  harmless trip.
- **Rate and position modes depend on MoveIt IK** and are not recommended for contact work; use
  twist mode.
- **MuJoCo:** friction is a guess, contacts are somewhat jagged while sliding, and the live
  simulation runs slower than real time on modest hardware.

---

## Licences

- `falcon_ros2`: BSD (see `package.xml`).
- `mujoco/third_party/ur3e`: BSD-3, Universal Robots (see its `LICENSE` and `sources.json`).
- libnifalcon and the UR driver are fetched from upstream under their own licences.

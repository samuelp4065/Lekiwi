# Object Follower for the LeKiwi mobile robot

Object Follower turns a LeKiwi robot (a small three-wheeled base with a robotic arm) into a robot that **follows an object you choose**. You draw a box around the object on a web page. From then on:
- the arm keeps its wrist camera pointed at the object;
- the base turns toward the object and drives forward to keep its distance.

It runs entirely on the robot's Raspberry Pi, with no cloud service and no GPU. You control it from any browser on the same network.

```
camera ──► tracker + recognition ──► object off-center? ──► arm: pan / tilt
   ▲                                       │
   │              arm turned away from the robot's front? ──► wheels: turn
   │              object looks smaller (farther away)?   ──► wheels: drive forward
   └─────────────────────── about 15 times per second ──────────────────────┘
```

---

## Features

- **Follow anything you can draw a box around:** a mug, a box, a toy, a printed label. It needs no training data or object list.
- **Arm and base work together:**
  - The arm reacts quickly and keeps the object centered.
  - The base turns so the arm can return to facing forward.
  - The base drives forward when the object moves away, and stops at the distance you chose.
  - **It never drives backwards**, because the camera can't see behind the robot.
- **Learns what an object looks like from several sides.** Press "Add view" while turning the object, and the robot learns its colors and visual features from each angle. It keeps the object's own colors and leaves out the background and the hand holding it.
- **Finds objects again:**
  - If the object is lost, the robot holds still, searches the camera image about 3 times per second, and resumes following on its own.
  - Saved objects can be found later with one click ("Find"). The robot keeps searching until you stop it.
- **Gripper status light:**
  - The gripper is **closed** while the object is tracked.
  - It is **open** while the object is lost or being searched for.
  - You can tell the robot's state from across the room.
- **Browser control:**
  - a live video with an overlay
  - buttons for Arm, Wheels, Add view, Save, Find
  - a live status line
  - no app to install; the page reconnects by itself when the program restarts
- **Safety built in:** speed limits, a watchdog, automatic stops, recovery after a USB disconnect. See [Safety](#safety).

---

## How it works

**1. Tracking.** A CSRT tracker (OpenCV) follows the box from frame to frame on a half-size image, at about 15 frames per second.

**2. Drift check.** Every frame, the tracked box is compared with the object's saved views. If it no longer looks like the object, or jumps or changes size too suddenly, it counts as **lost**. This keeps the robot from slowly sliding onto the carpet or a wall.

**3. Recognition (finding a lost or saved object).** Two methods run together, because objects differ:
- **Textured objects** (print, patterns, edges) are matched by **SIFT features**. This works when the object is turned, nearer or farther.
- **Plain objects** (one color) are found by a **color search**: colors that are common in the object but rare in the rest of the image.

Every candidate must also match the object's colors. It must be seen **twice in a row at the same place** before following resumes.

**4. Object colors.** A box drawn by hand also contains background, and a held object comes with fingers. The robot keeps only the colors that are **more common inside the box than in the band around it**. Wall, floor and arm continue outside the box, so they drop out. As a result, an object held in your hand matches the same object lying on the floor.

**5. Control, each frame:**
1. **Arm:** pan and tilt move by 30% of the remaining image error. There is a 6% dead zone, at most 40 counts per frame, and always within the joint limits.
2. **Steady camera while turning:** when the base turns, the pan turns 80% of that angle the other way, so the camera keeps pointing at the object.
3. **Turn:** if the arm points more than 6° away from the robot's front, the base turns toward the object. The arm then returns toward the front.
4. **Drive:** if the robot faces the object (within 15°) and the object looks more than 12% smaller than when you selected it, the robot drives forward. It goes faster the farther away the object is, up to 0.10 m/s.

---

## Hardware

| Part | Details |
|---|---|
| Robot | LeKiwi: three omni-wheels and a 6-joint arm |
| Computer | Raspberry Pi 4 (4 GB), mounted on the robot, no screen needed |
| Camera | Logitech C270 USB webcam on the wrist, 640×480 |
| Servos | Feetech STS3215, 12 V, on one serial bus with a USB adapter (found automatically) |

| Servo ID | Joint | Role |
|---|---|---|
| **1** | shoulder pan | **pan** (left/right) |
| 2, 3 | shoulder lift, elbow | not moved |
| **4** | wrist flex | **tilt** (up/down) |
| 5 | wrist roll | not moved |
| **6** | gripper | status light |
| **7, 8, 9** | wheels left, back, right | turning and driving (wheel mode) |

Wheel layout: wheels at 150°, −90° and 30°, radius 0.05 m, 0.125 m from the center.

---

## Getting started

### Install (once)
```bash
cd ~/Lekiwi
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt      # OpenCV (headless, with contrib) and NumPy
```

### Move to another computer
The project runs on any Linux computer that the servo adapter is plugged into. These commands are for Ubuntu or Debian.

1. On the **new** computer, get the code and test it without the robot:
   ```bash
   sudo apt install git g++ python3-venv
   git clone https://github.com/samuelp4065/Lekiwi.git
   cd Lekiwi
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt
   python cpp/test_collision.py         # simulated arm: expect two lines starting with "ok"
   ```
2. Copy what isn't in the repository: run logs, saved objects, and `private/` (notes and the arm calibration file). Run this in the new `Lekiwi` folder while the old computer is on, with its user name and address. Files that already exist are kept.
   ```bash
   ssh USER@OLD_COMPUTER 'cd Lekiwi && tar -chf - sweeps/logs objects private' | tar -xvf - --skip-old-files
   ```
3. Allow access to the servos, then log out and back in:
   ```bash
   sudo usermod -aG dialout $USER
   ```
4. Support the arm, shut down the old computer, and move the servo adapter's USB cable (and the camera's) to the new one. The servos keep their own power supply.
5. Check the connection. This only reads the servos, so nothing moves:
   ```bash
   source .venv/bin/activate
   python tools/get_pose.py             # one number per servo; None = no answer, check the servo power
   ```

### Calibrate (once, and again after re-mounting the camera)
```bash
python calibration/find_directions.py   # arm: which way pan/tilt move the image, and how far
python calibration/calibrate_base.py    # wheels: turning direction and the robot's front (needs ~1 m of clear floor)
```

### Run
```bash
source .venv/bin/activate
python arm_follow.py
```
1. Open the printed address (for example `http://<robot-ip>:8080`) in a browser on the same network.
2. Place the object **at the distance you want the robot to keep**, and **drag a box** around it. A green box follows it.
3. Press **Arm: ON**. The arm keeps the object on the crosshair.
4. Press **Wheels: ON**. The robot turns toward the object and follows it when it moves away.
5. Press **Ctrl+C** in the terminal to quit. The wheels stop and the arm holds its position.

Arm and wheels start **OFF** every time.

### Teach it an object
1. While the object is tracked (green box), **turn it or move around it, and press "Add view"**. Do this 4–8 times, from different sides. If the light varies, do it in different lighting too.
2. Press **Save object** and give it a name. It's stored in `objects/<name>/`.
3. Next time, choose it in the list and press **Find**. The button turns into a red **Stop search**. The robot searches, follows the object whenever it sees it, and goes back to searching if it loses it, until you press Stop search.

---

## Collision detector

`tools/collision_sweep.py` stops the arm when it runs into something during a taught motion (a **sweep**). It does not model the arm's dynamics. Instead, it compares how hard each joint works with how hard the same joint worked on the same sweep in free air.

**What it measures.** Each STS3215 reports **Present Load** (register 60): the drive power it applies, in % of full power, with a sign for the direction. This is not a current measurement, but it rises when a joint has to push harder than usual. The detector watches the shoulder lift (ID 2), elbow flex (ID 3) and wrist flex (ID 4).

**How it decides.**
1. A sweep runs on a fixed timetable, so sample *k* of every run happens at the same point of the motion. The joints are read 27 times per second.
2. **Learn:** the sweep runs 3 times in free air. For each joint and each sample, the **baseline** is the average load, and the **spread** is how much it varied between runs.
3. **Run:** the load is smoothed over the last 8 samples (about 0.3 s), and the baseline is subtracted. The result is the **residual**. If the residual leaves its tolerance (`floor + n_sigma × spread`) for 2 samples in a row on any joint, the arm **stops where it is**.
4. A hard limit (60 % load on any joint) is always checked, including while learning and while moving to the start pose.

After learning, each free-air run is checked against a baseline built from the *other* runs. This shows how close normal motion comes to a false alarm.

```bash
python tools/collision_sweep.py record wave    # joints go limp: move the arm by hand, Enter at each pose, q to finish
python tools/collision_sweep.py learn wave     # runs it 3 times in free air (keep the path clear)
python tools/collision_sweep.py run wave       # runs it with detection; --repeat 5 to run it 5 times
python tools/collision_sweep.py watch --hold   # no motion: live load of each joint
```

To see it work, hold a **soft** obstacle (a cushion, a foam block) in the arm's path during `run`. Each run writes `sweeps/logs/<name>-<date>.csv`. For every sample, it records each joint's position, load, smoothed load, baseline, tolerance and residual, so the residual trace can be plotted.

Change `speed`, `accel` or `pause` in `sweeps/<name>.json` and the sweep needs a new `learn`; the tool refuses an outdated baseline. `smooth`, `jitter`, `n_sigma`, `floor` and `confirm` can be changed without re-learning.

**Tuning the sensitivity.** `tools/tune_collision.py` replays the recorded runs with many settings and finds the ones that stop the arm soonest without false alarms. It only reads files, so the arm doesn't move. First label each run by what really happened:

```bash
python tools/tune_collision.py list                              # recorded runs and their labels
python tools/tune_collision.py label wave-20261230-215949 free   # nothing touched the arm (or: touch, ignore)
python tools/tune_collision.py                                   # find the best smooth, n_sigma and floor
python tools/tune_collision.py --apply                           # and write them to config.json
```

Record at least 10 free runs and 10 with a soft obstacle, in different places and with different firmness. With fewer, the result is only a hint.

The detector's maths is C++ (`cpp/collision.cpp`). It is compiled automatically the first time, and again when the C++ files change, which takes a few seconds and needs `g++` (`sudo apt install g++`). `python cpp/test_collision.py` checks it without the robot.

---

## Current graph

A live graph of every motor's current in the terminal. When the robot bumps into something, the motor pushing against it draws more current, so its row jumps up and turns red.

**Two terminals** (the usual way): the graph in one, the program that moves the robot in the other, started in either order:

```bash
python tools/current_graph.py      # terminal 1: waits, then shows the motors of the other program
python tools/arm_ik.py             # terminal 2: or tools/teleop.py, arm_follow.py, tools/collision_sweep.py
```

Only one program can open the servo bus. So the program in terminal 2 reads the currents and shares them with the graph over this computer's local network (127.0.0.1, UDP port `graph.port`). It only reads them while a graph is open.

**One terminal:**

```bash
python tools/current_graph.py --hold           # no other program: the graph reads the servos itself,
                                               # and the arm holds its pose (nothing moves): push it and watch
python arm_follow.py --graph                   # the graph under the follower's own messages
python tools/collision_sweep.py run wave --graph
```

```
Motor current (mA), average of 8 readings at 27/s     12.4 s
                          -10 s                                          now  scale
 2 shoulder lift    31 mA  ▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂  300
 3 elbow flex       24 mA  ▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▃▅▇██████▇▅▃▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁  402
 7 left wheel        0 mA  ▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁▁  300 limp
```

- **One row per motor** (arm 1–6, wheels 7–9): the average of the last 8 readings (Present Current, register 69, 27 times per second) over the last 10 seconds, newest on the right.
- **Scale:** the number at the end of each row is the current at full bar height. It is 300 mA, and grows while a bigger value is on screen.
- **Red:** the current rose more than 100 mA above that motor's level of the last few seconds. A message line names the motor. Red means *something changed*: a bump, but also a move that started suddenly (the wheels speeding up, the arm starting a sweep). To tell a bump from normal motion, use the collision detector, which compares with free-air runs of the same motion.
- **limp:** holding power is off, so the motor draws no current and its row stays flat.
- It only **reads** the motors. Other messages scroll above the graph. When it stops, the last graph stays on screen with each motor's highest current.
- `--direct` / `--hold` only work when no other servo program is running. Without them, the graph never opens the bus.

**Testing current against real bumps.** Press **space** (or Enter) right after each real bump. When you quit with Ctrl+C, the graph reports:
- for each bump you marked: whether its row turned red, and how much the current rose;
- red flags that came with no bump marked (false alarms);
- whether some `jump` threshold would catch every bump with no false alarms.

`--log` also saves every reading and every mark to `logs/current-<date>.csv`.

```bash
python tools/current_graph.py --hold --log     # arm holds still: push a joint, press space, repeat
python tools/current_graph.py --log            # terminal 1, next to a moving arm in terminal 2 (e.g. collision_sweep.py run)
```

---

## Moving the arm by coordinates (inverse kinematics)

`tools/arm_ik.py` moves the arm's fingertips to a point you type in centimeters. It works out the joint angles (inverse kinematics) and moves the tip there in a straight line.

```bash
python tools/arm_ik.py              # type commands; nothing moves until you do
python tools/arm_ik.py --dry-run    # plans and prints the joint angles, never moves
```
```
arm> where                      # where the tip is, and each joint's angle
arm> ready                      # unfold from the rest pose to a starting pose (tip at 25 0 12)
arm> go 25 10 8 pitch -45       # tip to x=25 y=10 z=8 cm, gripper tilted 45° down
arm> move 0 -20 0               # 20 cm to the right, in a straight line
arm> pitch -90                  # point straight down (the tip stays where it is)
arm> roll 90                    # turn the wrist
arm> open / close               # gripper
arm> rest                       # back to the home pose
```

- **Coordinates (cm):** measured from the bottom of the arm's base, under the shoulder's turning axis. **x** points toward the robot's front, **y** to its left, **z** up. The tip is the point between the fingertips.
- **Pitch:** 0 = gripper level, −90 = pointing straight down, +90 = up. `go` keeps the current pitch and roll unless you give them; `pitch any` lets the arm choose.
- **5 joints plus a gripper:** the arm can set the tip's position, the gripper's pitch and its roll. Its left/right direction always follows the shoulder pan, so it can't point sideways at a spot in front of it.
- **Straight lines:** the tip moves along a straight line at 3 cm/s (`speed` changes it), starting and stopping gently. When a line is impossible, for example from the folded rest pose, add `joint` to get there with a joint move instead (`go 20 0 10 joint`). You can also unfold with `ready` first.
- **Other commands:** `joints PAN LIFT ELBOW WRIST ROLL` (degrees) for a joint move, and `help` for the list.

**Keyboard jog.** Type `jog` at the prompt, or start with `python tools/arm_ik.py jog`, to move the tip live:

| Key | Moves |
|---|---|
| ↑ / ↓ | forward / back |
| ← / → | left / right |
| w / s | up / down |
| i / k | tilt the gripper up / down |
| j / l | roll the wrist |
| g | gripper open / close |
| [ / ] | slower / faster |
| r / h | ready pose / home pose |
| space | stop |
| q | back to the prompt |

- **Tap or hold:** tap a key for a small step, or hold it to keep moving at the set speed. The tip stops a moment after you let go.
- **Safety:** the same checks as typed moves, applied 25 times per second: reach, joint limits, `arm_model.bounds`, the wrist above the base, and the load limit. At an edge it stops and says why.
- **From the folded rest pose:** press `r` first.
- **Practice:** `--dry-run jog` lets you try it with nothing moving.

**How it works.**
- **Model:** the arm's geometry comes from The Robot Studio's SO-101 model (`so101_new_calib.urdf`), the same model LeRobot uses. Each joint's 0° is the middle of its calibrated range, LeRobot's convention, so all zeros is the calibration pose (upper arm up, forearm forward).
- **Solving:** seen from the side, the shoulder lift, elbow and wrist form a chain with parallel axes. A triangle (the law of cosines) gives the elbow-up and elbow-down answers. These are refined on the full model by a damped least-squares solver to within 0.5 mm and 0.5°, keeping every joint inside its limits. The solution closest to the arm's current pose is used.
- **Planning:** each move is planned completely, about 25 points per second, before anything moves. It is refused if any point is out of reach, outside `arm_model.bounds`, puts the wrist below the base, or would make a joint flip around.

**Safety.** While moving, every joint's load is checked. Over `collision.max_load` (60 %), the arm stops where it is. **Ctrl+C** also stops it. Keep people out of the arm's reach. If the arm stops in normal free moves (a stretched-out arm works hard against gravity), raise `collision.max_load` a little.

---

## The web page

| Control | What it does |
|---|---|
| Drag on the video | Select a new object to follow |
| **Arm: ON / OFF** | Arm follows the object / holds still. OFF also turns the wheels off |
| **Wheels: ON / OFF** | Base follows / wheels stop and power off. Only available while the arm is on |
| **Stop tracking** | Forget the object and stop searching |
| **Add view (n/12)** | Save the current look of the tracked object (up to 12 views) |
| **Save object** | Store the views under a name (letters, digits, `-` or `_`) |
| Saved objects list + **Find** | Search for a saved object. The button becomes a red **Stop search** until clicked again |

The status line shows:
- the state: **TRACKING**, **LOST – holding still, searching**, or **SEARCHING for '…'**
- frames per second and the number of views
- **match**: how much the box looks like the object (0–1), next to the minimum it needs
- the image error, the pan/tilt positions, and the wheel commands while driving

---

## Command-line options

| Command | What it does |
|---|---|
| `python arm_follow.py` | Normal start |
| `python arm_follow.py --object mug` | Start searching for the saved object `mug` right away |
| `python arm_follow.py --approach 1.2` | Get closer: keep the object 1.2× bigger than when selected |
| `python arm_follow.py --no-wheels` | Arm only; the wheels are never commanded |
| `python arm_follow.py --no-arm` | Tracking and video only; the servos are never touched |
| `python arm_follow.py --pan-only` | Move only the pan joint |
| `python arm_follow.py --browser` | Also open the page in a new browser tab |
| `python arm_follow.py --port 8081` | Use another web port |
| `python arm_follow.py --graph` | Also show a live graph of every motor's current in the terminal |
| `python tools/teleop.py` | Manual control of each servo from the keyboard (wheels are read-only) |
| `python tools/get_pose.py` | Print all servo positions once |
| `python tools/collision_sweep.py record/learn/run NAME` | Teach a sweep, learn its free-air load, run it with collision detection |
| `python tools/collision_sweep.py watch` | Live load of the watched joints (no motion) |
| `python tools/current_graph.py` | Live graph of every motor's current; shows the program running in another terminal (`--hold`: reads the servos itself, arm holds its pose) |
| `python tools/arm_ik.py` | Move the arm's fingertips to coordinates you type (inverse kinematics); `--dry-run` plans only |
| `python tools/arm_ik.py jog` | Move the fingertips live with the keyboard |
| `ros2 launch ros/robot.launch.py` | (in `ros_env`) ROS 2 servo driver + 3D model; `sim:=true` for a simulated arm |

---

## Safety

**Before turning the wheels on:** make sure there is about 1 m of clear floor and nothing fragile nearby. Stay close to the power switch.

- **The wheels only move when all three hold:** Arm ON, Wheels ON, and the object being tracked. If the object is lost, the wheels stop immediately.
- **Speed limits:** at most 0.10 m/s forward and 20°/s turning, with gentle acceleration. No reversing.
- **Turns before driving:** the robot drives only when facing the object; otherwise it turns first.
- **Watchdog:** if the program stops sending commands for 0.5 s, the wheels stop.
- **Clean exit:** on Ctrl+C, an error, `kill`, or a closed terminal, the wheels are stopped and their power turned off.
- **USB disconnect:** if the servo adapter drops out and comes back, the program reconnects and **immediately stops the wheels**. If it doesn't come back within 3 s, it prints **"SWITCH OFF THE ROBOT'S POWER"**. Do so, because the servos keep their last speed while disconnected.
- **Drift check:** a box that stops looking like the object counts as lost, so the robot never chases the background.
- **Servo ID checks:** the arm code refuses the wheel IDs (7–9). The wheel code accepts only those IDs, and only in wheel mode.
- **Exclusive access:** only one program can use the servo bus at a time.

---

## Configuration: `config.json`

Settings are read at start, so restart the program after changing them.

### Arm
| Key | Meaning | Default |
|---|---|---|
| `pan.min` / `max`, `tilt.min` / `max` | joint limits (servo counts, 4096 per turn) | pan 1566–2566, tilt 1963–2463 |
| `pan.sign`, `tilt.sign`, `px_per_count` | measured by `calibration/find_directions.py` | +1 / +1, 1.21 / 1.14 |
| `pan.forward` | pan position facing the robot's front (measured by `calibration/calibrate_base.py`) | 1981 |
| `control.gain` | share of the image error corrected per frame | 0.3 |
| `control.deadzone` | error ignored near the center | 0.06 |
| `control.max_step` | largest move per frame (counts) | 40 |
| `control.lost_timeout` | seconds the tracker keeps trying at the last position before giving up (the image search runs the whole time) | 3.0 |

### Wheels (`base`)
| Key | Meaning | Default |
|---|---|---|
| `max_speed` / `max_turn` | top forward speed (m/s) / turn rate (deg/s) | 0.10 / 20 |
| `max_accel` / `max_turn_accel` | acceleration limits | 0.15 m/s² / 60 deg/s² |
| `turn_sign` | turning direction (measured) | −1 |
| `turn_gain` | deg/s of turning per degree the arm is off the front | 1.2 |
| `turn_deadband` | arm within this angle of the front → no turning | 6° |
| `turn_feedforward` | share of each base turn the arm counter-rotates | 0.8 |
| `drive_gain` | forward speed per unit of "object too small" | 0.5 |
| `size_deadband` | drive only when the object looks more than this much smaller | 0.12 |
| `drive_align` | drive only when the arm points within this angle of the front | 15° |
| `allow_reverse` | back up when too close (the camera can't see behind) | false |
| `watchdog` | seconds without a command → wheels stop | 0.5 |

### Tracker and recognition
| Key | Meaning | Default |
|---|---|---|
| `tracker.type` | `CSRT` (accurate) or `KCF` (faster) | CSRT |
| `tracker.scale` | size of the image the tracker works on | 0.5 |
| `tracker.min_similarity` | keep tracking while the box matches the object at least this much (0–1) | 0.45 |
| `tracker.reacquire_similarity` | accept a found object only above this | 0.6 |
| `tracker.confirm` | sightings in a row needed before following resumes | 2 |
| `tracker.search_interval` | seconds between searches while lost | 0.3 |
| `tracker.max_views` | views kept per object | 12 |

### Gripper (status light)
| Key | Meaning | Default |
|---|---|---|
| `gripper.enabled` | use the gripper as a status light | true |
| `gripper.closed` / `open` | positions while tracking / while lost | 2080 / 2800 |
| `gripper.speed` | how fast it moves | 1500 |
| `gripper.min_hold` | ignore tracking flickers shorter than this (s) | 0.4 |

### Collision detector (`collision`)
| Key | Meaning | Default |
|---|---|---|
| `joints` | servo IDs watched (and moved by sweeps) | 2, 3, 4 |
| `rate` | samples per second | 27 |
| `smooth` | moving average over this many samples | 8 |
| `jitter` | timing slack (samples) allowed when measuring the free-air spread | 2 |
| `n_sigma` / `floor` | tolerance = `floor` + `n_sigma` × spread (load in %) | 4 / 4 % |
| `confirm` | samples in a row outside the tolerance before stopping | 2 |
| `max_load` | hard limit on any joint's load | 60 % |
| `passes` | free-air runs recorded by `learn` | 3 |
| `speed` / `accel` / `pause` | for newly recorded sweeps: speed of the joint that moves farthest (steps/s), ramp (×100 steps/s²), seconds held at each pose | 400 / 20 / 0.5 |

### Current graph (`graph`)
| Key | Meaning | Default |
|---|---|---|
| `ids` | motors shown | 1–9 |
| `rate` / `smooth` | readings per second / averaged over this many | 27 / 8 |
| `seconds` | history on screen | 10 |
| `scale` | mA at full bar height (grows while a bigger value is shown) | 300 |
| `jump` | mA above a motor's recent level that turns its graph red | 100 |
| `port` | UDP port on this computer for the graph in another terminal | 8766 |

### Inverse kinematics (`arm_model`)
| Key | Meaning | Default |
|---|---|---|
| `ranges` | each joint's calibrated range in counts (joints 1–5); its middle is 0°. From LeRobot's calibration of this arm: copy new values here after calibrating again | this arm's |
| `margin` | degrees kept away from every joint limit | 3 |
| `bounds` | where the fingertips may go: x, y, z in cm | x 5–45, y −35–35, z 3–45 |
| `tip_speed` | straight-line speed, cm/s | 3 |
| `joint_speed` | joint-move speed, deg/s | 30 |
| `rate` | goal updates per second while moving | 25 |

### Camera and web page
| Key | Meaning | Default |
|---|---|---|
| `camera.index`, `width`, `height` | which camera and its resolution | 0, 640×480 |
| `camera.rotate` | rotate the image if the camera is mounted sideways | none |
| `web.port` | port of the web page | 8080 |

### Tuning guide
| Symptom | Change |
|---|---|
| Arm too slow / overshoots | `control.gain` up / down |
| Arm twitches when the object is still | `control.deadzone` up |
| Robot turns too eagerly / too lazily | `base.turn_gain` down / up, or `turn_deadband` up / down |
| Camera swings when the robot turns | `base.turn_feedforward` closer to 1.0 |
| Follows too late | `base.size_deadband` down (0.08), `drive_gain` up |
| Creeps forward when it shouldn't | `base.size_deadband` up |
| "LOST" while clearly on the object (e.g. in changing light) | add views in that light, or `tracker.min_similarity` down (0.35–0.40) |
| Box slides off the object | better light, a bigger box, or `min_similarity` up |
| Never finds the object again | add views from more angles, or `tracker.reacquire_similarity` down (0.5–0.55) |
| Finds the wrong thing | `tracker.reacquire_similarity` up (0.7) or `tracker.confirm` up (3) |

---

## ROS 2 (optional)

ROS 2 Jazzy is installed in its own conda environment, `ros_env`, from RoboStack (conda-forge). It is separate from the project's `.venv`, so use one or the other in a terminal, not both. The follower and the other tools keep working in `.venv` without ROS.

**The servo driver.** `ros/servo_driver.py` is the only program that opens the servo bus. Every other program goes through it, so several can run at once:

```bash
conda activate ros_env
ros2 launch ros/robot.launch.py              # terminal 1: driver + the arm's 3D model (sim:=true for a simulated arm)
python tools/current_graph.py --ros          # terminal 2: motor current graph
python tools/arm_ik.py --ros                 # terminal 3: move the arm, including 'jog'
```

| Topic / service | Type | What |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | every motor, 30 per second: angle (rad), speed (rad/s), effort = motor current (A) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | per motor, 2 per second: holding or limp, mode, load %, current, voltage, temperature |
| `/arm/events` | `std_msgs/String` | `STOPPED: ...` whenever the driver stops the arm |
| `/arm/command` | `sensor_msgs/JointState` (in) | arm joints and gripper by name, position in rad; optional velocity = speed limit (rad/s) |
| `/arm/stop` | `std_srvs/Trigger` | stop where it is |
| `/arm/hold` | `std_srvs/SetBool` | `true`: hold the present pose; `false`: go limp (support the arm first) |
| `/robot_description`, `/tf` | from `robot_state_publisher` | the arm's model and coordinate frames, for RViz |

Joint names are those of the SO-101 model: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`. The wheels are `left_wheel`, `back_wheel` and `right_wheel`. Angles are the same as in the inverse kinematics: 0 is the middle of each joint's calibrated range.

Try it from a terminal:

```bash
ros2 topic echo /joint_states --once
ros2 topic pub --once /arm/command sensor_msgs/msg/JointState "{name: [wrist_flex], position: [0.3]}"
ros2 service call /arm/stop std_srvs/srv/Trigger
```

**Safety in the driver,** so no client can skip it:
- the wheels are only read, never commanded;
- targets are clamped to the joint limits, and a joint outside them may only move back in;
- each joint moves at most `ros.max_joint_speed` (90°/s), ramping toward its target;
- a joint is powered with its goal at its present position first, so it can't jump;
- the load limit (`collision.max_load`, 60 %) is checked on every arm joint except the gripper, which may squeeze an object. Over it, the arm stops where it is, `/arm/events` says why, and commands are ignored for `ros.stop_pause` seconds. `arm_ik.py --ros` reports the stop and stops too;
- an arm joint that stops answering while moving also stops the arm;
- on exit, the arm keeps holding its pose.

**Simulated arm:** `sim:=true` (or `python ros/servo_driver.py --sim`) runs a simulated arm that starts at the home pose, with no hardware needed. It is good for trying commands and RViz, not for predicting loads on the real arm.

**3D view (RViz) on a laptop:** install ROS 2 Jazzy there (RoboStack works on Windows, macOS and Linux) with RViz (`ros-jazzy-rviz2`), and use the same `ROS_DOMAIN_ID` on both machines. In RViz:
- set **Fixed Frame** to `base_link`;
- add a **RobotModel** display with **Description Topic** `/robot_description`;
- add a **TF** display if you want to see the frames.

The model (`ros/so101_simple.urdf`, made by `ros/make_urdf.py`) has the SO-101's joints and dimensions drawn as simple cylinders, so no mesh files are needed on the laptop. `ros/arm.rviz` is a ready-made RViz layout with these settings: copy it to the laptop and run `rviz2 -d arm.rviz`.

If the laptop sees no topics (`ros2 topic list` shows only `/rosout` and `/parameter_events`):
- check both computers are on the same network, and not a guest network, which keeps devices apart;
- let RViz and Python through the laptop's firewall;
- if the router blocks multicast, give each computer the other's address with `conda env config vars set ROS_STATIC_PEERS=<other IP>`, reactivate the environment, and run `ros2 daemon stop`.

**Not on ROS (yet):** `arm_follow.py` (it needs OpenCV, which is in `.venv`), `tools/teleop.py` and `tools/collision_sweep.py` still open the servo port themselves. Stop the driver before using them.

**Notes:**
- **More packages:** add them with `conda install ros-jazzy-<name>` (the environment uses the `robostack-jazzy` and `conda-forge` channels). Run `conda install` after `conda deactivate`. Inside the activated ROS environment, conda prints harmless "Error while loading conda entry point" warnings.
- **Network:** ROS 2 programs find each other across the local network. Set the same `ROS_DOMAIN_ID` (0–101) on the robot and a laptop to connect them, or a different one to keep them apart.

| Key (`ros` in config.json) | Meaning | Default |
|---|---|---|
| `rate` | readings and goal updates per second | 30 |
| `max_joint_speed` | fastest any arm joint moves, deg/s | 90 |
| `stop_pause` | seconds commands are ignored after a load stop | 1 |
| `diagnostics_rate` | `/diagnostics` messages per second | 2 |

---

## Project files

```
Lekiwi/
├── arm_follow.py          main program (run this)
├── config.py              settings: defaults and validation
├── config.json            your settings
├── requirements.txt       Python packages
├── robot/                 hardware
│   ├── servo_bus.py         Feetech serial protocol: finds the adapter, thread-safe, reconnects after a USB drop
│   ├── arm.py               safe arm joints (mode and limit checks, no-jump start, clamped moves) + gripper status light
│   ├── collision.py         collision detector: sweeps, free-air baseline, runs them on the arm
│   ├── collision_cpp.py     compiles and loads the C++ part of the collision detector
│   ├── current_graph.py     live terminal graph of every motor's current (read only)
│   ├── kinematics.py        SO-101 forward / inverse kinematics and straight-line planning
│   ├── sim_bus.py           a simulated servo bus (driver --sim, tests)
│   └── base.py              omni-wheel kinematics, speed limits and ramps, watchdog, emergency stops
├── cpp/                   C++ code (compiled into cpp/build/, not in the repository)
│   ├── collision.cpp/.hpp   collision detector maths: smoothing, baseline, load residual check
│   └── test_collision.py    checks it against the same maths in Python, and on a simulated arm
├── vision/                camera and recognition
│   ├── tracker.py           Camera (always the newest frame) + ObjectTracker (CSRT, drift check, re-finding)
│   └── object_model.py      what an object looks like: views with object colors and SIFT features; search; save/load
├── web/
│   └── web_view.py          browser page, live video stream (MJPEG), button handling
├── ros/                   ROS 2 (run in the ros_env conda environment)
│   ├── servo_driver.py      the driver: owns the servo bus, publishes every motor, moves the arm safely
│   ├── ros_bus.py           the servo bus through the driver (the tools' --ros option)
│   ├── joint_map.py         joint names and units shared by the driver and its clients
│   ├── robot.launch.py      driver + robot_state_publisher in one command
│   ├── make_urdf.py         writes so101_simple.urdf (the arm drawn with cylinders)
│   ├── arm.rviz             RViz layout: the arm model and its frames
│   └── so101_simple.urdf    the arm's model for robot_state_publisher and RViz
├── calibration/           run once, and again after re-mounting the camera
│   ├── find_directions.py   arm: which way pan/tilt move the image, and how far
│   └── calibrate_base.py    wheels: turning direction and the robot's front
├── tools/
│   ├── teleop.py            keyboard control of each servo (wheels are read-only)
│   ├── get_pose.py          print all servo positions once
│   ├── collision_sweep.py   teach, learn and run sweeps with collision detection
│   ├── tune_collision.py    find the best collision detector settings from recorded runs
│   ├── current_graph.py     run the current graph on its own
│   ├── arm_ik.py            move the arm's fingertips to coordinates you type
│   └── home_pose.txt        the arm's saved home pose
├── learning/
│   └── camera_basics.py     a minimal camera example
├── sweeps/                taught sweeps and their free-air baselines (created by collision_sweep.py)
│   └── logs/                one CSV per run (not in the repository)
├── logs/                  current graph logs (--log, not in the repository)
├── objects/               saved objects (created on first save; not in the repository)
│   └── <name>/              view_XX.png (the pictures) + mask_XX.png (which pixels are the object)
└── private/               notes and the arm calibration file (not in the repository)
```

Every script can be started from anywhere, for example `python tools/teleop.py`, or as a module from the project folder (`python -m tools.teleop`).

---

## Performance

| | |
|---|---|
| Camera | about 15–25 fps, depending on light |
| Tracking | about 15 fps (CSRT on a half-size image) |
| While searching | 5–8 fps (a whole-image search takes about 0.25 s) |
| Re-finding | resumes about 1–2 s after the object is back in view |

---

## Limitations

- **No obstacle detection while following.** The robot only sees what the wrist camera sees, which is the object. Keep the path clear. The collision detector works only on taught sweeps, not while following.
- **It doesn't look around for a lost object.** It searches the current camera image only. If the object has left the view, put it back in view.
- **Lighting matters.** Recognition is based partly on color. Add views in each lighting condition the robot will see.
- **Fast motion.** Objects that move faster than the tracker (about 15 fps) can be lost. Moderate speeds work best.
- **Look-alikes.** Objects with the same colors and no distinctive texture can be confused with each other.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: No module named 'cv2'` | Activate the environment: `source .venv/bin/activate` |
| "servo port unavailable" / "Device or resource busy" | Another servo program is running (`tools/teleop.py`, `tools/get_pose.py`, another `arm_follow.py`). Quit it first |
| `Address already in use` | Another copy is running: `pkill -f arm_follow.py`, or use `--port 8081` |
| "Wheels off: wheel directions not measured" | Run `python calibration/calibrate_base.py` |
| "servo USB link dropped" | The wheels were stopped automatically. Check the USB plug on the servo board, then turn the wheels on again. If it repeats, check the battery |
| "SWITCH OFF THE ROBOT'S POWER" | The adapter didn't come back. Switch off the power, then check the USB cable |
| Robot turns the wrong way | After re-mounting the camera, run `calibration/find_directions.py`, then `calibration/calibrate_base.py` |
| Robot drives toward the wrong side | `pan.forward` is off: run `calibration/calibrate_base.py` facing a scene with detail |
| Gripper opens while tracking | Swap `gripper.closed` and `gripper.open` |
| Page shows "disconnected" | `arm_follow.py` isn't running. Start it; the page reconnects by itself |

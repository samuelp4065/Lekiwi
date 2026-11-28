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
cd ~/humanfollowing
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt      # OpenCV (headless, with contrib) and NumPy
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
| `python tools/teleop.py` | Manual control of each servo from the keyboard (wheels are read-only) |
| `python tools/get_pose.py` | Print all servo positions once |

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

## Project files

```
humanfollowing/
├── arm_follow.py          main program (run this)
├── config.py              settings: defaults and validation
├── config.json            your settings
├── requirements.txt       Python packages
├── robot/                 hardware
│   ├── servo_bus.py         Feetech serial protocol: finds the adapter, thread-safe, reconnects after a USB drop
│   ├── arm.py               safe arm joints (mode and limit checks, no-jump start, clamped moves) + gripper status light
│   └── base.py              omni-wheel kinematics, speed limits and ramps, watchdog, emergency stops
├── vision/                camera and recognition
│   ├── tracker.py           Camera (always the newest frame) + ObjectTracker (CSRT, drift check, re-finding)
│   └── object_model.py      what an object looks like: views with object colors and SIFT features; search; save/load
├── web/
│   └── web_view.py          browser page, live video stream (MJPEG), button handling
├── calibration/           run once, and again after re-mounting the camera
│   ├── find_directions.py   arm: which way pan/tilt move the image, and how far
│   └── calibrate_base.py    wheels: turning direction and the robot's front
├── tools/
│   ├── teleop.py            keyboard control of each servo (wheels are read-only)
│   ├── get_pose.py          print all servo positions once
│   └── home_pose.txt        the arm's saved home pose
├── learning/
│   └── camera_basics.py     a minimal camera example
└── objects/               saved objects (created on first save; not in the repository)
    └── <name>/              view_XX.png (the pictures) + mask_XX.png (which pixels are the object)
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

- **No obstacle detection.** The robot only sees what the wrist camera sees, which is the object. Keep the path clear.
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

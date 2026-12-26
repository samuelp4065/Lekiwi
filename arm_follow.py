#!/usr/bin/env python3
"""
Object follower: the wrist camera keeps a chosen object centered by moving
the pan (ID 1) and tilt (ID 4) joints, and the wheels turn the robot toward
the object and drive forward to keep its distance (never backwards).

    python arm_follow.py              # then open the printed http://... address (an open page reconnects by itself)
    python arm_follow.py --no-wheels  # arm only, wheels never commanded
    python arm_follow.py --no-arm     # tracking only, never touches the servos
    python arm_follow.py --graph      # also a live graph of every motor's current in the terminal

On the web page: drag a box around the object *at the distance you want to
keep* → check the green box sits on it → "Arm: ON" → "Wheels: ON".
Arm and wheels start OFF every time.

More accurate: while it's tracked, turn the object (or move around it) and press
"Add view" a few times. When the object is lost, the robot holds still and
searches for it, and resumes by itself when it's found again (gripper: closed =
tracking, open = lost/searching). "Save object" keeps the views; next time:
    python arm_follow.py --object mug

Settings are in config.json. Run calibration/find_directions.py (arm) and
calibration/calibrate_base.py (wheels) once, and again after re-mounting the camera.
"""
import argparse
import math
import os
import shutil
import sys
import threading
import time
import webbrowser

import cv2

from config import CONFIG_PATH, load_config
from robot.arm import Gripper, Joint
from robot.base import Base, exit_cleanly_on_signals
from robot.current_graph import graph_from_config, share_currents
from robot.servo_bus import Bus
from vision.object_model import ObjectModel
from vision.tracker import Camera, ObjectTracker
from web.web_view import WebView

GREEN, RED, YELLOW, WHITE, GRAY = (0, 220, 0), (0, 0, 255), (0, 215, 255), (255, 255, 255), (150, 150, 150)


def open_browser(url):
    """Pop the page up in a browser. In a VS Code Remote-SSH terminal, VS Code sets
    $BROWSER, so the page opens on your laptop. With no browser to use (plain SSH,
    headless Pi) it does nothing; the address is printed anyway."""
    gui = os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    if not (os.environ.get("BROWSER") or (gui and shutil.which("xdg-open"))):
        return False      # don't let Python fall back to a text browser that takes over the terminal
    threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
    return True


def correction(err, half_px, joint, ctrl):
    """Counts to move a joint for an image error err (-1..+1). 0 inside the dead zone."""
    if abs(err) < ctrl["deadzone"]:
        return 0
    counts = ctrl["gain"] * err * half_px / joint.px_per_count   # fraction of the full correction
    counts = max(-ctrl["max_step"], min(ctrl["max_step"], counts))
    return int(round(joint.sign * counts))


def put_text(img, text, org, color=WHITE, scale=0.55):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_overlay(img, box, lost, deadzone, lines):
    h, w = img.shape[:2]
    cx, cy = w // 2, h // 2
    dzx, dzy = int(deadzone * w / 2), int(deadzone * h / 2)
    cv2.rectangle(img, (cx - dzx, cy - dzy), (cx + dzx, cy + dzy), GRAY, 1)   # dead zone
    cv2.line(img, (cx - 12, cy), (cx + 12, cy), WHITE, 1)                    # crosshair
    cv2.line(img, (cx, cy - 12), (cx, cy + 12), WHITE, 1)
    if box is not None:
        x, y, bw, bh = box
        color = RED if lost else GREEN
        cv2.rectangle(img, (x, y), (x + bw, y + bh), color, 2)
        if not lost:
            bx, by = x + bw // 2, y + bh // 2
            cv2.circle(img, (bx, by), 3, color, -1)
            cv2.line(img, (cx, cy), (bx, by), YELLOW, 1)
    for i, (text, color) in enumerate(lines):
        put_text(img, text, (8, 22 + 22 * i), color)


def parse_box(text):
    try:
        x, y, w, h = (int(v) for v in text.split(","))
        return x, y, w, h
    except ValueError:
        raise argparse.ArgumentTypeError("use x,y,w,h, e.g. 270,190,100,100")


OBJECTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "objects")


def object_folder(name):
    safe = "".join(c for c in name if c.isalnum() or c in "-_").strip()
    if not safe:
        raise ValueError("object name must use letters, digits, - or _")
    return os.path.join(OBJECTS_DIR, safe)


def saved_objects():
    if not os.path.isdir(OBJECTS_DIR):
        return []
    return sorted(n for n in os.listdir(OBJECTS_DIR)
                  if os.path.isfile(os.path.join(OBJECTS_DIR, n, "object.json")))


def base_command(box, pan, target_size, smooth_size, cfg_base, frame_shape):
    """Wheel command (vx m/s, wz deg/s) for the tracked box.

    Turning: the arm points at the object, so the pan angle away from the
    robot's front tells where the object is. Turn toward it; the arm loop then
    unwinds the pan back to the front as the robot turns.
    Driving: compare the object's size with the size when it was selected.
    Smaller = farther away → drive forward. Only when facing it."""
    b = cfg_base
    offset = (pan.goal - pan.forward) * 360.0 / 4096          # deg, + = pan counts up
    wz = 0.0
    if abs(offset) > b["turn_deadband"]:
        excess = offset - math.copysign(b["turn_deadband"], offset)
        wz = b["turn_sign"] * b["turn_gain"] * excess
    vx = 0.0
    ratio = smooth_size / target_size if target_size else 1.0
    if abs(offset) < b["drive_align"]:
        if ratio < 1 - b["size_deadband"]:
            vx = b["drive_gain"] * (1 - ratio)
        elif b["allow_reverse"] and ratio > 1 + b["size_deadband"]:
            vx = -b["drive_gain"] * (ratio - 1)
    return vx, wz, offset, ratio


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=CONFIG_PATH)
    ap.add_argument("--no-arm", action="store_true", help="tracking only, never touch the servos")
    ap.add_argument("--no-wheels", action="store_true", help="never command the wheels")
    ap.add_argument("--pan-only", action="store_true", help="move only the pan joint")
    ap.add_argument("--port", type=int, help="web page port (default from config.json)")
    ap.add_argument("--select", type=parse_box, metavar="X,Y,W,H",
                    help="start tracking this box right away (instead of drawing it)")
    ap.add_argument("--arm-on", action="store_true",
                    help="start with arm motion ON (default: OFF until you press the button)")
    ap.add_argument("--wheels-on", action="store_true",
                    help="start with the wheels ON (needs the arm on; default OFF)")
    ap.add_argument("--approach", type=float, default=1.0, metavar="FACTOR",
                    help="keep the object FACTOR times bigger than when selected "
                         "(e.g. 1.2 = get closer; default 1.0 = keep the distance)")
    ap.add_argument("--object", metavar="NAME",
                    help="find a saved object (objects/NAME) instead of drawing a box")
    ap.add_argument("--duration", type=float, help="quit after this many seconds (testing)")
    ap.add_argument("--graph", action="store_true",
                    help="show a live graph of every motor's current in the terminal "
                         "(a bump shows up as a red spike)")
    ap.add_argument("--browser", action="store_true",
                    help="also open the page in a new browser tab (an already open page "
                         "reconnects by itself, so this is usually not needed)")
    args = ap.parse_args()
    exit_cleanly_on_signals()           # kill / closed terminal → wheels still get stopped

    cfg = load_config(args.config)
    ctrl, bcfg = cfg["control"], cfg["base"]

    # ---- servos (optional) ----------------------------------------------------
    bus, axes, arm_note, base, wheels_note = None, [], "", None, ""
    if args.no_arm:
        arm_note = wheels_note = "started with --no-arm"
    else:
        try:
            bus = Bus()
        except OSError as e:
            arm_note = wheels_note = f"servo port unavailable ({e}) - is tools/teleop.py running?"
        if bus:
            share_currents(bus, cfg, "arm_follow.py")   # for tools/current_graph.py elsewhere
            wanted = [("x", "pan")] + ([] if args.pan_only else [("y", "tilt")])
            try:
                for axis, name in wanted:
                    joint = Joint(bus, name, cfg[name], ctrl["speed"], ctrl["accel"])
                    joint.check()
                    if joint.sign is None:
                        raise RuntimeError(f"{joint}: direction not measured - run calibration/find_directions.py")
                    axes.append((axis, joint))
            except RuntimeError as e:
                arm_note, axes = str(e), []
            if args.no_wheels:
                wheels_note = "started with --no-wheels"
            elif not axes or axes[0][1].name != "pan":
                wheels_note = "wheels need the pan joint"
            elif bcfg["turn_sign"] is None:
                wheels_note = "wheel directions not measured - run calibration/calibrate_base.py"
            else:
                try:
                    base = Base(bus, bcfg)
                    base.check()
                except (RuntimeError, ValueError) as e:
                    wheels_note, base = str(e), None
            if not axes:
                bus.close()
                bus = None
    if arm_note:
        print("Arm control off:", arm_note)
    if wheels_note:
        print("Wheels off:", wheels_note)
    pan = axes[0][1] if axes and axes[0][1].name == "pan" else None
    gripper = None
    if axes and cfg["gripper"]["enabled"]:
        try:
            gripper = Gripper(bus, cfg["gripper"])
            gripper.check()
        except (RuntimeError, ValueError) as e:
            print("Gripper status light off:", e)
            gripper = None

    arm_enabled = wheels_enabled = False

    def set_wheels(on):
        nonlocal wheels_enabled
        if on and (base is None or not arm_enabled):
            return "wheels need the arm ON" if base else "wheels unavailable"
        try:
            if on:
                base.enable()
            elif base and wheels_enabled:
                base.disable()          # stop + wheel power off (they roll freely)
        except (RuntimeError, ConnectionError) as e:
            print("Wheels:", e)
            return f"wheels: {e}"
        wheels_enabled = on
        print("Wheels", "ON" if on else "OFF")
        return f"wheels {'ON' if on else 'OFF'}"

    def set_arm(on):
        nonlocal arm_enabled
        if on and not axes:
            return "arm unavailable"
        if on:
            try:
                for _, joint in axes:
                    joint.hold_here()           # no jump: goal = current position first
            except RuntimeError as e:
                print("Can't turn the arm on:", e)
                return f"arm: {e}"
        else:
            set_wheels(False)                   # wheels depend on the arm pointing at the object
        arm_enabled = on
        print("Arm motion", "ON" if on else "OFF (joints keep holding their position)")
        return f"arm {'ON' if on else 'OFF'}"

    # ---- camera, tracker, web page ------------------------------------------
    def close_servos():
        if base:
            base.close()                        # zero speed + wheel power off
        if bus:
            bus.close()                         # arm keeps holding its position

    try:
        cam = Camera(**cfg["camera"])
    except RuntimeError as e:
        close_servos()
        sys.exit(str(e))
    tc = cfg["tracker"]
    trk = ObjectTracker(tc["type"], tc["scale"], min_similarity=tc["min_similarity"],
                        reacquire_similarity=tc["reacquire_similarity"],
                        confirm=tc["confirm"], max_views=tc["max_views"])

    def load_object(name):
        """Replace the tracked object with a saved one; returns a message."""
        nonlocal target_size, smooth_size
        try:
            model = ObjectModel.load(object_folder(name), max_views=tc["max_views"])
        except (FileNotFoundError, OSError, ValueError) as e:
            return False, f"can't load '{name}': {e}"
        trk.forget()
        trk.model = model
        size = float(sorted(math.sqrt(v.size[0] * v.size[1]) for v in model.views)[len(model.views) // 2])
        smooth_size, target_size = size, size * args.approach
        return True, f"searching for '{name}' ({len(model)} views)"
    try:
        web = WebView(args.port or cfg["web"]["port"]).start()
    except OSError as e:
        cam.release()
        close_servos()
        sys.exit(f"Can't start the web page: {e.strerror} - is another copy running?")

    urls = web.urls() or [f"http://localhost:{web.port}"]
    print("Open in a browser:", "  ".join(urls))
    if args.browser and open_browser(urls[0]):
        print("(opening it in a new browser tab)")
    print("Drag a box around the object, then press 'Arm: ON' (and 'Wheels: ON'). Ctrl+C to quit.")
    if args.arm_on:
        set_arm(True)
    if args.wheels_on:
        set_wheels(True)
    graph = None
    if args.graph:
        if bus:
            graph = graph_from_config(bus, cfg).start()   # only reads the servos
        else:
            print("No current graph: the servos aren't in use (see above)")

    pending = [{"type": "select", "box": args.select}] if args.select else []
    if args.object:
        pending.append({"type": "load", "name": args.object})
    half_w, half_h = cam.width / 2, cam.height / 2
    box, last_box, lost_since = None, None, None
    target_size = smooth_size = None
    message, message_until = "", 0.0
    loop_fps, n_frames, t_fps, t_print = 0.0, 0, time.time(), 0.0
    t_last, ff_left = time.time(), 0.0
    t_search = 0.0
    finding = None          # name of the saved object being searched for ("Find" until "Stop search")
    end_time = time.time() + args.duration if args.duration else None

    try:
        while end_time is None or time.time() < end_time:
            frame = cam.read()
            if frame is None:
                continue
            now = time.time()
            dt, t_last = min(now - t_last, 0.2), now

            # -- commands from the web page (or --select) --
            for cmd in pending + web.commands():
                if cmd["type"] == "select":
                    try:
                        trk.start(frame, cmd["box"])
                        lost_since, last_box = None, None
                        _, _, w0, h0 = cmd["box"]
                        smooth_size = math.sqrt(w0 * h0)
                        target_size = smooth_size * args.approach
                        finding = None
                        message = f"tracking box {cmd['box']}"
                    except ValueError as e:
                        message = f"bad box: {e}"
                elif cmd["type"] == "stop":            # "Stop tracking" or "Stop search"
                    trk.forget()                           # also stop searching
                    last_box = None
                    message = f"stopped searching for '{finding}'" if finding else "tracking stopped"
                    finding = None
                elif cmd["type"] == "add_view":
                    _, message = trk.add_view(frame)
                elif cmd["type"] == "save":
                    if not trk.has_object:
                        message = "nothing to save - draw a box first"
                    else:
                        try:
                            trk.model.save(object_folder(cmd["name"]))
                            message = f"saved '{cmd['name']}' ({len(trk.model)} views)"
                        except (ValueError, OSError) as e:
                            message = f"can't save: {e}"
                elif cmd["type"] == "load":
                    ok, message = load_object(cmd["name"])
                    if ok:                                 # keeps searching until "Stop search"
                        finding, last_box = cmd["name"], None
                elif cmd["type"] == "arm":
                    message = set_arm(cmd["enabled"])
                elif cmd["type"] == "wheels":
                    message = set_wheels(cmd["enabled"])
                message_until = now + 3
            pending = []
            if wheels_enabled and base.link_dropped:          # USB link dropped and came back
                wheels_enabled = False
                message, message_until = "USB link dropped - wheels stopped, turn them on again", now + 10

            # -- feed-forward: when the base turns, counter-rotate the pan by the same
            #    angle, so the turn doesn't swing the camera off the object --
            if wheels_enabled and arm_enabled and base.wz:
                ff_left += (-bcfg["turn_sign"] * base.wz * dt * 4096 / 360
                            * bcfg["turn_feedforward"])
                step = int(ff_left)
                if step:
                    pan.move_by(step)
                    ff_left -= step

            # -- track --
            ex = ey = None
            vx = wz = 0.0
            offset = ratio = None
            box = trk.update(frame) if trk.active else None
            found_again = False
            if box is None and trk.has_object and now - t_search >= tc["search_interval"]:
                t_search = now                         # lost (or not found yet): look everywhere
                box = trk.search(frame)
                if box is not None:
                    found_again = True
                    smooth_size = math.sqrt(box[2] * box[3])
                    message, message_until = f"found it ({trk.found_by})", now + 3
            if box is not None:
                lost_since, last_box = None, box
                x, y, w, h = box
                ex = (x + w / 2 - half_w) / half_w        # -1 (left) .. +1 (right)
                ey = (y + h / 2 - half_h) / half_h        # -1 (top)  .. +1 (bottom)
                smooth_size = 0.7 * smooth_size + 0.3 * math.sqrt(w * h)
                if arm_enabled:
                    for axis, joint in axes:
                        err, half = (ex, half_w) if axis == "x" else (ey, half_h)
                        delta = correction(err, half, joint, ctrl)
                        if delta:
                            joint.move_by(delta)
                if wheels_enabled:
                    vx, wz, offset, ratio = base_command(
                        box, pan, target_size, smooth_size, bcfg, frame.shape)
                    base.drive(vx, wz)
            else:
                if wheels_enabled and (base.vx or base.wz):
                    base.stop()                            # nothing to follow: stop now
                elif wheels_enabled:
                    base.drive(0, 0)                       # keep the watchdog fed
                if trk.active:                             # lost: hold still
                    lost_since = lost_since or now
                    if now - lost_since > ctrl["lost_timeout"]:
                        trk.stop()                         # keep searching with the views
                        last_box = None
                        message, message_until = "object lost - searching for it", now + 5
            if gripper and arm_enabled:
                gripper.show(box is not None)              # closed = tracked, open = lost

            # -- status + overlay --
            n_frames += 1
            if now - t_fps >= 1.0:                         # frames counted over ~1 s
                loop_fps, n_frames, t_fps = n_frames / (now - t_fps), 0, now
            if box is not None:
                state, state_color = "TRACKING", GREEN
            elif trk.active:
                state, state_color = "LOST - holding still, searching", RED
                if trk.reject_reason:
                    message, message_until = trk.reject_reason, now + 2
            elif trk.has_object:
                state, state_color = f"SEARCHING for '{finding}'" if finding else "SEARCHING for the object", RED
            else:
                state, state_color = "draw a box to start", YELLOW
            arm_txt = "ARM ON" if arm_enabled else ("arm off" if axes else "arm unavailable")
            wheel_txt = ("WHEELS ON" if wheels_enabled else
                         "wheels off" if base else "wheels unavailable")
            joints_txt = "  ".join(f"{j.name} {j.goal}" for _, j in axes if j.goal is not None)
            err_txt = f"err x {ex:+.2f} y {ey:+.2f}" if ex is not None else ""
            drive_txt = ""
            if wheels_enabled and offset is not None:
                drive_txt = (f"drive {base.vx:.2f} m/s  turn {base.wz:+.0f} deg/s  "
                             f"(arm {offset:+.0f} deg, size {ratio:.2f})")
            views_txt = f"{len(trk.model)} views" if trk.has_object else ""
            # how much the box looks like the object (0..1); below min_similarity = lost
            match_txt = (f"match {trk.similarity:.2f} (min {trk.min_similarity:.2f})"
                         if box is not None and trk.similarity is not None else "")
            lines = [(f"{state}  |  {arm_txt}  |  {wheel_txt}", state_color),
                     (f"{loop_fps:4.1f} fps  {views_txt}  {match_txt}  {err_txt}", WHITE)]
            for extra in (joints_txt, drive_txt):
                if extra:
                    lines.append((extra, WHITE))
            if message and now < message_until:
                lines.append((message, YELLOW))
            draw_overlay(frame, box if box is not None else last_box,
                         box is None, ctrl["deadzone"], lines)

            text = " | ".join(t for t in (f"{state}", arm_txt, wheel_txt, f"{loop_fps:.1f} fps",
                                          views_txt, match_txt, err_txt, joints_txt, drive_txt) if t)
            web.publish(frame, {
                "text": text, "arm_available": bool(axes), "arm_enabled": arm_enabled,
                "arm_note": arm_note, "wheels_available": base is not None and arm_enabled,
                "wheels_enabled": wheels_enabled,
                "wheels_note": wheels_note or ("turn the arm on first" if base else ""),
                "width": cam.width, "height": cam.height,
                "tracking": box is not None, "box": box,
                "views": len(trk.model), "max_views": tc["max_views"],
                "objects": saved_objects(),
                "gripper": gripper.state if gripper and arm_enabled else None,
                "finding": finding,
            })
            if now - t_print >= 1.0:
                print(text, flush=True)
                t_print = now
    except KeyboardInterrupt:
        pass
    except ConnectionError as e:
        print(f"\n!!! {e}\n!!! If the wheels are still turning, SWITCH OFF THE ROBOT'S POWER.")
    finally:
        if graph:
            graph.stop()                        # before the bus closes
        web.stop()
        cam.release()
        close_servos()
        if bus and (arm_enabled or any(j.goal is not None for _, j in axes)):
            print("Arm is holding its last position (use tools/teleop.py 't' to release).")
        print("Stopped.")


if __name__ == "__main__":
    main()

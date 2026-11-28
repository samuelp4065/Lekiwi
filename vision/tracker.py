#!/usr/bin/env python3
"""
Camera capture and object tracking for the object-following arm.

    from vision.tracker import Camera, ObjectTracker
    with Camera() as cam:
        frame = cam.read()                    # newest frame (BGR NumPy array) or None
        trk = ObjectTracker("CSRT")
        trk.start(frame, (x, y, w, h))        # box you want to follow
        box = trk.update(cam.read())          # (x, y, w, h), or None if lost

Self-test:
    python vision/tracker.py            # camera fps + saves test.jpg
    python vision/tracker.py --bench    # also measures tracker speed on live frames
"""
import argparse
import math
import os
import sys
import threading
import time

import cv2

if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vision.object_model import ObjectModel, hist_similarity, object_hist

ROTATIONS = {
    None: None, 0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}

TRACKERS = {
    "CSRT": cv2.TrackerCSRT_create,   # accurate, handles size changes, ~12 fps full-size on a Pi 4
    "KCF": cv2.TrackerKCF_create,     # much faster, loses the object more easily
}


class Camera:
    """USB camera that always hands out the *newest* frame.

    A background thread reads frames continuously. Without it, frames would
    queue up in the driver while the tracker is busy, and the arm would react
    to where the object *was* a few frames ago.

    Designed for one consumer: read() waits for a frame you haven't seen yet.
    """

    def __init__(self, index=0, width=640, height=480, rotate=None, warmup=0.5):
        if rotate not in ROTATIONS:
            raise ValueError(f"rotate must be one of {sorted(k for k in ROTATIONS if k)} or None")
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open camera {index} (unplugged, or used by another program?)")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.rotate = ROTATIONS[rotate]

        # Real size (the camera may pick a different one than asked for)
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if rotate in (90, 270):
            w, h = h, w
        self.width, self.height = w, h

        self.fps = 0.0                  # measured camera frame rate
        self._cond = threading.Condition()
        self._frame = None
        self._frame_id = 0
        self._seen_id = 0
        self._running = True
        self._thread = threading.Thread(target=self._reader, name="camera", daemon=True)
        self._thread.start()

        if self.read(timeout=3.0) is None:
            self.release()
            raise RuntimeError(f"Camera {index} opened but sends no frames")
        time.sleep(warmup)              # let exposure / white balance settle

    def _reader(self):
        last = None
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            if self.rotate is not None:
                frame = cv2.rotate(frame, self.rotate)
            now = time.time()
            if last is not None:
                inst = 1.0 / max(now - last, 1e-6)
                self.fps = inst if self.fps == 0 else 0.9 * self.fps + 0.1 * inst
            last = now
            with self._cond:
                self._frame = frame          # new array each time, never modified here
                self._frame_id += 1
                self._cond.notify_all()

    def read(self, timeout=1.0):
        """Wait for a frame newer than the last one returned. None on timeout."""
        with self._cond:
            got = self._cond.wait_for(
                lambda: self._frame_id != self._seen_id or not self._running, timeout)
            if not got or self._frame is None or not self._running:
                return None
            self._seen_id = self._frame_id
            return self._frame

    def release(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self.cap.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.release()


def clip_box(box, frame_shape):
    """Clip (x, y, w, h) to the image. Returns ints; w/h may become 0."""
    fh, fw = frame_shape[:2]
    x, y, w, h = box
    x0, y0 = max(0, int(round(x))), max(0, int(round(y)))
    x1, y1 = min(fw, int(round(x + w))), min(fh, int(round(y + h)))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


class ObjectTracker:
    """Follows one object you mark with a box, and finds it again when lost.

    Tracking runs on a downscaled copy of the frame (scale=0.5 → 4x fewer
    pixels → much faster); boxes going in and out are in full-size pixels.

    Drift protection: CSRT always returns *some* box, even after sliding onto
    the background (e.g. during motion blur). Each new box is checked against
    the object's saved views (colors) and against the previous box; a box that
    no longer looks like the object, jumps, or suddenly changes size counts as
    lost (update() returns None; reject_reason says why).

    Views: the box you draw is view 1. add_view() saves more (other angles),
    which makes the check more forgiving when the object turns, and lets
    search() recognize it again anywhere in the frame (see object_model.py).
    """

    def __init__(self, kind="CSRT", scale=0.5, min_size=24, min_similarity=0.45,
                 reacquire_similarity=0.6, confirm=2, max_views=12,
                 max_jump=0.8, max_resize=1.25):
        kind = kind.upper()
        if kind not in TRACKERS:
            raise ValueError(f"tracker must be one of {list(TRACKERS)}")
        self.kind = kind
        self.base_scale = float(scale)
        self.min_size = min_size
        self.min_similarity = min_similarity   # keep tracking above this (0..1)
        self.reacquire_similarity = reacquire_similarity   # re-find only above this
        self.confirm = confirm                 # sightings in a row needed to re-find
        self.max_jump = max_jump               # max move per frame, in box sizes
        self.max_resize = max_resize           # max size change per frame (factor)
        self.model = ObjectModel(max_views=max_views)
        self.scale = 1.0
        self.similarity = None
        self.reject_reason = ""
        self.found_by = ""                     # how search() last found it
        self._tracker = None
        self._recent = None                    # slowly adapting colors of the tracked box
        self._last = None
        self._misses = 0
        self._candidate = None
        self._sightings = 0

    @property
    def active(self):
        return self._tracker is not None

    @property
    def has_object(self):
        """True while there is an object to track or search for."""
        return len(self.model) > 0

    def start(self, frame, box, new_object=True):
        """Start tracking box. new_object=False keeps the saved views (re-found)."""
        x, y, w, h = clip_box(box, frame.shape)
        if w < 8 or h < 8:
            raise ValueError(f"box too small after clipping: {(x, y, w, h)}")
        s = self.base_scale
        if min(w, h) * s < self.min_size:             # keep small objects detailed
            s = min(1.0, self.min_size / min(w, h))
        self.scale = s
        self._tracker = TRACKERS[self.kind]()
        self._tracker.init(self._resize(frame),
                           tuple(int(round(v * s)) for v in (x, y, w, h)))
        if new_object:
            self.model.reset()
            self.model.add_view(frame, (x, y, w, h), force=True)
        self._recent = object_hist(frame, (x, y, w, h))
        self._last, self._misses = (x, y, w, h), 0
        self._candidate, self._sightings = None, 0
        self.similarity, self.reject_reason = 1.0, ""

    def update(self, frame):
        """New box (x, y, w, h) in full-size pixels, or None if the object is lost."""
        if self._tracker is None:
            return None
        ok, b = self._tracker.update(self._resize(frame))
        box = clip_box([v / self.scale for v in b], frame.shape) if ok else None
        reason = "tracker lost it" if box is None or box[2] < 4 or box[3] < 4 \
            else self._check(frame, box)
        if reason:
            self.reject_reason = reason
            self._misses += 1
            return None
        self.reject_reason = ""
        self._last, self._misses = box, 0
        return box

    def add_view(self, frame):
        """Save the currently tracked box as another view. Returns (added, message)."""
        if not self.active or self._misses or self._last is None:
            return False, "nothing tracked right now"
        return self.model.add_view(frame, self._last)

    def search(self, frame):
        """Look for the object anywhere in the frame. After `confirm` sightings in
        a row at about the same place, tracking restarts there. Returns the box
        when tracking restarted, else None."""
        if not self.has_object:
            return None
        found = self.model.find(frame, self.reacquire_similarity)
        if found is None:
            self._candidate, self._sightings = None, 0
            return None
        box, sim, method = found
        if self._candidate is not None and _near(box, self._candidate):
            self._sightings += 1
        else:
            self._sightings = 1
        self._candidate = box
        if self._sightings < self.confirm:
            return None
        self.start(frame, box, new_object=False)
        self.found_by = f"{method}, similarity {sim:.2f}"
        return box

    def stop(self):
        """Stop tracking but remember the object (search() can still find it)."""
        self._tracker = None
        self.similarity = None

    def forget(self):
        """Stop tracking and forget the object's views."""
        self.stop()
        self.model.reset()
        self._candidate, self._sightings = None, 0

    def _check(self, frame, box):
        colors = object_hist(frame, box)
        saved = max(hist_similarity(colors, v.hist) for v in self.model.views)
        self.similarity = max(saved, hist_similarity(colors, self._recent))
        needed = self.min_similarity + (0.1 if self._misses else 0.0)   # stricter to re-accept
        if self.similarity < needed:
            return f"doesn't look like the object any more (similarity {self.similarity:.2f})"
        if self._misses == 0:                         # compare with the previous frame
            x, y, w, h = box
            lx, ly, lw, lh = self._last
            jump = math.hypot((x + w / 2) - (lx + lw / 2), (y + h / 2) - (ly + lh / 2))
            if jump > self.max_jump * max(lw, lh):
                return f"jumped {jump:.0f} px in one frame"
            grow = math.sqrt((w * h) / (lw * lh))
            if not 1 / self.max_resize <= grow <= self.max_resize:
                return f"size changed x{grow:.2f} in one frame"
        if saved > 0.55:                              # adapt slowly, anchored to saved views
            self._recent = 0.95 * self._recent + 0.05 * colors
        return ""

    def _resize(self, frame):
        if self.scale == 1.0:
            return frame
        return cv2.resize(frame, None, fx=self.scale, fy=self.scale,
                          interpolation=cv2.INTER_AREA)


def _near(a, b):
    """Two boxes at about the same place (centers within half a box size)."""
    ax, ay = a[0] + a[2] / 2, a[1] + a[3] / 2
    bx, by = b[0] + b[2] / 2, b[1] + b[3] / 2
    return math.hypot(ax - bx, ay - by) < 0.5 * max(b[2], b[3])


def _self_test(args):
    with Camera(args.index) as cam:
        print(f"Camera {args.index}: {cam.width}x{cam.height}")
        n, t0 = 0, time.time()
        while time.time() - t0 < 2.0:
            frame = cam.read()
            if frame is not None:
                n += 1
        print(f"Camera delivers {n / (time.time() - t0):.1f} fps")
        cv2.imwrite("test.jpg", frame)
        print("Saved test.jpg")

        if args.bench:
            box = (cam.width // 2 - 50, cam.height // 2 - 50, 100, 100)
            for kind, scale in [("CSRT", 1.0), ("CSRT", 0.5), ("KCF", 1.0), ("KCF", 0.5)]:
                trk = ObjectTracker(kind, scale)
                trk.start(cam.read(), box)
                frames = [cam.read() for _ in range(20)]
                t = time.time()
                for f in frames:
                    trk.update(f)
                print(f"{kind:4s} scale {scale}: {len(frames) / (time.time() - t):5.1f} fps (100x100 box)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Camera and tracker self-test")
    ap.add_argument("--index", type=int, default=0)
    ap.add_argument("--bench", action="store_true", help="also benchmark trackers")
    _self_test(ap.parse_args())

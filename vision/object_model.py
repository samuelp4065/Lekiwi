"""
What an object looks like, from several angles - so it can be recognized again.

    model = ObjectModel()
    model.add_view(frame, box)            # snapshot of the object (add more from other angles)
    model.similarity(frame, box)          # 0..1: how much a box looks like the object
    found = model.find(frame, 0.6)        # search a whole frame: (box, similarity, method) or None
    model.save("objects/mug"); model = ObjectModel.load("objects/mug")

Two ways of finding it, because objects differ:
  - textured objects (print, patterns): SIFT feature matching against every view.
    Finds the object even when it is turned, closer or farther away.
  - plain objects (a black caster, a one-color ball): no features to match, so
    search by color instead - colors that are common in the object but rare in
    the rest of the frame (a "ratio histogram"), at a few box sizes.
Every candidate is then checked against the saved views' colors before it's accepted.

Colors are compared as "object colors": colors that are more common in the middle of
the box than in the whole band around it. Background (wall, floor) and the hand
holding an object continue outside the box, so they drop out, and a bracket held in
your hand matches the same bracket lying on the floor.
"""
import json
import os

import cv2
import numpy as np

HIST_BINS = [12, 6, 8]                       # hue x saturation x brightness
HIST_RANGES = [0, 180, 0, 256, 0, 256]
MIN_FEATURES = 8                             # matches needed to trust a feature match

_sift = cv2.SIFT_create()
_matcher = cv2.BFMatcher(cv2.NORM_L2)


CORE = 0.7                                   # use the middle 70% of a box for its colors


def core(img, frac=CORE):
    """Middle part of a picture: hand-drawn boxes include background at the edges."""
    h, w = img.shape[:2]
    dy, dx = int(h * (1 - frac) / 2), int(w * (1 - frac) / 2)
    return img[dy:h - dy, dx:w - dx] if h - 2 * dy >= 4 and w - 2 * dx >= 4 else img


def color_hist(bgr):
    """Normalized HSV color histogram (sums to 1) of the middle of the picture."""
    hsv = cv2.cvtColor(core(bgr), cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1, 2], None, HIST_BINS, HIST_RANGES)
    return cv2.normalize(hist, hist, 1, 0, cv2.NORM_L1)


def hist_similarity(a, b):
    """1 = same colors, 0 = nothing in common (1 - Bhattacharyya distance)."""
    return 1.0 - cv2.compareHist(a, b, cv2.HISTCMP_BHATTACHARYYA)


def crop(frame, box):
    x, y, w, h = box
    return frame[y:y + h, x:x + w]


def clip(box, shape):
    fh, fw = shape[:2]
    x, y, w, h = box
    x0, y0 = max(0, int(round(x))), max(0, int(round(y)))
    x1, y1 = min(fw, int(round(x + w))), min(fh, int(round(y + h)))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


def _bin_index(hsv):
    """Histogram bin of every pixel (same bins as color_hist), for direct lookup.
    (Done in NumPy: cv2.calcBackProject gave wrong results with 3 channels here.)"""
    h = (hsv[..., 0].astype(np.int32) * HIST_BINS[0]) // 180
    s = (hsv[..., 1].astype(np.int32) * HIST_BINS[1]) // 256
    v = (hsv[..., 2].astype(np.int32) * HIST_BINS[2]) // 256
    return np.minimum(h, HIST_BINS[0] - 1), s, v


RING = 0.5            # the surroundings: a band this many box widths/heights around the box
MIN_OBJECT = 0.25     # if less of the middle stands out than this, use all the box's colors


def _object_pixels(frame, box, hsv=None):
    """HSV of the middle of the box, and which of its pixels belong to the object:
    those whose color is more common there than in the whole band around the box
    (which is ~6x bigger). Mask None = use every pixel - when nothing is around the box,
    or the box doesn't stand out from its surroundings. hsv: the frame in HSV, if known."""
    x, y, w, h = clip(box, frame.shape)
    ox, oy = int(w * RING), int(h * RING)
    X, Y, W, H = clip((x - ox, y - oy, w + 2 * ox, h + 2 * oy), frame.shape)
    around = (hsv[Y:Y + H, X:X + W] if hsv is not None
              else cv2.cvtColor(frame[Y:Y + H, X:X + W], cv2.COLOR_BGR2HSV))
    mid = core(around[y - Y:y - Y + h, x - X:x - X + w])
    if w < 4 or h < 4:
        return mid, None
    ring = np.full((H, W), 255, np.uint8)
    ring[y - Y:y - Y + h, x - X:x - X + w] = 0                 # the band = around minus the box
    if cv2.countNonZero(ring) < mid.shape[0] * mid.shape[1]:   # box (nearly) fills the frame
        return mid, None
    inside = cv2.calcHist([mid], [0, 1, 2], None, HIST_BINS, HIST_RANGES)
    outside = cv2.calcHist([around], [0, 1, 2], ring, HIST_BINS, HIST_RANGES)
    mask = (inside > outside)[_bin_index(mid)]                 # pixel counts, not shares
    if mask.mean() < MIN_OBJECT:
        return mid, None
    return mid, mask.astype(np.uint8) * 255


def object_mask(frame, box):
    """Mask of the object's pixels in core(crop(frame, box)), or None for all of them."""
    return _object_pixels(frame, box)[1]


def object_hist(frame, box, hsv=None):
    """Object colors of a box in a frame: its colors without those of its surroundings."""
    mid, mask = _object_pixels(frame, box, hsv)
    hist = cv2.calcHist([mid], [0, 1, 2], mask, HIST_BINS, HIST_RANGES)
    return cv2.normalize(hist, hist, 1, 0, cv2.NORM_L1)


def masked_hist(bgr, mask):
    """Like color_hist, but only the pixels in mask (for core(bgr)); mask None = all."""
    hsv = cv2.cvtColor(core(bgr), cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1, 2], mask, HIST_BINS, HIST_RANGES)
    return cv2.normalize(hist, hist, 1, 0, cv2.NORM_L1)


class View:
    """One snapshot of the object: its picture, colors and SIFT features.
    mask: which pixels of its middle are the object (see object_mask); None = all."""

    def __init__(self, image, mask=None):
        self.image = image
        if mask is not None and mask.shape != core(image).shape[:2]:
            mask = None
        self.mask = mask
        self.hist = masked_hist(image, mask)      # object colors: used for recognizing it
        self.all_colors = color_hist(image)       # everything in the box: for "already saved?"
        self.size = (image.shape[1], image.shape[0])
        kp, des = _sift.detectAndCompute(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), None)
        self.points = np.float32([k.pt for k in kp]).reshape(-1, 2)
        self.descriptors = des if des is not None and len(kp) >= MIN_FEATURES else None

    @property
    def textured(self):
        return self.descriptors is not None


class ObjectModel:
    def __init__(self, max_views=12, same_view=0.92):
        self.views = []
        self.max_views = max_views
        self.same_view = same_view           # a new view this similar to a saved one is skipped

    def __len__(self):
        return len(self.views)

    def reset(self):
        self.views = []

    # ---- building it ----------------------------------------------------------
    def add_view(self, frame, box, force=False):
        """Save a snapshot of the box. Returns (added, message)."""
        box = clip(box, frame.shape)
        if box[2] < 12 or box[3] < 12:
            return False, "box too small"
        view = View(crop(frame, box).copy(), object_mask(frame, box))
        if self.views and not force:
            closest = max(hist_similarity(view.all_colors, v.all_colors) for v in self.views)
            if closest > self.same_view:
                return False, f"looks like a view already saved ({closest:.2f}) - turn the object more"
        if len(self.views) >= self.max_views:
            # drop the view most similar to the others (never the first one you drew)
            def redundancy(i):
                return max(hist_similarity(self.views[i].all_colors, v.all_colors)
                           for j, v in enumerate(self.views) if j != i)
            del self.views[max(range(1, len(self.views)), key=redundancy)]
        self.views.append(view)
        kind = "with features" if view.textured else "plain (color only)"
        part = f", object = {100 * (view.mask > 0).mean():.0f}% of the box" if view.mask is not None else ""
        return True, f"view {len(self.views)} saved, {kind}{part}"

    # ---- using it --------------------------------------------------------------
    def similarity(self, frame, box, hsv=None):
        """How much the box looks like the object: best match over all views."""
        box = clip(box, frame.shape)
        if not self.views or box[2] < 4 or box[3] < 4:
            return 0.0
        h = object_hist(frame, box, hsv)
        return max(hist_similarity(h, v.hist) for v in self.views)

    def find(self, frame, min_similarity):
        """Search the whole frame. Returns (box, similarity, method) or None."""
        if not self.views:
            return None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)          # once, for all candidates
        candidates = self._feature_candidates(frame) + self._color_candidates(frame, hsv)
        best = None
        for box, method in candidates:
            sim = self.similarity(frame, box, hsv)
            if sim >= min_similarity and (best is None or sim > best[1]):
                best = (box, sim, method)
        return best

    def _feature_candidates(self, frame):
        textured = [v for v in self.views if v.textured]
        if not textured:
            return []
        kp, des = _sift.detectAndCompute(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), None)
        if des is None or len(kp) < MIN_FEATURES:
            return []
        frame_pts = np.float32([k.pt for k in kp])
        out = []
        for v in textured:
            pairs = _matcher.knnMatch(v.descriptors, des, k=2)
            good = [m for m, n in (p for p in pairs if len(p) == 2) if m.distance < 0.75 * n.distance]
            if len(good) < MIN_FEATURES:
                continue
            src = v.points[[m.queryIdx for m in good]]
            dst = frame_pts[[m.trainIdx for m in good]]
            M, inliers = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC,
                                                     ransacReprojThreshold=5.0)
            if M is None or inliers is None or inliers.sum() < MIN_FEATURES:
                continue
            scale = float(np.hypot(M[0, 0], M[1, 0]))
            if not 0.3 < scale < 3.0:
                continue
            w, h = v.size
            corners = np.float32([[0, 0], [w, 0], [w, h], [0, h]]) @ M[:, :2].T + M[:, 2]
            (x0, y0), (x1, y1) = corners.min(0), corners.max(0)
            box = clip((x0, y0, x1 - x0, y1 - y0), frame.shape)
            if box[2] >= 12 and box[3] >= 12:
                out.append((box, "features"))
        return out

    def _color_candidates(self, frame, hsv=None):
        if hsv is None:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        obj = sum(v.hist for v in self.views) / len(self.views)
        scene = cv2.calcHist([hsv], [0, 1, 2], None, HIST_BINS, HIST_RANGES)
        scene = scene / max(float(scene.sum()), 1.0)
        # colors frequent in the object but rare in the scene stand out
        ratio = np.minimum(obj / (scene + 1e-6), 1.0).astype(np.float32)
        likely = ratio[_bin_index(hsv)]           # per pixel: how object-like its color is
        mw = float(np.median([v.size[0] for v in self.views]))
        mh = float(np.median([v.size[1] for v in self.views]))
        mask = (likely > 0.5).astype(np.uint8)
        out = []
        for scale in (0.5, 0.75, 1.0, 1.5, 2.0):               # nearer or farther than the views
            w, h = max(12, int(mw * scale)), max(12, int(mh * scale))
            if w >= frame.shape[1] or h >= frame.shape[0]:
                continue
            score = cv2.boxFilter(likely, -1, (w, h))          # share of object-colored pixels
            _, peak, _, (cx, cy) = cv2.minMaxLoc(score)
            if peak > 0.3:
                out.append((self._fit(mask, cx, cy, w, h, frame.shape), "color"))
        # also the biggest object-colored blobs, whatever their size or shape
        # (far away, or turned so it's shaped differently from the saved views)
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in 1 + np.argsort(stats[1:, cv2.CC_STAT_AREA])[::-1][:3]:
            bx, by, bw, bh, area = stats[i]
            if area >= 100 and 8 <= bw <= 2.5 * mw and 8 <= bh <= 2.5 * mh:   # not bigger than
                                                                              # the largest window
                m = 0.1                                        # small margin, like a hand-drawn box
                out.append((clip((bx - m * bw, by - m * bh, bw * (1 + 2 * m), bh * (1 + 2 * m)),
                                 frame.shape), "color"))
        return out

    @staticmethod
    def _fit(mask, cx, cy, w, h, shape):
        """Shrink/grow the search window to the object-colored blob at its center."""
        x0, y0, ww, wh = clip((cx - w, cy - h, 2 * w, 2 * h), shape)
        sub = mask[y0:y0 + wh, x0:x0 + ww]
        n, labels, stats, _ = cv2.connectedComponentsWithStats(sub, connectivity=8)
        if n <= 1:
            return clip((cx - w / 2, cy - h / 2, w, h), shape)
        lab = labels[min(cy - y0, wh - 1), min(cx - x0, ww - 1)]
        if lab == 0:                                           # center not on the blob: biggest one
            lab = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        bx, by, bw, bh, area = stats[lab]
        if area < 50:
            return clip((cx - w / 2, cy - h / 2, w, h), shape)
        m = 0.1                                                # small margin, like a hand-drawn box
        return clip((x0 + bx - m * bw, y0 + by - m * bh, bw * (1 + 2 * m), bh * (1 + 2 * m)), shape)

    # ---- saving ----------------------------------------------------------------
    def save(self, folder):
        os.makedirs(folder, exist_ok=True)
        for old in os.listdir(folder):
            if old.startswith(("view_", "mask_")) and old.endswith(".png"):
                os.remove(os.path.join(folder, old))
        for i, v in enumerate(self.views):
            cv2.imwrite(os.path.join(folder, f"view_{i:02d}.png"), v.image)
            if v.mask is not None:                 # white = object pixels (middle of the box)
                cv2.imwrite(os.path.join(folder, f"mask_{i:02d}.png"), v.mask)
        with open(os.path.join(folder, "object.json"), "w") as f:
            json.dump({"views": len(self.views)}, f)

    @classmethod
    def load(cls, folder, **kwargs):
        model = cls(**kwargs)
        names = sorted(n for n in os.listdir(folder) if n.startswith("view_") and n.endswith(".png"))
        for name in names:
            img = cv2.imread(os.path.join(folder, name))
            if img is not None:
                mask_path = os.path.join(folder, name.replace("view_", "mask_"))
                mask = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE) if os.path.exists(mask_path) else None
                model.views.append(View(img, mask))
        if not model.views:
            raise FileNotFoundError(f"no views found in {folder}")
        return model

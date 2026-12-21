"""Measuring a servo horn's angle from camera frames. Pure image analysis: no hardware.

Frames are RGB float arrays, shape (height, width, 3), values 0-255.
"""

import math
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage


@dataclass(frozen=True)
class MarkerSpec:
    """What the horn's marker looks like.

    kind "pair": two opposite marks (e.g. on a disk); the angle repeats every 180 deg.
    kind "flag": one flag or horn arm; the angle repeats every 360 deg.
    kind "arms": a horn with `arms` evenly spaced arms (a cross is 4, a star 3);
                 the angle repeats every 360/arms deg.
    """
    kind: str = "flag"
    color: str = "white"   # "white" or "green"
    white: float = 185     # brightness a white marker pixel must exceed
    green: float = 30      # how much greener than red/blue a green pixel must be
    arms: int = 4          # number of arms, for kind "arms"

    @property
    def period(self):
        return {"pair": 180, "arms": 360 / self.arms}.get(self.kind, 360)

    @property
    def symmetry(self):
        """How many times the angle repeats in a turn."""
        return round(360 / self.period)

    def mask(self, img):
        """Pixels that look like the marker."""
        r, g, b = img[..., 0], img[..., 1], img[..., 2]
        if self.color == "green":
            # Clearly greener than red and blue: wood is orange, labels red/white.
            return (g - np.maximum(r, b) > self.green) & (g > 50)
        grey = img.mean(2)
        sat = img.max(2) - img.min(2)
        # Bright enough to beat the desk, or much brighter than its surroundings
        # (thin white marks on a black horn are dimmer than the brightest wood).
        # The saturation limit only drops strongly coloured things like a red label.
        local = ndimage.uniform_filter(grey, 31)
        return ((grey > self.white) | ((grey - local > 50) & (grey > 100))) & (sat < 70)


@dataclass
class ShaftLocation:
    center: tuple          # (x, y) pixels
    radius: float          # how far the marker reaches, with a margin
    static: np.ndarray     # marker-like pixels that never move (labels etc.), to ignore
    centroids: list        # the marker's centre in each frame, for the debug image


class LocateError(RuntimeError):
    pass


def wrap_near(angle, reference, period):
    """The equivalent of `angle` (mod period) closest to `reference`."""
    return reference + ((angle - reference + period / 2) % period - period / 2)


def find_shaft(frames, spec):
    """Find the output shaft from frames taken at different servo positions.

    The frames should span a decent arc (e.g. 1100-1900 us) in several steps.
    Whatever moves between them is the marker.
    """
    masks = [spec.mask(f) for f in frames]
    h, w = masks[0].shape
    ys, xs = np.mgrid[:h, :w]
    # Things marker-like in every frame (labels, screws, a shiny plate) don't
    # move, so drop them before choosing what moved, or a horn touching one
    # in some frame would be taken together with it. A horn with 3+ arms
    # keeps them: its hub is in every frame and is how its shaft is found.
    if not (spec.kind == "arms" and spec.arms >= 3):
        always = ndimage.binary_dilation(np.logical_and.reduce(masks), iterations=3)
        candidates = [m & ~always for m in masks]
    else:
        candidates = masks
    chosen = []
    for k, mask in enumerate(candidates):
        # Compare with the frame that differs most (for a symmetric horn, the
        # furthest position can look the same as this one).
        changed = max((mask & ~o for o in candidates), key=np.count_nonzero)
        labels, n = ndimage.label(mask)
        if n == 0:
            raise LocateError("no marker-coloured pixels in view; check the colour setting and lighting")
        overlap = ndimage.sum(changed, labels, range(1, n + 1))
        order = [int(i) + 1 for i in np.argsort(overlap)[::-1] if overlap[i] >= 30]
        keep = order[:2 if spec.kind == "pair" else 1]
        if not keep:
            raise LocateError("couldn't see anything move; is the right servo connected and in view?")
        if spec.kind == "pair" and len(keep) < 2:
            raise LocateError("expected two moving marks but found one; try kind 'flag', "
                              "or check the marks are visible")
        chosen.append(np.isin(labels, keep))
    cents = np.array([(xs[m].mean(), ys[m].mean()) for m in chosen])
    if spec.kind == "pair":
        cx, cy = _lines_meeting_point(chosen, cents, xs, ys)
    elif spec.kind == "arms" and spec.arms == 2:
        cx, cy = _lines_meeting_point(chosen, cents, xs, ys)  # a bar: a line through the shaft
    elif spec.kind == "arms":
        cx, cy = _hub_centre(chosen)
    else:
        try:
            cx, cy = _circle_centre(cents)
        except LocateError as e:
            # Part of the flag was hidden in some frames (where it lay over a
            # static object), which moves its centre. Use the hub, or the arm's axis.
            try:
                cx, cy = _attached_hub_centre(masks, chosen)
            except LocateError:
                try:
                    cx, cy = _lines_meeting_point(chosen, cents, xs, ys)
                except LocateError:
                    raise e from None
    reach = max(float(np.hypot(xs[m] - cx, ys[m] - cy).max()) for m in chosen)
    # Static: marker-like things that never move (labels, screws), to ignore.
    # Anything in every frame counts, even if it touched the horn in some
    # frames, except the hub, which is always there too.
    away_from_hub = np.hypot(xs - cx, ys - cy) > 0.3 * reach
    static = (np.logical_and.reduce([m & ~c for m, c in zip(masks, chosen)])
              | (np.logical_and.reduce(masks) & away_from_hub))
    return ShaftLocation(center=(float(cx), float(cy)), radius=reach * 1.2 + 10,
                         static=ndimage.binary_dilation(static, iterations=3),
                         centroids=[tuple(c) for c in cents])


def _lines_meeting_point(chosen, cents, xs, ys):
    """Both marks lie on a line through the shaft in every frame (even if one
    mark is longer), so the shaft is where those lines cross."""
    axes = []
    M = np.zeros((2, 2))
    v = np.zeros(2)
    for m, c in zip(chosen, cents):
        pts = np.column_stack([xs[m] - c[0], ys[m] - c[1]])
        axis = np.linalg.eigh(pts.T @ pts)[1][:, -1]
        P = np.eye(2) - np.outer(axis, axis)  # projects onto the line's normal
        M += P
        v += P @ c
        axes.append(axis)
    centre = np.linalg.solve(M, v)
    miss = max(float(np.linalg.norm((np.eye(2) - np.outer(a, a)) @ (centre - c)))
               for a, c in zip(axes, cents))
    if miss > 12:
        raise LocateError(f"the marks' lines don't meet at one point (off by {miss:.0f} px)")
    return centre


def _hub_centre(chosen):
    """A symmetric horn's centre hardly moves, so a circle fit can't find the
    shaft. The arms sweep across the frames; only the hub stays covered in all
    of them."""
    # Fill holes first, so a screw head in the middle counts as hub.
    hub = np.logical_and.reduce([ndimage.binary_fill_holes(m) for m in chosen])
    labels, n = ndimage.label(hub)
    if n == 0:
        raise LocateError("no part of the horn stayed put; is it a horn with arms round a hub?")
    sizes = ndimage.sum(hub, labels, range(1, n + 1))
    biggest = labels == int(np.argmax(sizes)) + 1
    if sizes.max() < 20:
        raise LocateError("couldn't find the horn's hub; is the horn fixed to the shaft?")
    cy, cx = ndimage.center_of_mass(biggest)
    return cx, cy


def _circle_centre(points):
    """A flag's centre swings round the shaft: fit a circle through it."""
    points = np.asarray(points, dtype=float)
    A = np.column_stack([points[:, 0], points[:, 1], np.ones(len(points))])
    D, E, F = np.linalg.lstsq(A, -(points[:, 0] ** 2 + points[:, 1] ** 2), rcond=None)[0]
    cx, cy = -D / 2, -E / 2
    rad = math.sqrt(max(cx ** 2 + cy ** 2 - F, 0))
    error = np.abs(np.hypot(points[:, 0] - cx, points[:, 1] - cy) - rad).max()
    if not 5 < rad < 300 or error > 8:
        raise LocateError(f"couldn't fit the flag's rotation (radius {rad:.0f} px, "
                          f"error {error:.0f} px); is the marker clearly visible?")
    return cx, cy


def _attached_hub_centre(masks, chosen):
    """The centre of the part that's in every frame and touches the moving
    arm in every frame: the horn's hub. Static objects the arm passes over
    touch it in only some frames."""
    always = np.logical_and.reduce(masks)
    labels, n = ndimage.label(always)
    near = [ndimage.binary_dilation(c, iterations=4) for c in chosen]
    hubs = [i for i in range(1, n + 1)
            if all((near_c & (labels == i)).any() for near_c in near)]
    if not hubs:
        raise LocateError("no hub found")
    hub = ndimage.binary_fill_holes(np.isin(labels, hubs))
    cy, cx = ndimage.center_of_mass(hub)
    return cx, cy


def draw_location(frame, loc):
    """The frame with the found shaft and marker reach drawn on, for checking."""
    img = Image.fromarray(frame.astype(np.uint8))
    d = ImageDraw.Draw(img)
    (cx, cy), r = loc.center, loc.radius
    d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=(255, 0, 255), width=2)
    d.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(255, 0, 255))
    for x, y in loc.centroids:
        d.ellipse([x - 3, y - 3, x + 3, y + 3], outline=(0, 200, 255), width=2)
    return img


class AngleMeter:
    """Measures the horn angle in degrees around a known shaft position.

    Readings are unwrapped against the previous one, so the angle can pass
    180/360 deg as long as it's measured in small steps. Set `last` to change
    the reference.
    """

    def __init__(self, spec, center, radius, static=None):
        self.spec = spec
        self.cx, self.cy = center
        self.radius = radius
        self.static = static  # set from the first frame if not given
        self.last = None

    def raw(self, img):
        """The marker's angle in one frame (not unwrapped), or None if not found."""
        h, w = img.shape[:2]
        ys, xs = np.mgrid[:h, :w]
        r = np.hypot(xs - self.cx, ys - self.cy)
        mask = self.spec.mask(img) & (r < self.radius)
        if self.spec.kind == "pair":
            mask &= r > self.radius * 0.4
        if self.static is not None:
            mask &= ~self.static
        if self.spec.kind == "arms":
            outer = r > self.radius * 0.3  # the hub says nothing about the angle
        labels, n = ndimage.label(mask)
        if n == 0:
            return None
        sizes = ndimage.sum(mask, labels, range(1, n + 1))
        if self.spec.kind == "pair":
            keep = [i + 1 for i in np.argsort(sizes)[-2:] if sizes[i] > 40]
        else:
            # A flag is fixed to the shaft: only count shapes that reach it.
            near = set(np.unique(labels[(r < 30) & mask])) - {0}
            candidates = [i for i in near if sizes[i - 1] > 80]
            keep = [max(candidates, key=lambda i: sizes[i - 1])] if candidates else []
        if not keep:
            return None
        marker = np.isin(labels, keep)
        if self.spec.kind == "arms":
            marker_for_angle = marker & outer
        else:
            marker_for_angle = marker
        if self.static is None:
            # Remember everything else marker-like in view, slightly enlarged,
            # so it can't merge with the marker when they overlap.
            self.static = ndimage.binary_dilation(mask & ~marker, iterations=3)
        if not marker_for_angle.any():
            return None
        theta = np.arctan2(ys[marker_for_angle] - self.cy, xs[marker_for_angle] - self.cx)
        # With n-fold symmetry every arm gives the same angle times n.
        n = self.spec.symmetry
        return math.degrees(math.atan2(np.sin(n * theta).sum(), np.cos(n * theta).sum()) / n)

    def measure(self, frames, max_jump=None):
        """Median angle over the frames, unwrapped against the last reading.

        Returns None (keeping the last reading) if the marker isn't found, the
        frames disagree, or the angle moved further than max_jump.
        """
        period = self.spec.period
        values = [v for v in (self.raw(f) for f in frames) if v is not None]
        if not values:
            return None
        values = [wrap_near(v, values[0], period) for v in values]
        if max(values) - min(values) > 15:
            return None
        angle = float(np.median(values))
        if self.last is not None:
            angle = wrap_near(angle, self.last, period)
            if max_jump is not None and abs(angle - self.last) > max_jump:
                return None
        self.last = angle
        return angle

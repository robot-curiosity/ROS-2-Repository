"""Simplified Curiosity frame as boxes (M6, SIM ONLY, pure numpy, no MuJoCo).

Everything here is the agent's simplification from ``docs/ROBOT_GEOMETRY.md``
and ``STATE.md`` (CAD V16-18, not measured). What is a CAD number and what is
an assumption is written next to each value. TODO: Bryan to measure the
assumed ones (rail height above all) and replace them.

Frame: x forward, y left, z up from the FLOOR (the grasp_bench world frame).

* Bin: a 420 mm cube of 15 x 15 mm extrusion bars (STATE.md: "box of 420 mm
  REV 1515 extrusions that doubles as the trash bin"), centred on base_link in
  x and y. Assumption: bars only on the 12 edges, open faces between them,
  bottom edge at the ground clearance (0.025 m, ROBOT_GEOMETRY.md).
* Front rail: the top bar at x = ``rail_x`` (default +0.21 m, the cube centred
  on base_link). The CAD notes do not say where the bin sits: with the arm
  base at 0.267 m and the pan limit +-110 degrees the bag mouth is out of
  reach at 0.21 (see RESULTS.md M6), so the study also runs ``rail_x`` 0.30,
  an ILLUSTRATIVE layout that is not from the CAD. Its top is ``rail_top_z``. ASSUMED:
  the CAD notes give no rail height. The study sweeps it.
* Hoop: optional ring ``hoop_rise`` above the rim (default 0 = not modelled,
  the CAD has no hoop height).
* Shelf: 0.124 m (y) x 0.115 m (x), 0.02 m thick, top at ``shelf_z``,
  centred under the arm base (ROBOT_GEOMETRY.md; centring is assumed).
* Camera mast: a 20 x 20 mm post at the camera x, y (0.248, -0.1575) from the
  floor to the lens height 0.627 m, plus a 40 mm cube for the camera. Mast
  section and the camera body size are assumed.
* Bag: not an obstacle (soft). Its mouth is the rim; ``release_targets`` are
  points over it.
"""
from dataclasses import dataclass, field
import math

BAR = 0.015                   # REV 1515 section (m)
CUBE = 0.42                   # bin edge (m), STATE.md
CLEARANCE = 0.025             # bar bottom above the floor (m), ROBOT_GEOMETRY.md
MAST_XY = (0.248, -0.1575)    # camera x, y (CAD)
CAMERA_Z = 0.627              # lens above the floor (ROBOT_GEOMETRY.md)
MOUNT_X = 0.267               # arm base ahead of base_link
SHELF_HALF = (0.0575, 0.062)  # x, y half sizes
SHELF_THICK = 0.02
PAYLOAD_R = 0.06              # envelope of a held 66 x 121 mm can (m), assumed
DEFAULT_RAIL_TOP = CLEARANCE + CUBE   # 0.445 m: cube standing on its clearance
SHELF_HEIGHTS_MM = (180.0, 185.0, 190.0, 195.0, 200.5, 205.0, 210.0, 215.0, 225.0)


@dataclass(frozen=True)
class Box:
    """Axis-aligned box: name, centre (x, y, z), half sizes."""

    name: str
    part: str                  # frame, rail, hoop, mast, shelf
    center: tuple
    half: tuple

    def inflate(self, d):
        return Box(self.name, self.part, self.center,
                   tuple(h + d for h in self.half))


@dataclass(frozen=True)
class FrameParams:
    shelf_z: float = 0.2005
    rail_top_z: float = DEFAULT_RAIL_TOP
    rail_x: float = CUBE / 2   # x of the front rail's outer face (see below)
    hoop_rise: float = 0.0
    margin: float = 0.005      # boxes are inflated by this for the check (assumed)


def _bar(name, part, x0, x1, y0, y1, z0, z1, dx=0.0):
    return Box(name, part, ((x0 + x1) / 2 + dx, (y0 + y1) / 2, (z0 + z1) / 2),
               ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2))


def boxes(p):
    """All obstacle boxes for the arm, as a list of ``Box`` (not inflated)."""
    h = CUBE / 2
    sx0 = p.rail_x - h          # shift of the bin along x (0 for the centred cube)
    z_top = p.rail_top_z
    z_bot = max(CLEARANCE, z_top - CUBE)   # a rail below 0.445 m means a shorter bin
    out = []
    # the 4 vertical posts
    for sx, nx in ((1, 'front'), (-1, 'rear')):
        for sy, ny in ((1, 'left'), (-1, 'right')):
            x0, x1 = (h - BAR, h) if sx > 0 else (-h, -h + BAR)
            y0, y1 = (h - BAR, h) if sy > 0 else (-h, -h + BAR)
            out.append(_bar('post_%s_%s' % (nx, ny), 'frame', x0, x1, y0, y1,
                            z_bot, z_top, sx0))
    for z0, z1, tag, rim in ((z_top - BAR, z_top, 'top', True),
                             (z_bot, z_bot + BAR, 'bottom', False)):
        part = 'rail' if rim else 'frame'
        out.append(_bar('%s_front' % tag, part, h - BAR, h, -h, h, z0, z1, sx0))
        out.append(_bar('%s_rear' % tag, 'frame', -h, -h + BAR, -h, h, z0, z1, sx0))
        out.append(_bar('%s_left' % tag, 'frame', -h, h, h - BAR, h, z0, z1, sx0))
        out.append(_bar('%s_right' % tag, 'frame', -h, h, -h, -h + BAR, z0, z1, sx0))
    if p.hoop_rise > 0:
        z0 = z_top + p.hoop_rise
        out.append(_bar('hoop_front', 'hoop', h - BAR, h, -h, h, z0, z0 + BAR, sx0))
        out.append(_bar('hoop_rear', 'hoop', -h, -h + BAR, -h, h, z0, z0 + BAR, sx0))
        out.append(_bar('hoop_left', 'hoop', -h, h, h - BAR, h, z0, z0 + BAR, sx0))
        out.append(_bar('hoop_right', 'hoop', -h, h, -h, -h + BAR, z0, z0 + BAR, sx0))
    sx, sy = SHELF_HALF
    out.append(Box('shelf', 'shelf', (MOUNT_X, 0.0, p.shelf_z - SHELF_THICK / 2),
                   (sx, sy, SHELF_THICK / 2)))
    mx, my = MAST_XY
    out.append(Box('mast', 'mast', (mx, my, CAMERA_Z / 2),
                   (0.01, 0.01, CAMERA_Z / 2)))
    out.append(Box('camera', 'mast', (mx, my, CAMERA_Z), (0.02, 0.02, 0.02)))
    return out


def release_targets(p, back=(0.02, 0.06, 0.10, 0.15, 0.20),
                    ys=(-0.19, -0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.19),
                    above=0.04):
    """Gripper-frame points (x, y, z) over the bag mouth.

    ``back`` is how far behind the front rail's outer face the point is. The
    held item must clear the rim: the point is ``above`` m over the rail top
    (assumed). The mouth is inside the rails, so |y| stays below 0.21 - BAR.
    """
    z = p.rail_top_z + above
    return [(p.rail_x - b, y, z) for b in back for y in ys]


def pick_targets(xs=(0.35, 0.41, 0.47, 0.53, 0.56),
                 ys=(-0.20, -0.10, 0.0, 0.10, 0.20)):
    """Floor points over the pick zone (STATE.md 0.35-0.56 m, |y| <= 0.20)."""
    return [(x, y) for x in xs for y in ys]


def shelf_z_m(mm):
    return mm / 1000.0


@dataclass
class RouteResult:
    """Outcome of one pickup-to-bag request."""

    shelf_mm: float
    rail_top_m: float
    x: float
    y: float
    ok: bool = False
    failed_step: str = ''      # pickup, lift, release, travel or '' when ok
    release: tuple = field(default=())
    layout: str = ''
    contacts: str = ''         # parts involved in the failing check
    pitch: int = 0

    def row(self):
        return {'shelf_mm': self.shelf_mm, 'rail_top_m': self.rail_top_m,
                'x': self.x, 'y': self.y, 'ok': int(self.ok),
                'failed_step': self.failed_step, 'pitch_deg': self.pitch,
                'release': ' '.join('%.3f' % v for v in self.release),
                'contacts': self.contacts}


def best_parking_x(results):
    """Pick x with the highest success fraction over y, and that fraction."""
    by_x = {}
    for r in results:
        by_x.setdefault(r.x, []).append(r.ok)
    if not by_x:
        return None, 0.0
    x = max(by_x, key=lambda k: (sum(by_x[k]) / len(by_x[k]), -k))
    return x, sum(by_x[x]) / len(by_x[x])


def tolerance_mm(rate_by_shelf, threshold=0.5):
    """(low, high) shelf heights (mm) where the success rate >= threshold.

    ``rate_by_shelf`` maps shelf mm -> success fraction. Returns None when
    no height reaches the threshold. The edges are the sampled heights, not
    interpolated.
    """
    ok = sorted(h for h, r in rate_by_shelf.items() if r >= threshold)
    if not ok:
        return None
    return ok[0], ok[-1]


def box_overlap(a, b):
    """True when two boxes overlap (strictly)."""
    return all(abs(a.center[i] - b.center[i]) < a.half[i] + b.half[i]
               for i in range(3))


def dist_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

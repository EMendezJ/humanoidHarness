"""Motion primitives behind the robot service's tools: pixel -> 3D -> grasp plan -> joint trajectory.

The agent chooses WHAT to grab and WHERE (a pixel in the head-camera image). Everything physical is
decided here, and every plan is fully solved (all IK waypoints) before the arm moves. Not to be confused
with a skill (GLOSSARY.md): a verified task step, which calls these primitives through the tools.
"""
import time
import numpy as np
import cv2
import pinocchio as pin

from kinematics import deproject, project, TCP_OFFSET
from collision import SelfCollision
from hand_model import revo2, OPEN as HAND_OPEN, PRESHAPE as HAND_PRESHAPE, CLOSED as HAND_CLOSE

# place lets go with the fingers half open (the hand is ~12 cm long instead of ~16 cm fully open, so it fits in an
# open drawer); the hand opens fully at the ready pose. CALIBRATE on the real hand: the object must fall free.
HAND_RELEASE = np.array([0.75, 0.6, 0.35, 0.35, 0.35, 0.35])
SMALL_OBJECT_RADIUS = 0.04    # pick approaches objects up to this radius with the HAND_RELEASE shape (CALIBRATE: the
                              # real fingers at that shape must clear an 8 cm wide object; depth widens objects ~1 cm)

# Top-down grasp: palm facing down, the hand comes straight down over the object and the fingers and
# thumb close around its upper part. Orientations tried in order: (finger tilt below horizontal, wrist yaw
# toward the body midline). Turning the fingers toward the midline lets the elbow stay out.
# "lado": palm facing the midline, the hand comes down beside the object's outer side and closes around
# its middle (needs ~8 cm of height and free room on that side).
ORIENTATIONS = {"arriba": [(p, y) for y in (0, 20, 40, -20) for p in (0, 15, 30)],
                "lado": [(p, y) for y in (0, 20, 40) for p in (35, 20, 10, 50, 0, 65)]}
GRASPS = tuple(ORIENTATIONS)
# The tool point sits ~3.5 cm under the palm: it goes this far below the object's top (deepest first:
# more of the object between the fingers), and never lower than MIN_GRASP_H above the support.
GRASP_DEPTHS = (0.045, 0.035, 0.025)
MIN_GRASP_H = 0.025
SIDE_GRASP_H = (0.04, 0.07)  # side grasp: tool point height above the support (raised toward the top if needed)
HAND_CLEARANCE = 0.01  # hand and carried object must stay this far above the table and other objects
# Furniture handles (grasp_handle, pull_until, push_until, docs/adr/0009). The wrist turns toward the midline,
# so the forearm stays clear of the furniture's front; the planner takes the first orientation that works.
HAND_HOOK = np.array([0.0, 0.0, 0.6, 0.6, 0.6, 0.6])   # fingers half bent, thumb out: slides over a bar
HANDLE_ORIENTATIONS = [(p, y) for y in (50, 40, 60, 30, 20, 0) for p in (0, 15, 30)]
HANDLE_ABOVE = 0.07      # m: the approach point above the bar, then straight down onto it
HANDLE_CLEAR = 0.08      # m: radius around the bar (and around a pulled path) where the hand may enter
HANDLE_STEP = 0.05       # m: longest straight segment of a pull or push
HANDLE_TURNS = [(0, 0), (0, 10), (0, -10), (15, 0), (-10, 0), (0, 20), (0, -20)]   # (pitch, yaw) changes while holding
TRAVEL_EXTRA = (0.10, 0.15, 0.20)  # approach/lift heights tried, so a carried object clears tall neighbours
CARRIED_RADIUS = 0.03  # carried object modelled as an upright cylinder hanging below the tool point
COLLISION_STEP = 0.03  # rad, joint-space sampling of every planned motion for the self-collision check
PLACE_CLEARANCE = 0.015
POS_TOL = 0.006      # max IK position error accepted in a plan
STEP = 0.02          # Cartesian step for straight-line segments
WORKSPACE = dict(x=(0.12, 0.45), y=(-0.35, 0.35), z=(-0.15, 0.35))   # TCP box, pelvis frame
READY_TCP = {"left": (0.14, 0.22, 0.22), "right": (0.14, -0.22, 0.22)}  # hands up, outside the view
CTRL_HZ = 50.0
# find_objects: an object is a group of depth points standing out of the support surface.
FIND_REGION = dict(x=(0.10, 0.70), y=(-0.50, 0.50))  # table area searched, pelvis frame (wider than WORKSPACE)
FIND_MIN_H = 0.025    # m above the support; the plate rim is 1.5 cm, so the plate is not an object
FIND_MAX_H = 0.40     # m above the support; higher points are not on the table
FIND_CELL = 0.01      # m, grid cell for grouping points in the table plane; a 1.5 cm gap splits two objects
FIND_MIN_PTS = 30     # smaller groups (cloud step 3) are noise
SAM_MAX_AREA = 0.25   # a SAM2 mask over this fraction of the image is background: keep the depth group
# OpenCV hue (0-180) upper bounds of the colour names in find_objects, after the grey test.
HUE_NAMES = ((8, "rojo"), (22, "naranja"), (35, "amarillo"), (85, "verde"), (130, "azul"), (165, "morado"), (180, "rojo"))


# Reason codes of MotionError: what refused a motion or a measurement. Code (controllers, tests, the
# planner) reads the reason; the Spanish message is for people and agents.
COLLISION_REASONS = (
    "self_collision",       # the arm would hit the robot's own body
    "hand_clearance",       # the hand would come within HAND_CLEARANCE of the table or another object
    "carried_clearance",    # the object in the hand would hit something
)
REASONS = COLLISION_REASONS + (
    "unreachable",          # no IK solution within POS_TOL
    "workspace",            # the TCP target is outside the workspace box
    "hand_locked",          # that hand does not move in this session
    "hand_full",            # pick with a hand that already holds something
    "hand_empty",           # place with no object in the hand
    "unknown_grasp",        # a grasp family that does not exist
    "grasp_mismatch",       # move_tcp with another grasp than the one holding the object
    "too_low_for_side",     # side grasp on an object under ~8 cm
    "object_moved",         # the object moved since the camera saw it
    "no_depth",             # no depth data where it is needed
    "no_operator",          # ask_operator: the service runs with no operator
    "operator_timeout",     # ask_operator: the operator did not answer in time
    "pixel_outside",        # the pixel is outside the image
    "ready_unreachable",    # the ready pose has no IK solution (start-up)
    "skill_failed",         # a compiled skill ran but its own success test failed (run_skill)
    "holding_handle",       # the hand holds a fixed handle: only straight moves, no pick, place or home
    "no_handle",            # grasp_handle: find_objects sees no handle (or none near the given pixel)
    "ambiguous_handle",     # grasp_handle: several handles and no pixel to choose one
    "no_contact",           # grasp_handle: the fingers closed without touching the handle
    "not_holding_handle",   # pull_until / push_until with a hand that holds no fixed handle
)


class MotionError(Exception):
    """A motion or measurement was refused. reason: one of REASONS."""

    def __init__(self, reason, message):
        if reason not in REASONS:
            raise ValueError(f"unknown MotionError reason {reason!r}")
        super().__init__(message)
        self.reason = reason


class OperatorRejected(Exception):
    """The operator answered no to the confirmation of a motion."""


class Stopped(Exception):
    """A stop request froze the arms in the middle of a motion. Not a MotionError, so no planner loop
    that tries alternatives on a MotionError can swallow it."""


class HeightMap:
    """Highest point per 1 cm cell of the table area (pelvis frame), dilated by one cell.
    Cells without depth data count as free."""
    RES = 0.01
    X, Y = (0.05, 0.65), (-0.45, 0.45)

    def __init__(self, pts=(), flat=None):
        self.nx = int(round((self.X[1] - self.X[0]) / self.RES))
        self.ny = int(round((self.Y[1] - self.Y[0]) / self.RES))
        h = np.full((self.nx, self.ny), -np.inf if flat is None else float(flat))
        pts = np.asarray(pts, float).reshape(-1, 3)
        if len(pts):
            ix, iy = self._index(pts)
            m = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
            np.maximum.at(h, (ix[m], iy[m]), pts[m, 2])
        p = np.pad(h, 1, constant_values=-np.inf)
        self.h = np.max([p[i:i + self.nx, j:j + self.ny] for i in range(3) for j in range(3)], axis=0)

    def _index(self, pts):
        return (np.floor((pts[:, 0] - self.X[0]) / self.RES).astype(int),
                np.floor((pts[:, 1] - self.Y[0]) / self.RES).astype(int))

    def margin(self, pts):
        """(smallest height of pts above the map, the point where it happens)."""
        ix, iy = self._index(pts)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        ground = np.full(len(pts), -np.inf)
        ground[inside] = self.h[ix[inside], iy[inside]]
        gap = pts[:, 2] - ground
        i = int(np.argmin(gap))
        return gap[i], pts[i]


def _jpeg(img_rgb, quality=88):
    ok, buf = cv2.imencode(".jpg", img_rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes()


def annotate(rgb, marks=()):
    """Light coordinate grid so Fable can name pixels precisely; marks = [(u, v, label), ...]."""
    img = rgb.copy()
    h, w = img.shape[:2]
    over = img.copy()
    for x in range(80, w, 80):
        cv2.line(over, (x, 0), (x, h - 1), (255, 255, 255), 1)
    for y in range(80, h, 80):
        cv2.line(over, (0, y), (w - 1, y), (255, 255, 255), 1)
    img = cv2.addWeighted(over, 0.35, img, 0.65, 0)
    for x in range(0, w, 80):
        cv2.putText(img, str(x), (x + 2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1, cv2.LINE_AA)
    for y in range(80, h, 80):
        cv2.putText(img, str(y), (2, y - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1, cv2.LINE_AA)
    for u, v, label in marks:
        u, v = int(round(u)), int(round(v))
        cv2.drawMarker(img, (u, v), (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
        if label:
            cv2.putText(img, label, (u + 8, v - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1, cv2.LINE_AA)
    return img


class Motion:
    def __init__(self, robot, kin, table_z=None, max_qd=0.5, confirm=None, log=print, arms=("left", "right"),
                 segmenter=None, stop=None):
        """stop: threading.Event. When it is set, the motion in progress freezes and raises Stopped."""
        self.robot, self.kin = robot, kin
        self.stop = stop
        self.segmenter = segmenter      # segment.SegClient (SAM2) or None: then the clicked pixel's window is used
        self.arms = tuple(arms)          # arms allowed to move; the others are never commanded
        self.table_z = table_z          # fallback support height when there is no depth
        self.max_qd = max_qd            # rad/s, joint-space speed limit of every motion
        self.confirm = confirm or (lambda text, img: (True, ""))
        self.log = log
        self.held = {"left": None, "right": None}
        self.last_grasp = {"left": "arriba", "right": "arriba"}   # orientation family of the last move_tcp
        self.collision = SelfCollision()
        # Hull contacts of the pose the robot starts in (e.g. a hanging wrist against the hip hull) are
        # real-world-safe: tolerated as long as a motion doesn't push them deeper.
        self.rest_contacts = self.collision.contacts(robot.arm_q())
        # Revo2 surface points (open and closed) in the TCP frame, for clearance checks.
        self.hand_pts = {side: revo2(side).clearance_points() - TCP_OFFSET[side] for side in ("left", "right")}
        self._revo2 = {side: revo2(side) for side in ("left", "right")}
        self._finger_pts = {}           # (side, rounded command) -> hand surface points, TCP frame
        self._pts_now = {"left": None, "right": None}   # set while planning a motion with fixed fingers
        self.ready_q = {}
        for side, p in READY_TCP.items():
            q, err, _ = kin.ik(side, pin.SE3(np.eye(3), np.array(p)), [np.zeros(7)])
            if err > 0.02:
                raise MotionError("ready_unreachable", f"ready pose unreachable for {side} ({err:.3f} m)")
            self.ready_q[side] = q
        self.seed_bank = {side: self._build_seed_bank(side) for side in ("left", "right")}

    def _build_seed_bank(self, side):
        """IK solutions over the workspace; the nearest one seeds each new solve (avoids local minima)."""
        rng = np.random.default_rng(0)
        a = self.kin.arm[side]
        rand = [rng.uniform(a["lo"], a["hi"]) for _ in range(4)]
        sign = 1 if side == "left" else -1
        R = pin.rpy.rpyToMatrix(0, np.radians(35), 0)
        pts, qs = [], []
        for x in np.arange(0.22, 0.43, 0.04):
            for y in np.arange(-0.15, 0.27, 0.06):
                for z in np.arange(-0.02, 0.25, 0.06):
                    p = np.array([x, sign * y, z])
                    q, err, _ = self.kin.ik(side, pin.SE3(R, p), [np.zeros(7), self.ready_q[side]] + rand, iters=100)
                    if err < 0.005:
                        pts.append(p)
                        qs.append(q)
        return np.array(pts), qs

    def _seeds(self, side, q_prev, p):
        pts, qs = self.seed_bank[side]
        near = [qs[i] for i in np.argsort(np.linalg.norm(pts - p, axis=1))[:2]]
        return [q_prev] + near + [self.ready_q[side]]

    # ================================================================ perception
    def _frame(self):
        rgb, depth, K = self.robot.rgbd()
        return rgb, depth, K

    def _points(self, depth, K, u, v, r_in, r_out):
        """3D points (pelvis frame) of valid depth pixels in an annulus around (u, v)."""
        h, w = depth.shape
        u0, u1 = max(0, int(u - r_out)), min(w, int(u + r_out + 1))
        v0, v1 = max(0, int(v - r_out)), min(h, int(v + r_out + 1))
        vv, uu = np.mgrid[v0:v1, u0:u1]
        d = depth[v0:v1, u0:u1]
        rr = np.hypot(uu - u, vv - v)
        m = (d > 0.1) & (d < 2.5) & (rr >= r_in) & (rr <= r_out)
        if m.sum() < 5:
            return np.zeros((0, 3))
        z = d[m]
        pc = np.stack([(uu[m] - K[0, 2]) / K[0, 0] * z, (vv[m] - K[1, 2]) / K[1, 1] * z, z], 1)
        return (self.kin.T_cam.rotation @ pc.T).T + self.kin.T_cam.translation

    def locate(self, u, v, depth, K):
        """Surface point under pixel (u, v), the support surface around it, and the object top."""
        if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
            raise MotionError("pixel_outside", f"pixel ({u}, {v}) is outside the {depth.shape[1]}x{depth.shape[0]} image")
        core = self._points(depth, K, u, v, 0, 4)
        if len(core):
            p = self.kin.cam_to_pelvis(deproject(u, v, self._median_depth(depth, u, v), K))
            # Support = the lowest cluster of points around the object. A tall object can fill most of
            # the ring, so take the bottom few percent and average the points near it.
            ring = self._points(depth, K, u, v, 45, 90)
            if len(ring) > 20:
                z_low = np.percentile(ring[:, 2], 5)
                support = float(np.median(ring[ring[:, 2] < z_low + 0.015, 2]))
            else:
                support = p[2]
            near = self._points(depth, K, u, v, 0, 40)
            near = near[np.hypot(near[:, 0] - p[0], near[:, 1] - p[1]) < 0.05]
            top = max(np.percentile(near[:, 2], 95), p[2]) if len(near) else p[2]
            return p, support, top, "depth"
        if self.table_z is None:
            raise MotionError("no_depth", "no depth at that pixel and no --table-z fallback configured")
        # No depth: intersect the pixel ray with the table plane.
        ray = self.kin.T_cam.rotation @ deproject(u, v, 1.0, K)
        o = self.kin.T_cam.translation
        s = (self.table_z - o[2]) / ray[2]
        p = o + s * ray
        return p, self.table_z, self.table_z + 0.06, "table plane (no depth)"

    @staticmethod
    def _median_depth(depth, u, v, r=4):
        d = depth[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
        d = d[(d > 0.1) & (d < 2.5)]
        return float(np.median(d))

    def _cloud(self, depth, K, step=3):
        return self._cloud_uv(depth, K, step)[0]

    def _cloud_uv(self, depth, K, step=3):
        """Pelvis-frame points of every STEP-th valid depth pixel, and their pixel columns and rows."""
        d = depth[::step, ::step]
        vv, uu = np.mgrid[0:depth.shape[0]:step, 0:depth.shape[1]:step]
        m = (d > 0.1) & (d < 2.5)
        z = d[m]
        pc = np.stack([(uu[m] - K[0, 2]) / K[0, 0] * z, (vv[m] - K[1, 2]) / K[1, 1] * z, z], 1)
        return (self.kin.T_cam.rotation @ pc.T).T + self.kin.T_cam.translation, uu[m], vv[m]

    def _arm_samples(self):
        """(points, radius) covering both arms (shoulder to wrist, 9 cm) and the whole hand surface
        (6 cm around each surface point, whatever the wrist rotation; covers a marker stuck on it)."""
        q14 = self.robot.arm_q()
        chain, hand = [], []
        for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
            T = self.kin.fk(side, q14[sl])
            joints = [self.kin.arm[side]["data"].oMi[j].translation.copy() for j in range(1, 8)]
            for a, b in zip(joints[:-1], joints[1:]):
                chain += [a + t * (b - a) for t in np.linspace(0, 1, 5)]
            hand.append((T.rotation @ self.hand_pts[side].T).T + T.translation)
        # 6 cm around the hand also absorbs a few cm of camera miscalibration (the arm's own depth
        # points must never become an obstacle in front of itself).
        return [(np.array(chain), 0.09), (np.concatenate(hand), 0.06)]

    def _scene(self, depth, K, target=None, support=None, r=0.06):
        """Obstacle height maps from the depth image, without the robot's own arms and hands.
        hand: everything else, keeping the table under the target. obj: also without the target
        (for the object the hand is lifting)."""
        if depth is None:
            flat = HeightMap(flat=self.table_z)
            return dict(hand=flat, obj=flat)
        pts = self._without_arms(self._cloud(depth, K))
        if target is None:
            hm = HeightMap(pts)
            return dict(hand=hm, obj=hm)
        column = np.hypot(pts[:, 0] - target[0], pts[:, 1] - target[1]) < r
        return dict(hand=HeightMap(pts[~(column & (pts[:, 2] > support + 0.01))]), obj=HeightMap(pts[~column]))

    def _mask_points(self, mask, depth, K, erode=3):
        """Pelvis-frame points of the depth pixels inside MASK (eroded: edges carry mixed depths)."""
        m = cv2.erode(mask.astype(np.uint8), np.ones((2 * erode + 1, 2 * erode + 1), np.uint8)) > 0
        m &= (depth > 0.1) & (depth < 2.5)
        vv, uu = np.nonzero(m)
        z = depth[vv, uu]
        pc = np.stack([(uu - K[0, 2]) / K[0, 0] * z, (vv - K[1, 2]) / K[1, 1] * z, z], 1)
        return (self.kin.T_cam.rotation @ pc.T).T + self.kin.T_cam.translation

    def _without_arms(self, pts):
        """Drop the robot's own arms and hands, and any object hanging from a hand (held from its top, it
        reaches well below the hand)."""
        return pts[self._not_arm(pts)]

    def _not_arm(self, pts):
        """Boolean per point: False on the robot's arms, hands and carried objects (see _without_arms)."""
        keep = np.ones(len(pts), bool)
        for centres, radius in self._arm_samples():
            for c in centres:
                keep &= ((pts - c) ** 2).sum(1) > radius ** 2
        q14 = self.robot.arm_q()
        for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
            if self.held.get(side):
                tcp = self.kin.fk(side, q14[sl]).translation
                below = self.held[side]["below"]
                keep &= ~((np.hypot(pts[:, 0] - tcp[0], pts[:, 1] - tcp[1]) < CARRIED_RADIUS + 0.03)
                          & (pts[:, 2] > tcp[2] - below - 0.02) & (pts[:, 2] < tcp[2] + 0.02))
        return keep

    def _object_geometry(self, pts, support):
        """Upright object from its visible points: centre (x, y), radius, top. The camera sees only the
        near side, so the centre is the nearest visible surface pushed back by the radius."""
        pts = pts[pts[:, 2] > support + 0.01]
        if len(pts) < 30:
            return None
        cam = self.kin.T_cam.translation
        mid = np.median(pts[:, :2], axis=0)
        view = mid - cam[:2]
        view /= np.linalg.norm(view)
        across = np.array([-view[1], view[0]])
        a = pts[:, :2] @ across
        lo, hi = np.percentile(a, 1), np.percentile(a, 99)
        radius = float(np.clip((hi - lo) / 2 + 0.004, 0.01, 0.07))    # + the eroded mask border
        near = np.percentile(pts[:, :2] @ view, 2)
        centre = view * (near + radius) + across * (lo + hi) / 2
        return dict(center=centre, radius=radius, top=float(np.percentile(pts[:, 2], 99)), n=len(pts))

    def _segment(self, rgb, depth, K, u, v, support):
        """SAM2 mask under (u, v) and the object geometry from it; (None, None) without a usable one."""
        if self.segmenter is None or depth is None:
            return None, None
        mask, score = self.segmenter.mask(rgb, u, v)
        if mask is None or score < 0.5:
            return None, None
        return mask, self._object_geometry(self._without_arms(self._mask_points(mask, depth, K)), support)

    def _support_plane(self, pts):
        """Height of the largest horizontal surface in pts: the fullest 5 mm height bin, refined."""
        z = pts[:, 2]
        bins = np.arange(z.min(), z.max() + 0.01, 0.005)
        if len(z) < 200 or len(bins) < 2:
            raise MotionError("no_depth", "la cámara no ve la mesa")
        hist, edges = np.histogram(z, bins)
        z0 = edges[np.argmax(hist)] + 0.0025
        return float(np.median(z[np.abs(z - z0) < 0.01]))

    def _handle(self, pts, support):
        """A handle on the face of a piece of furniture that looks at the robot: a few points standing 1.2 to 5 cm
        in front of a flat vertical face at least 10 cm wide. Returns {position, axis, length_m} or None.
        Cylinders and boxes smaller than furniture have no such face."""
        if np.ptp(pts[:, 1]) < 0.10 or np.ptp(pts[:, 2]) < 0.06:
            return None
        x = pts[:, 0]
        face = None
        for x0 in np.arange(x.min(), x.max(), 0.005):       # the frontmost vertical plane: 4 cm tall, 8 cm wide
            on = np.abs(x - (x0 + 0.0025)) < 0.004
            if on.sum() >= 40 and np.ptp(pts[on, 2]) >= 0.04 and np.ptp(pts[on, 1]) >= 0.08:
                face = x0 + 0.0025
                break
        if face is None:
            return None
        h = pts[(x < face - 0.012) & (x > face - 0.05) & (pts[:, 2] > support + 0.02)]
        if len(h) < 12:
            return None
        lo, hi = np.percentile(h, 5, axis=0), np.percentile(h, 95, axis=0)
        horizontal = (hi[1] - lo[1]) >= (hi[2] - lo[2])
        if max(hi[1] - lo[1], hi[2] - lo[2]) > 0.15:       # the edge of something wide (an open drawer), not a handle
            return None
        # Along the handle, the midpoint of its extent: the camera sees the two posts better than the bar between
        # them, so the median falls on one post or the other.
        center = np.median(h, axis=0)
        along = 1 if horizontal else 2
        center[along] = (lo[along] + hi[along]) / 2
        return dict(position=center, axis="y" if horizontal else "z",
                    length_m=float((hi[1] - lo[1]) if horizontal else (hi[2] - lo[2])), face_x=float(face))

    @staticmethod
    def _color_name(rgb_mean):
        hsv = cv2.cvtColor(np.uint8([[np.clip(rgb_mean, 0, 255)]]), cv2.COLOR_RGB2HSV)[0, 0]
        h, s, v = int(hsv[0]), hsv[1] / 255, hsv[2] / 255
        if s < 0.25:
            return "blanco" if v > 0.75 else "negro" if v < 0.25 else "gris"
        return next(name for top, name in HUE_NAMES if h < top)

    def _find(self, rgb, depth, K):
        """Objects on the table: [{pixel, mask, geometry, support, source}], left to right in the image.
        Step 1 groups the depth points above the support surface in a grid on the table plane. Step 2
        gives each group's central pixel to SAM2 as its start point (only with a segmenter); a SAM2 mask
        that is too large or flat is ignored and the group itself stays the mask."""
        if depth is None:
            raise MotionError("no_depth", "find_objects necesita la imagen de profundidad")
        pts, uu, vv = self._cloud_uv(depth, K)
        inside = ((pts[:, 0] > FIND_REGION["x"][0]) & (pts[:, 0] < FIND_REGION["x"][1])
                  & (pts[:, 1] > FIND_REGION["y"][0]) & (pts[:, 1] < FIND_REGION["y"][1]))
        pts, uu, vv = pts[inside], uu[inside], vv[inside]
        keep = self._not_arm(pts)
        pts, uu, vv = pts[keep], uu[keep], vv[keep]
        support = self._support_plane(pts)
        up = (pts[:, 2] > support + FIND_MIN_H) & (pts[:, 2] < support + FIND_MAX_H)
        pts, uu, vv = pts[up], uu[up], vv[up]
        if not len(pts):
            return [], support
        gx = ((pts[:, 0] - FIND_REGION["x"][0]) / FIND_CELL).astype(int)
        gy = ((pts[:, 1] - FIND_REGION["y"][0]) / FIND_CELL).astype(int)
        grid = np.zeros((gx.max() + 1, gy.max() + 1), np.uint8)
        grid[gx, gy] = 1
        _, lab = cv2.connectedComponents(grid, connectivity=8)
        group = lab[gx, gy]
        h, w = depth.shape
        found = []
        for g in np.unique(group):
            sel = group == g
            if sel.sum() < FIND_MIN_PTS:
                continue
            gu, gv = uu[sel], vv[sel]
            mask = np.zeros((h, w), np.uint8)
            mask[gv, gu] = 1
            mask = cv2.morphologyEx(cv2.dilate(mask, np.ones((3, 3), np.uint8)), cv2.MORPH_CLOSE,
                                    np.ones((7, 7), np.uint8)) > 0
            i = np.argmin(np.hypot(gu - np.median(gu), gv - np.median(gv)))
            u, v = int(gu[i]), int(gv[i])
            geom, source = self._object_geometry(pts[sel], support), "depth"
            if self.segmenter is not None:
                sam, score = self.segmenter.mask(rgb, u, v)
                if sam is not None and score >= 0.5 and sam.mean() < SAM_MAX_AREA:
                    sam_geom = self._object_geometry(self._without_arms(self._mask_points(sam, depth, K)), support)
                    if sam_geom is not None and sam_geom["top"] > support + FIND_MIN_H:
                        mask, geom, source = sam, sam_geom, "sam2"
            if geom is None:
                continue
            found.append(dict(pixel=(u, v), mask=mask, geom=geom, source=source, pts=pts[sel]))
        found.sort(key=lambda o: o["pixel"][0])
        return found, support

    # ================================================================ planning
    def _in_workspace(self, p):
        return all(WORKSPACE[a][0] <= p[i] <= WORKSPACE[a][1] for i, a in enumerate("xyz"))

    def _solve_path(self, side, q_start, cart_points, R):
        """IK along a polyline of TCP positions (subdivided). Returns joint waypoints or raises."""
        qs, q = [], q_start
        prev = self.kin.fk(side, q_start).translation
        for p in cart_points:
            if not self._in_workspace(p):
                raise MotionError("workspace", f"target {np.round(p, 3).tolist()} is outside the safety box")
            n = max(1, int(np.ceil(np.linalg.norm(p - prev) / STEP)))
            for s in np.linspace(1.0 / n, 1.0, n):
                pt = prev + s * (p - prev)
                q, err, _ = self.kin.ik(side, pin.SE3(R, pt), self._seeds(side, q, pt))
                if err > POS_TOL:
                    raise MotionError("unreachable", f"{side} hand cannot reach {np.round(pt, 3).tolist()} (IK error {err*100:.1f} cm)")
                qs.append(q)
            prev = p
        return qs

    def _hand_points(self, side, q7):
        T = self.kin.fk(side, q7)
        pts = self.hand_pts[side] if self._pts_now[side] is None else self._pts_now[side]
        return (T.rotation @ pts.T).T + T.translation

    def _shape_points(self, side, cmd):
        """Hand surface (TCP frame) for a motion that starts with the fingers at cmd and ends closed."""
        key = (side, "shape", tuple(np.round(cmd, 2)))
        if key not in self._finger_pts:
            self._finger_pts[key] = np.concatenate([self._revo2[side].surface_points(cmd, 75),
                                                    self._revo2[side].surface_points(HAND_CLOSE, 75)]) - TCP_OFFSET[side]
        return self._finger_pts[key]

    def _fingers_as_they_are(self, side):
        """Hand surface for the fingers' current command (move_tcp never moves them), instead of the open and
        closed hand together. A hooked or closed hand then fits in front of a handle."""
        return self._fingers_at(side, self.robot.hand_state(side))

    def _fingers_at(self, side, cmd):
        """Hand surface (TCP frame) with the fingers held at cmd."""
        cmd = np.round(np.asarray(cmd, float), 2)
        key = (side, tuple(cmd))
        if key not in self._finger_pts:
            self._finger_pts[key] = self._revo2[side].surface_points(np.maximum(cmd, 0.0), 150) - TCP_OFFSET[side]
        return self._finger_pts[key]

    def _check(self, side, q14_start, segs, scene, carry=False, below=0.0, static=False):
        """Sample the joint-space motion; raise if the robot hits itself, if the hand gets within
        HAND_CLEARANCE of the table or another object, or (carry=True) if the object hanging `below`
        the tool point does. static=True checks only the configuration q14_start."""
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        q14 = q14_start.copy()
        if static:
            segs = [[q14[sl].copy()]]
        tolerate = dict(self.rest_contacts)
        for pair, depth in self.collision.contacts(self.robot.arm_q()).items():
            tolerate[pair] = min(depth, tolerate.get(pair, 0.0))
        ring = np.array([[CARRIED_RADIUS * np.cos(a), CARRIED_RADIUS * np.sin(a)] for a in np.linspace(0, 2 * np.pi, 8, endpoint=False)])
        for seg in segs:
            for q_next in seg:
                q_from = q14[sl].copy()
                n = max(1, int(np.ceil(np.max(np.abs(q_next - q_from)) / COLLISION_STEP)))
                for s in np.linspace(1.0 / n, 1.0, n):
                    self._check_stop(q14)
                    q14[sl] = q_from + s * (q_next - q_from)
                    hits = self.collision.check(q14, tolerate)
                    if hits:
                        a, b, d = hits[0]
                        raise MotionError("self_collision", f"el brazo {side} chocaría consigo mismo ({a} contra {b}, {-d*100:.1f} cm)")
                    if scene is None:
                        continue
                    gap, at = scene["hand"].margin(self._hand_points(side, q14[sl]))
                    if gap < HAND_CLEARANCE:
                        raise MotionError("hand_clearance", f"la mano {side} tocaría la mesa u otro objeto en "
                                         f"x={at[0]:.2f} y={at[1]:+.2f} (margen {gap*100:+.1f} cm)")
                    if carry:
                        tcp = self.kin.fk(side, q14[sl]).translation
                        obj = np.concatenate([np.c_[tcp[:2] + ring, np.full(8, tcp[2] - dz)] for dz in (below, below / 2)]
                                             + [[[tcp[0], tcp[1], tcp[2] - below]]])
                        gap, at = scene["obj"].margin(obj)
                        if gap < HAND_CLEARANCE:
                            raise MotionError("carried_clearance", f"el objeto en la mano {side} chocaría con algo en "
                                             f"x={at[0]:.2f} y={at[1]:+.2f} (margen {gap*100:+.1f} cm)")

    def _grasp_rotation(self, side, pitch, yaw, grasp="arriba"):
        """Fingers forward, tilted `pitch` degrees down and turned `yaw` degrees toward the midline. The palm
        faces the midline at the zero pose ("lado"); "arriba" rolls it 90° to face the table."""
        yaw_signed = np.radians(yaw) * (1.0 if side == "right" else -1.0)
        roll = 0.0 if grasp == "lado" else np.radians(90.0) * (1.0 if side == "left" else -1.0)
        return (pin.rpy.rpyToMatrix(0, 0, yaw_signed) @ pin.rpy.rpyToMatrix(0, np.radians(pitch), 0)
                @ pin.rpy.rpyToMatrix(roll, 0, 0))

    def _safe_free(self, side, q14, q_goal, scene, carry, below):
        try:
            self._check(side, q14, [[q_goal]], scene, carry, below)
            return [q_goal]
        except MotionError:
            via = [self.ready_q[side], q_goal]
            self._check(side, q14, [via], scene, carry, below)
            return via

    def route(self, side, goal7, scene=None):
        """Checked joint path from the current pose to goal7. Near the hip (an arm hanging or folded
        down), a straight joint move can sweep the hand across the hip: then the shoulder first
        abducts so the hand swings out, and on the way down the hand arrives from outside."""
        q14 = self.robot.arm_q()
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        out = 0.3 * (1.0 if side == "left" else -1.0)      # +shoulder_roll = abduct on the left arm
        def abducted(q):
            q = np.array(q, float).copy()
            q[1] += out
            return q
        goal7 = np.asarray(goal7, float)
        errors = []
        for path in ([goal7], [abducted(q14[sl]), goal7], [abducted(goal7), goal7],
                     [abducted(q14[sl]), abducted(goal7), goal7]):
            try:
                self._check(side, q14, [path], scene)
                return [path]
            except MotionError as e:
                errors.append(e)
        raise errors[0]

    def _plan(self, side, waypoints, scene=None, carry=None, below=0.0, end_ready=False, orientations=None,
              grasp="arriba"):
        """waypoints: list of (kind, xyz) with kind 'free' (joint move) or 'line' (straight).
        carry[i]: the hand holds the object while moving to waypoint i.

        Tries each hand orientation until one gives a plan that reaches every waypoint, never
        self-collides and keeps hand and object clear of the scene. Waypoints are checked on their
        own first (cheap), then the whole sampled motion. end_ready appends the return to the ready
        pose. Returns (segments, (pitch, yaw)).
        """
        carry = carry or [False] * len(waypoints)
        q14_now = self.robot.arm_q()
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        errors = []
        for pitch, yaw in (orientations or ORIENTATIONS[grasp]):
            R = self._grasp_rotation(side, pitch, yaw, grasp)
            try:
                q, keys = q14_now[sl], []
                for (_, p), c in zip(waypoints, carry):
                    p = np.asarray(p, float)
                    qn, err, _ = self.kin.ik(side, pin.SE3(R, p), self._seeds(side, q, p))
                    if err > POS_TOL or not self._in_workspace(p):
                        raise MotionError("unreachable" if self._in_workspace(p) else "workspace",
                                         f"la mano {side} no alcanza {np.round(p, 3).tolist()} "
                                         f"(le faltan {err*100:.1f} cm)")
                    q14 = q14_now.copy()
                    q14[sl] = qn
                    self._check(side, q14, [], scene, c, below, static=True)
                    keys.append(qn)
                    q = qn
                # One group of joint targets per waypoint. A free move whose straight joint-space
                # path would hit something goes through the ready pose (hands up and out) instead.
                segs, q14 = [], q14_now.copy()
                for (kind, p), qk, c in zip(waypoints, keys, carry):
                    if kind == "free":
                        group = self._safe_free(side, q14, qk, scene, c, below)
                    else:
                        group = self._solve_path(side, q14[sl], [np.asarray(p, float)], R)
                        self._check(side, q14, [group], scene, c, below)
                    segs.append(group)
                    q14[sl] = group[-1]
                if end_ready:
                    segs.append(self._safe_free(side, q14, self.ready_q[side], scene, False, 0.0))
                return segs, (pitch, yaw)
            except MotionError as e:
                errors.append(e)
        # Report the most specific failure: collisions beat reach errors.
        errors.sort(key=lambda e: 0 if e.reason in COLLISION_REASONS else 1)
        raise errors[0]

    def reach(self, p):
        """{side: IK position error (m)} of a top grasp at p, for each movable arm."""
        out = {}
        for side in self.arms:
            q, err, _ = self.kin.ik(side, pin.SE3(self._grasp_rotation(side, *ORIENTATIONS["arriba"][0]), p),
                                    self._seeds(side, self.ready_q[side], p))
            out[side] = float(err)
        return out

    @staticmethod
    def _reach_text(errs):
        return ", ".join(f"{'izquierda' if side == 'left' else 'derecha'}: "
                         f"{'sí' if err < POS_TOL else f'no (le faltan {err*100:.0f} cm)'}"
                         for side, err in errs.items())

    # ================================================================ execution
    def _arm_q14(self):
        # Last commanded targets, not measured angles: re-commanding a sagging measured pose would
        # let a holding arm creep down under gravity a little more on every motion.
        return self.robot.arm_cmd()

    def _play(self, side, segs):
        q14 = self._arm_q14()
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        dt = 1.0 / CTRL_HZ
        for seg in segs:
            for q_next in seg:
                q_from = q14[sl].copy()
                n = max(1, int(np.ceil(np.max(np.abs(q_next - q_from)) / (self.max_qd * dt))))
                for s in np.linspace(1.0 / n, 1.0, n):
                    self._check_stop(q14)       # holds the last target sent and raises Stopped
                    q14[sl] = q_from + s * (q_next - q_from)
                    self.robot.command_arm(q14, self.kin.gravity_tau(q14))
                    self.robot.sleep(dt)
        self.robot.sleep(0.3)

    def _check_stop(self, q14):
        if self.stop is not None and self.stop.is_set():
            self.robot.command_arm(q14, self.kin.gravity_tau(q14))     # hold the last target
            raise Stopped("detenido por el operador: los brazos quedaron quietos donde estaban")

    def _hand(self, side, q6, wait=0.8):
        self._check_stop(self._arm_q14())
        self.robot.set_hand(side, q6)
        self.robot.sleep(wait)

    def _pick_side(self, hand, p):
        if hand in ("left", "right"):
            if hand not in self.arms:
                raise MotionError("hand_locked", f"la mano {hand} está bloqueada en esta sesión; usa la mano {self.arms[0]}")
            return hand
        if len(self.arms) == 1:
            return self.arms[0]
        return "right" if p[1] < 0 else "left"

    # ================================================================ tools
    # Each tool method returns (text, data, images): text in Spanish for agents, data with the same facts
    # as JSON-able values for controllers and tests.
    def look(self):
        rgb, _, _ = self._frame()
        return rgb

    def hands(self):
        """{side: {movable, held, grasp}}: what each hand holds (held = object name or None)."""
        return {side: dict(movable=side in self.arms,
                           held=self.held[side]["name"] if self.held[side] else None,
                           grasp=self.held[side]["grasp"] if self.held[side] else None)
                for side in ("left", "right")}

    def inspect_point(self, u, v):
        rgb, depth, K = self._frame()
        p, support, top, src = self.locate(u, v, depth, K)
        h, w = rgb.shape[:2]
        r = 60
        u0, v0 = int(np.clip(u - r, 0, w - 2 * r)), int(np.clip(v - r, 0, h - 2 * r))
        crop = cv2.resize(rgb[v0:v0 + 2 * r, u0:u0 + 2 * r], (6 * r, 6 * r), interpolation=cv2.INTER_CUBIC)
        cc = (int((u - u0) * 3), int((v - v0) * 3))
        cv2.drawMarker(crop, cc, (255, 0, 255), cv2.MARKER_CROSS, 30, 2)
        reach = self.reach(np.array([p[0], p[1], max(p[2], support + MIN_GRASP_H)]))
        text = (f"Pixel ({u}, {v}) -> punto 3D [{src}]: adelante {p[0]:.3f} m, lateral {p[1]:+.3f} m "
                f"(+ = izquierda del robot), altura {p[2]:+.3f} m (0 = pelvis). "
                f"Superficie de apoyo estimada {support:+.3f} m; altura del objeto ~{(top - support)*100:.0f} cm. "
                f"Alcanzable con mano {self._reach_text(reach)}. "
                f"El recorte ampliado x3 está centrado en la cruz magenta.")
        data = dict(pixel=[u, v], point=p, source="depth" if src == "depth" else "table_plane",
                    support_z=support, object_height_m=top - support,
                    reachable={side: err < POS_TOL for side, err in reach.items()})
        return text, data, [crop]

    def find_objects(self, text=""):
        """Every object standing on the table, numbered left to right in the image. TEXT (optional, e.g.
        "lata verde") marks the objects whose colour name it contains."""
        t0 = time.time()
        rgb, depth, K = self._frame()
        found, support = self._find(rgb, depth, K)
        words = set(text.lower().split())
        img = rgb.copy()
        objects, lines = [], []
        for n, o in enumerate(found, 1):
            g, mask = o["geom"], o["mask"]
            core = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            color = rgb[core if core.any() else mask].reshape(-1, 3).mean(0)
            name = self._color_name(color)
            vs, us = np.nonzero(mask)
            box = [int(us.min()), int(vs.min()), int(us.max()), int(vs.max())]
            height = g["top"] - support
            grasp_p = np.array([g["center"][0], g["center"][1], max(g["top"], support + MIN_GRASP_H)])
            reach = self.reach(grasp_p)
            handle = self._handle(o["pts"], support)
            if handle is not None:
                hc = self.kin.pelvis_to_cam(handle["position"])
                handle["pixel"] = [int(round(c)) for c in project(hc, K)] if hc[2] > 0.05 else None
            objects.append(dict(
                id=n, pixel=list(o["pixel"]), bbox=box, area_px=int(mask.sum()), source=o["source"],
                position=[g["center"][0], g["center"][1], support + height / 2], top_z=g["top"],
                height_m=height, width_m=2 * g["radius"], color=name, color_rgb=[int(c) for c in color],
                match=name in words, reachable={side: err < POS_TOL for side, err in reach.items()}, handle=handle))
            cv2.rectangle(img, tuple(box[:2]), tuple(box[2:]), (255, 0, 255), 1)
            cv2.putText(img, str(n), (box[0], max(12, box[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 0, 255), 1, cv2.LINE_AA)
            lines.append(f"{n}. {name}{' (coincide)' if name in words else ''}: píxel ({o['pixel'][0]}, "
                         f"{o['pixel'][1]}), adelante {g['center'][0]:.3f} m, lateral {g['center'][1]:+.3f} m, "
                         f"~{height * 100:.0f} cm de alto y ~{2 * g['radius'] * 100:.0f} cm de ancho, "
                         f"alcanzable con mano {self._reach_text(reach)}."
                         + ("" if handle is None else
                            f" Tiene una jaladera {'horizontal' if handle['axis'] == 'y' else 'vertical'} de "
                            f"~{handle['length_m'] * 100:.0f} cm en x={handle['position'][0]:.3f} "
                            f"y={handle['position'][1]:+.3f} z={handle['position'][2]:+.3f} m."))
        seconds = time.time() - t0
        head = (f"{len(objects)} objeto(s) sobre la mesa (apoyo a {support:+.3f} m), de izquierda a derecha en "
                f"la imagen" if objects else f"No veo objetos sobre la mesa (apoyo a {support:+.3f} m)")
        text_out = head + (":\n" + "\n".join(lines) if lines else ".") + (
            " Los objetos de menos de 2.5 cm de alto (ropa plana, el plato) no aparecen.")
        return text_out, dict(objects=objects, support_z=support, seconds=seconds,
                              segmenter=self.segmenter is not None), [img]

    def pick(self, u, v, hand="auto", name="objeto", grasp="arriba"):
        mode = grasp
        if mode not in GRASPS:
            raise MotionError("unknown_grasp", f"agarre '{mode}' desconocido; usa uno de {list(GRASPS)}")
        rgb, depth, K = self._frame()
        p, support, top, src = self.locate(u, v, depth, K)
        side = self._pick_side(hand, p)
        if self.held[side]:
            raise MotionError("hand_full", f"la mano {side} ya sostiene '{self.held[side]['name']}'")
        mask, obj = self._segment(rgb, depth, K, u, v, support)
        if obj is not None:
            # SAM2: centre, radius and top from every visible point of the object (HomeBody-style).
            c, radius, top, src = obj["center"], obj["radius"], obj["top"], f"SAM2, {obj['n']} puntos"
            c = np.array([c[0], c[1], p[2]])
        else:
            # Fallback: the clicked point is on the side facing the camera, nudge toward the centre.
            view = p - self.kin.T_cam.translation
            view[2] = 0
            c, radius = p + 0.015 * view / max(np.linalg.norm(view), 1e-6), 0.04
        h_obj = max(top - support, 0.02)
        if mode == "arriba":
            heights = sorted({round(max(top - d, support + MIN_GRASP_H), 3) for d in GRASP_DEPTHS})
        else:
            gz0 = support + float(np.clip(0.5 * h_obj, *SIDE_GRASP_H))
            heights = np.arange(gz0, max(gz0, top - 0.015) + 1e-6, 0.01)
        scene = self._scene(depth, K, target=c, support=support, r=max(0.06, radius + 0.025))
        first_err, plan = None, None
        # A small object is approached with the fingers half open (~8 cm wide hand instead of ~15 cm), which
        # fits next to walls and other objects; the fully open hand is the fallback.
        preshapes = ([HAND_RELEASE] if radius <= SMALL_OBJECT_RADIUS else []) + [HAND_PRESHAPE]
        for preshape in preshapes:
            self._pts_now[side] = self._shape_points(side, preshape)
            try:
                for gz in heights:
                    for extra in TRAVEL_EXTRA:
                        grasp = np.array([c[0], c[1], gz])
                        try:
                            plan = self._plan(side, [("free", grasp + [0, 0, extra]), ("line", grasp),
                                                     ("line", grasp + [0, 0, extra])],
                                              scene=scene, carry=[False, False, True], below=gz - support, grasp=mode)
                            break
                        except MotionError as e:
                            first_err = first_err or e
                    if plan:
                        break
            finally:
                self._pts_now[side] = None
            if plan:
                break
        if plan is None:
            if mode == "lado" and first_err.reason == "hand_clearance" and h_obj < 0.08:
                raise MotionError("too_low_for_side", f"{first_err}: el objeto (~{h_obj*100:.0f} cm de alto) es muy bajo para el "
                                 f"agarre de lado (~8 cm o más); prueba agarre='arriba'")
            raise first_err
        segs, (pitch, yaw) = plan
        summary = (f"PICK '{name}' con mano {side}: pixel ({u},{v}) -> agarre en "
                   f"x={grasp[0]:.3f} y={grasp[1]:+.3f} z={grasp[2]:+.3f} m (pelvis), "
                   f"{'desde arriba (palma abajo' if mode == 'arriba' else 'de lado (palma hacia el centro'}, dedos {pitch}° abajo, "
                   f"{yaw}° hacia el centro), objeto ~{h_obj*100:.0f} cm de alto y "
                   f"~{radius*200:.0f} cm de ancho [{src}]")
        marked = annotate(rgb, [(u, v, name)])
        if mask is not None:
            marked[mask] = (0.6 * marked[mask] + [0, 90, 0]).astype(np.uint8)
        ok, note = self.confirm(summary, marked)
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self.log(summary)
        self._hand(side, preshape, 0.5)
        self._play(side, segs[:1])                      # to the pre-grasp, above the object

        # Look again from the pre-grasp and correct the target (HomeBody: re-observe before contact).
        note_fix, corrected = "", 0.0
        if mask is not None:
            rgb2, depth2, K2 = self._frame()
            pc = self.kin.pelvis_to_cam(np.array([c[0], c[1], support + 0.5 * h_obj]))
            u2, v2 = project(pc, K2)
            if 0 <= u2 < rgb2.shape[1] and 0 <= v2 < rgb2.shape[0]:
                _, obj2 = self._segment(rgb2, depth2, K2, int(u2), int(v2), support)
                if obj2 is not None:
                    shift = np.linalg.norm(obj2["center"] - c[:2])
                    if shift > 0.04:
                        raise MotionError("object_moved", f"el objeto se movió {shift*100:.0f} cm desde que lo vi; vuelve a mirar "
                                         f"(la mano quedó arriba del lugar original)")
                    if shift > 0.005:
                        g2 = np.array([obj2["center"][0], obj2["center"][1], gz])
                        try:
                            scene2 = self._scene(depth2, K2, target=g2, support=support, r=max(0.06, radius + 0.025))
                            self._pts_now[side] = self._shape_points(side, preshape)
                            try:
                                segs2, _ = self._plan(side, [("line", g2), ("line", g2 + [0, 0, extra])],
                                                      scene=scene2, carry=[False, True], below=gz - support,
                                                      orientations=[(pitch, yaw)], grasp=mode)
                            finally:
                                self._pts_now[side] = None
                            segs, grasp, corrected = segs[:1] + segs2, g2, float(shift)
                            note_fix = f" Corregí el objetivo {shift*100:.1f} cm al volver a verlo desde arriba."
                        except MotionError as e:
                            if shift > 0.02:
                                raise MotionError("object_moved", f"el objeto está {shift*100:.0f} cm de donde lo vi y no puedo "
                                                 f"corregir el agarre ({e}); la mano quedó arriba")
                            note_fix = (f" Lo vi {shift*100:.1f} cm movido pero no pude corregir ({e}); "
                                        f"seguí con el plan original.")
                else:
                    note_fix = " No pude volver a verlo desde arriba (la mano lo tapa); seguí con el plan original."
        self._play(side, segs[1:2])                     # straight down beside the object
        self._hand(side, HAND_CLOSE, 1.0)
        state = self.robot.hand_state(side)
        self._play(side, segs[2:])                      # lift
        fingers = state[2:].mean()
        contact = fingers < 0.9 * HAND_CLOSE[2:].mean()

        # Lift check: is there still something standing where the object was?
        still, left_behind = "", None
        if mask is not None:
            rgb3, depth3, K3 = self._frame()
            pts = self._without_arms(self._cloud(depth3, K3))
            near = np.hypot(pts[:, 0] - grasp[0], pts[:, 1] - grasp[1]) < radius
            # Only below the lifted object's bottom (support + extra), which is still inside this column.
            low = (pts[:, 2] > support + 0.02) & (pts[:, 2] < min(top + 0.01, support + extra - 0.015))
            left_behind = int((near & low).sum())
            if left_behind > 30:
                still = f" La cámara todavía ve algo en su lugar ({left_behind} puntos): probablemente se quedó en la mesa."
            else:
                still = " Su lugar en la mesa quedó vacío."
        # Held only if the fingers stopped on something and the camera does not still see it on the table.
        held = contact and (left_behind is None or left_behind <= 30)
        msg = (f"Mano {side} cerrada en x={grasp[0]:.3f} y={grasp[1]:+.3f} z={grasp[2]:+.3f} y levantada {extra*100:.0f} cm."
               f"{note_fix} Dedos en {fingers:.2f} (comando {HAND_CLOSE[2:].mean():.2f}): "
               + ("hay contacto." if contact else "los dedos cerraron casi por completo.") + still)
        if held:
            self.held[side] = dict(name=name, below=gz - support, grasp=mode)
        else:
            self._hand(side, HAND_OPEN, 0.5)
            msg += f" AGARRE FALLIDO: abrí la mano; la mano {side} queda vacía y arriba del lugar del objeto."
        data = dict(hand=side, object=name, grasp=mode, pixel=[u, v], closed_at=grasp, pitch=pitch, yaw=yaw,
                    lift_m=extra, object_height_m=h_obj, object_width_m=2 * radius,
                    source="sam2" if obj is not None else ("depth" if src == "depth" else "table_plane"),
                    corrected_m=corrected, contact=bool(contact), fingers=float(fingers),
                    left_behind_points=left_behind, held=bool(held))
        return msg, data, [self.look()]

    def place_at(self, x, y, hand="auto"):
        """place with the destination as a point on a surface (pelvis frame, m), e.g. from find_objects: the
        surface height there is the top of the depth points within 2 cm of (x, y)."""
        rgb, depth, K = self._frame()
        if depth is None:
            raise MotionError("no_depth", "place_at necesita la imagen de profundidad")
        pts = self._without_arms(self._cloud(depth, K, step=2))
        near = pts[np.hypot(pts[:, 0] - x, pts[:, 1] - y) < 0.02]
        if len(near) < 5:
            raise MotionError("no_depth", f"la cámara no ve la superficie en x={x:.3f} y={y:+.3f}")
        p = np.array([x, y, float(np.percentile(near[:, 2], 80))])
        pc = self.kin.pelvis_to_cam(p)
        u, v = (int(round(c)) for c in project(pc, K))
        return self.place(u, v, hand, point=p)

    def place(self, u, v, hand="auto", point=None):
        if hand != "auto" and hand not in self.arms:
            raise MotionError("hand_locked", f"la mano {hand} está bloqueada en esta sesión")
        sides = [s for s in self.arms if self.held[s]] if hand == "auto" else [hand]
        if not sides or not self.held[sides[0]]:
            raise MotionError("hand_empty", "ninguna mano tiene un objeto que soltar" if hand == "auto"
                             else f"la mano {hand} no sostiene nada")
        side = sides[0]
        if self.held[side].get("fixed"):
            raise MotionError("holding_handle", f"la mano {side} sostiene la jaladera '{self.held[side]['name']}', "
                                                f"que no se puede dejar en otro lugar: ábrela con set_hand")
        rgb, depth, K = self._frame()
        if point is None:
            p, support, top, src = self.locate(u, v, depth, K)
        else:
            p, src = np.asarray(point, float), "depth"
        # Lowest release height that gives a valid plan; the object drops at most 2 cm extra
        # (higher drops tip cans and cups over).
        below = self.held[side]["below"]
        rz0 = p[2] + below + PLACE_CLEARANCE
        scene = self._scene(depth, K)
        # The hand carries closed and lets go half open (shorter, fits in an open drawer) or, when that shape
        # has no plan (its bent fingers reach lower beside the object), fully open.
        first_err = None
        for release in (HAND_RELEASE, HAND_OPEN):
            self._pts_now[side] = self._shape_points(side, release)
            try:
                target, (segs, _) = self._place_plan(side, p, rz0, scene, below)
                break
            except MotionError as e:
                first_err = first_err or e
            finally:
                self._pts_now[side] = None
        else:
            raise first_err
        name = self.held[side]["name"]
        summary = (f"PLACE '{name}' con mano {side}: pixel ({u},{v}) -> soltar en "
                   f"x={target[0]:.3f} y={target[1]:+.3f} z={target[2]:+.3f} m (superficie {p[2]:+.3f}) [{src}]")
        ok, note = self.confirm(summary, annotate(rgb, [(u, v, "soltar")]))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self.log(summary)
        self._play(side, segs[:2])
        self._hand(side, release, 0.8)
        self.held[side] = None
        self._play(side, segs[2:])
        self._hand(side, HAND_OPEN, 0.3)
        data = dict(hand=side, object=name, pixel=[u, v], released_at=target, surface_z=p[2],
                    source="depth" if src == "depth" else "table_plane")
        return (f"Soltó '{name}' en x={target[0]:.3f} y={target[1]:+.3f} y volvió a la pose de espera.", data,
                [self.look()])

    def _place_plan(self, side, p, rz0, scene, below):
        """(release point, plan): the lowest release height (up to 2 cm above rz0) and travel height that plan."""
        first_err = None
        for rz in rz0 + np.arange(0.0, 0.021, 0.01):
            for extra in TRAVEL_EXTRA:
                target = np.array([p[0], p[1], rz])
                try:
                    return target, self._plan(side, [("free", target + [0, 0, extra]), ("line", target),
                                                     ("line", target + [0, 0, extra])],
                                              scene=scene, carry=[True, True, False], below=below, end_ready=True,
                                              grasp=self.held[side].get("grasp", "arriba"))
                except MotionError as e:
                    first_err = first_err or e
        raise first_err

    def home(self):
        which = "ambos brazos" if len(self.arms) == 2 else f"brazo {self.arms[0]}"
        ok, note = self.confirm(f"HOME: {which} a la pose de espera (mano arriba, fuera de la vista)",
                                annotate(self.look()))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        fixed = [s_ for s_ in self.arms if self.held[s_] and self.held[s_].get("fixed")]
        if fixed:
            raise MotionError("holding_handle", f"la mano {fixed[0]} sostiene la jaladera '{self.held[fixed[0]]['name']}': "
                                                f"ábrela con set_hand antes de ir a la pose de espera")
        for side in self.arms:
            self._check(side, self.robot.arm_q(), [[self.ready_q[side]]], None)
            self._play(side, [[self.ready_q[side]]])
            if not self.held[side]:
                self._hand(side, HAND_OPEN, 0.3)
        return "Brazos en la pose de espera.", {}, [self.look()]

    # ================================================================ low-level tools
    # Same checks as pick and place: every target goes through IK, the workspace box, the
    # self-collision model and the scene clearance from the current depth image, and waits for
    # the operator's confirmation when confirm is on.
    def _support_near(self, depth, K, xy, r_in, r_out, pct=50):
        """Height of the depth points in a ring around xy (pelvis frame), the pct percentile: the surface there.
        A low pct finds the table under furniture and the objects on it."""
        pts = self._without_arms(self._cloud(depth, K))
        d = np.hypot(pts[:, 0] - xy[0], pts[:, 1] - xy[1])
        ring = pts[(d > r_in) & (d < r_out)]
        if len(ring) < 20:
            raise MotionError("no_depth", f"la cámara no ve la superficie alrededor de x={xy[0]:.2f} y={xy[1]:+.2f}")
        return float(np.percentile(ring[:, 2], pct))

    def joint_state(self):
        q, cmd = self.robot.arm_q(), self.robot.arm_cmd()
        out = {}
        for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
            T = self.kin.fk(side, q[sl])
            out[side] = dict(movable=side in self.arms,
                             q_rad=np.round(q[sl], 4).tolist(), q_cmd_rad=np.round(cmd[sl], 4).tolist(),
                             tcp_m=np.round(T.translation, 4).tolist(),
                             tcp_rpy_deg=np.round(np.degrees(pin.rpy.matrixToRpy(T.rotation)), 1).tolist(),
                             hand=np.round(self.robot.hand_state(side), 3).tolist(),
                             held=self.held[side]["name"] if self.held[side] else None)
        return out

    def depth_view(self):
        """Depth image coloured near = red, far = blue, and its range."""
        _, depth, _ = self._frame()
        valid = depth > 0.1
        if not valid.any():
            raise MotionError("no_depth", "la imagen de profundidad está vacía")
        lo, hi = np.percentile(depth[valid], [1, 99])
        norm = np.clip((depth - lo) / max(hi - lo, 1e-3), 0, 1)
        img = cv2.applyColorMap(((1 - norm) * 255).astype(np.uint8), cv2.COLORMAP_JET)[:, :, ::-1].copy()
        img[~valid] = 0
        text = (f"Profundidad desde la cámara: rojo = {lo:.2f} m, azul = {hi:.2f} m, negro = sin dato "
                f"({100 * (1 - valid.mean()):.0f}% de los píxeles). Para un punto 3D exacto usa inspect_point.")
        return text, dict(near_m=lo, far_m=hi, missing_fraction=1 - valid.mean()), [img]

    def move_tcp(self, side, p, grasp="arriba", pitch=0.0, yaw=0.0, mode="free", clear_radius=0.0):
        """Tool point to p (pelvis frame, m) with the hand orientation of `grasp` tilted `pitch` and
        turned `yaw` degrees (as pick uses them). mode: free (joint move) or line (straight).
        clear_radius > 0 lets the hand go into a column of that radius around p (beside an object),
        as pick does; the table under it still counts."""
        p = np.asarray(p, float)
        if not self._in_workspace(p):
            raise MotionError("workspace", f"el punto {np.round(p, 3).tolist()} está fuera de la caja de seguridad {WORKSPACE}")
        held = self.held[side]
        if held and held.get("fixed"):
            return self._pull(side, p, grasp, pitch, yaw, mode, clear_radius)
        rgb, depth, K = self._frame()
        if clear_radius > 0 and depth is not None:
            support = self._support_near(depth, K, p, clear_radius + 0.02, clear_radius + 0.08, pct=10)
            scene = self._scene(depth, K, target=p, support=support, r=clear_radius)
        else:
            scene = self._scene(depth, K)
        if held and held.get("grasp") and held["grasp"] != grasp:
            raise MotionError("grasp_mismatch", f"la mano {side} sostiene '{held['name']}' con agarre {held['grasp']}; "
                             f"usa ese agarre para no girar el objeto")
        self._pts_now[side] = self._fingers_as_they_are(side)
        try:
            segs, _ = self._plan(side, [(mode, p)], scene=scene, carry=[bool(held)],
                                 below=held["below"] if held else 0.0, orientations=[(pitch, yaw)], grasp=grasp)
        finally:
            self._pts_now[side] = None
        summary = (f"MOVE_TCP mano {side} ({mode}): x={p[0]:.3f} y={p[1]:+.3f} z={p[2]:+.3f} m, "
                   f"agarre {grasp} pitch {pitch:.0f}° yaw {yaw:.0f}°")
        marks = []
        pc = self.kin.pelvis_to_cam(p)
        if pc[2] > 0.05:
            u, v = project(pc, K)
            marks = [(u, v, "tcp")]
        ok, note = self.confirm(summary, annotate(rgb, marks))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self.log(summary)
        self._play(side, segs)
        self.last_grasp[side] = grasp
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        reached = self.kin.fk(side, self.robot.arm_q()[sl]).translation
        error = float(np.linalg.norm(reached - p))
        data = dict(hand=side, target=p, reached=reached, error_m=error, grasp=grasp, pitch=pitch, yaw=yaw, mode=mode)
        return (f"Mano {side} en x={reached[0]:.3f} y={reached[1]:+.3f} z={reached[2]:+.3f} m "
                f"(a {error*100:.1f} cm del objetivo)."), data, [self.look()]

    def _pull(self, side, p, grasp, pitch, yaw, mode, clear_radius):
        """move_tcp while the hand holds a fixed handle: the part it belongs to (drawer, door) moves with the
        hand. Straight lines only. The hand may go anywhere within clear_radius of its straight path (that is
        the part being pulled); everything else, the table under the path included, keeps the clearance."""
        if mode != "line":
            raise MotionError("holding_handle", f"la mano {side} sostiene la jaladera '{self.held[side]['name']}': "
                                                f"muévela solo con mode line, en tramos rectos")
        if clear_radius <= 0:
            raise MotionError("holding_handle", "para jalar una jaladera da clear_radius > 0: el radio alrededor del "
                                                "trayecto que ocupa la parte que se mueve")
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        start = self.kin.fk(side, self.robot.arm_q()[sl]).translation
        rgb, depth, K = self._frame()
        if depth is None:
            scene = self._scene(depth, K)
        else:
            pts = self._without_arms(self._cloud(depth, K))
            support = self._support_near(depth, K, p, clear_radius + 0.02, clear_radius + 0.08, pct=10)
            ab = p[:2] - start[:2]
            t = np.clip(((pts[:, :2] - start[:2]) @ ab) / max(ab @ ab, 1e-9), 0, 1)
            near = np.hypot(*(pts[:, :2] - start[:2] - t[:, None] * ab).T) < clear_radius
            hm = HeightMap(pts[~(near & (pts[:, 2] > support + 0.01))])
            scene = dict(hand=hm, obj=hm)
        self._pts_now[side] = self._fingers_as_they_are(side)
        try:
            segs, _ = self._plan(side, [("line", p)], scene=scene, carry=[False], below=0.0,
                                 orientations=[(pitch, yaw)], grasp=grasp)
        finally:
            self._pts_now[side] = None
        summary = (f"JALAR mano {side} ('{self.held[side]['name']}'): x={p[0]:.3f} y={p[1]:+.3f} z={p[2]:+.3f} m, "
                   f"agarre {grasp} pitch {pitch:.0f}° yaw {yaw:.0f}°")
        ok, note = self.confirm(summary, annotate(rgb))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self.log(summary)
        self._play(side, segs)
        self.last_grasp[side] = grasp
        reached = self.kin.fk(side, self.robot.arm_q()[sl]).translation
        error = float(np.linalg.norm(reached - p))
        still = self.robot.hand_state(side)[2:].mean() < 0.9 * HAND_CLOSE[2:].mean()
        if not still:
            self.held[side] = None
        data = dict(hand=side, target=p, reached=reached, error_m=error, grasp=grasp, pitch=pitch, yaw=yaw, mode=mode,
                    moved_m=float(np.linalg.norm(reached - start)), holding=still)
        return (f"Jalé con la mano {side} {np.linalg.norm(reached - start)*100:.1f} cm, hasta x={reached[0]:.3f} "
                f"y={reached[1]:+.3f} z={reached[2]:+.3f} m."
                + ("" if still else " Los dedos ya no tocan la jaladera: se soltó.")), data, [self.look()]

    def set_hand_to(self, side, q6, name=None, fixed=False):
        """Fingers to q6 (0 = open, 1 = closed; thumb rotation, thumb, index, middle, ring, little).
        Closing with `name` and finger contact marks the hand as holding `name`. Opening a hand that
        holds something drops it. fixed: `name` is a handle fixed to furniture (move_tcp then pulls it)."""
        q6 = np.clip(np.asarray(q6, float), 0.0, 1.0)
        before = self.robot.hand_state(side)
        closing = q6[2:].mean() > before[2:].mean() + 0.2
        opening = q6[2:].mean() < before[2:].mean() - 0.2
        ok, note = self.confirm(f"SET_HAND mano {side}: {np.round(q6, 2).tolist()}", annotate(self.look()))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self._hand(side, q6, 1.0 if closing else 0.6)
        state = self.robot.hand_state(side)
        msg = f"Mano {side}: comando {np.round(q6, 2).tolist()}, medida {np.round(state, 2).tolist()}."
        released, contact = None, None
        if opening and self.held[side]:
            released = self.held[side]["name"]
            msg += f" Soltó '{released}'."
            self.held[side] = None
        elif closing:
            contact = bool(state[2:].mean() < 0.9 * q6[2:].mean())
            msg += " Hay contacto en los dedos." if contact else " Los dedos cerraron sin tocar nada."
            if contact and name:
                sl = slice(0, 7) if side == "left" else slice(7, 14)
                tcp = self.kin.fk(side, self.robot.arm_q()[sl]).translation
                _, depth, K = self._frame()
                try:
                    support = self._support_near(depth, K, tcp, 0.08, 0.14)
                    below = max(0.03, tcp[2] - support)
                except MotionError:
                    below = 0.08
                if fixed:
                    self.held[side] = dict(name=name, below=0.0, grasp=self.last_grasp[side], fixed=True)
                    msg += (f" Marqué la mano {side} como sosteniendo la jaladera '{name}': move_tcp con mode line "
                            f"y clear_radius la jala.")
                else:
                    self.held[side] = dict(name=name, below=below, grasp=self.last_grasp[side])
                    msg += f" Marqué la mano {side} como sosteniendo '{name}' (cuelga ~{below*100:.0f} cm bajo el punto de la herramienta)."
        data = dict(hand=side, command=q6, measured=state, contact=contact, released=released,
                    held=self.held[side]["name"] if self.held[side] else None)
        return msg, data, [self.look()]

    # ---------------------------------------------------------------- furniture (docs/adr/0009)
    def _choose_handle(self, u=None, v=None):
        """The handle that find_objects sees: the only one, or the one nearest the pixel (u, v)."""
        _, data, _ = self.find_objects()
        objs = [o for o in data["objects"] if o["handle"]]
        if not objs:
            raise MotionError("no_handle", "find_objects no ve ninguna jaladera sobre la mesa")
        if u is None or v is None:
            if len(objs) > 1:
                raise MotionError("ambiguous_handle", f"veo {len(objs)} jaladeras: da x, y con el píxel de una")
            return objs[0]
        def dist(o):
            px = o["handle"]["pixel"] or o["pixel"]
            return np.hypot(px[0] - u, px[1] - v)
        best = min(objs, key=dist)
        if dist(best) > 80:
            raise MotionError("no_handle", f"no hay una jaladera cerca del píxel ({u}, {v})")
        return best

    def grasp_handle(self, hand="auto", u=None, v=None, name="jaladera"):
        """Find the handle, plan a hooked hand onto it from above (the first wrist orientation that reaches it
        without collisions), close the fingers and hold it as fixed. The hand's grip is checked by contact."""
        obj = self._choose_handle(u, v)
        h = np.asarray(obj["handle"]["position"], float)
        sides = [self._pick_side(hand, h)] if hand != "auto" or len(self.arms) == 1 else (
            ["right", "left"] if h[1] < 0 else ["left", "right"])
        sides = [s_ for s_ in sides if s_ in self.arms]
        rgb, depth, K = self._frame()
        if depth is None:
            raise MotionError("no_depth", "grasp_handle necesita la imagen de profundidad")
        support = self._support_near(depth, K, h, HANDLE_CLEAR + 0.02, HANDLE_CLEAR + 0.08, pct=10)
        scene = self._scene(depth, K, target=h, support=support, r=HANDLE_CLEAR)
        errors, plan = [], None
        for side in sides:
            if self.held[side]:
                errors.append(MotionError("hand_full", f"la mano {side} ya sostiene '{self.held[side]['name']}'"))
                continue
            self._pts_now[side] = self._fingers_at(side, HAND_HOOK)
            try:
                segs, (pitch, yaw) = self._plan(side, [("free", h + [0, 0, HANDLE_ABOVE]), ("line", h)], scene=scene,
                                                carry=[False, False], orientations=HANDLE_ORIENTATIONS, grasp="arriba")
                plan = (side, segs, pitch, yaw)
                break
            except MotionError as e:
                errors.append(e)
            finally:
                self._pts_now[side] = None
        if plan is None:
            errors.sort(key=lambda e: 0 if e.reason in COLLISION_REASONS else 1)
            raise errors[0]
        side, segs, pitch, yaw = plan
        summary = (f"GRASP_HANDLE mano {side}: jaladera en x={h[0]:.3f} y={h[1]:+.3f} z={h[2]:+.3f} m, "
                   f"pitch {pitch:.0f}° yaw {yaw:.0f}°")
        pc = self.kin.pelvis_to_cam(h)
        ok, note = self.confirm(summary, annotate(rgb, [(*project(pc, K), "jaladera")] if pc[2] > 0.05 else []))
        if not ok:
            raise OperatorRejected(f"el operador rechazó el movimiento{': ' + note if note else ''}")
        self.log(summary)
        self._hand(side, HAND_HOOK, 0.6)
        self._play(side, segs)
        self.last_grasp[side] = "arriba"
        _, grip, _ = self.set_hand_to(side, HAND_CLOSE, name, fixed=True)
        if grip["held"] != name:
            self._hand(side, HAND_HOOK, 0.6)
            try:      # back up to the approach point, so the next try starts clear of the handle
                self._pts_now[side] = self._fingers_at(side, HAND_HOOK)
                back, _ = self._plan(side, [("line", h + [0, 0, HANDLE_ABOVE])], scene=scene,
                                     orientations=[(pitch, yaw)], grasp="arriba")
                self._play(side, back)
            except MotionError:
                pass
            finally:
                self._pts_now[side] = None
            raise MotionError("no_contact", f"los dedos de la mano {side} cerraron sin tocar la jaladera en "
                                            f"x={h[0]:.3f} y={h[1]:+.3f} z={h[2]:+.3f}; la mano quedó arriba de ella")
        self.held[side].update(pitch=pitch, yaw=yaw)
        data = dict(hand=side, handle=obj["handle"], pitch=pitch, yaw=yaw, held=name)
        return (f"La mano {side} sostiene la jaladera '{name}' (x={h[0]:.3f} y={h[1]:+.3f} z={h[2]:+.3f} m, "
                f"pitch {pitch:.0f}° yaw {yaw:.0f}°). Muévela con pull_until o push_until."), data, [self.look()]

    def _move_handle(self, side, distance, direction):
        """Move a held handle `distance` m along x (direction -1 pulls toward the robot, +1 pushes), in straight
        segments of up to HANDLE_STEP. A refused segment is retried with nearby wrist orientations, then
        shorter. Stops when the hand lets go or no segment of 1 cm works."""
        held = self.held[side]
        if not held or not held.get("fixed"):
            raise MotionError("not_holding_handle", f"la mano {side} no sostiene una jaladera; usa grasp_handle")
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        start = self.kin.fk(side, self.robot.arm_q()[sl]).translation
        pitch, yaw = held.get("pitch", 0.0), held.get("yaw", 0.0)
        moved, stop, last = 0.0, None, None
        for _ in range(4 * int(np.ceil(distance / HANDLE_STEP)) + 4):      # each pass advances or stops
            if distance - moved <= 0.002 or stop is not None:
                break
            here = self.kin.fk(side, self.robot.arm_q()[sl]).translation
            left = distance - moved
            step, shortest, done = min(HANDLE_STEP, left), min(0.01, left), False
            while step >= shortest and not done:
                target = here + [direction * step, 0, 0]
                for dp, dyw in HANDLE_TURNS:
                    try:
                        _, d, _ = self._pull(side, target, held["grasp"] or "arriba", pitch + dp, yaw + dyw,
                                             "line", HANDLE_CLEAR)
                    except MotionError as e:
                        last = e
                        continue
                    pitch, yaw, done = pitch + dp, yaw + dyw, True
                    advance = abs(d["reached"][0] - here[0])
                    moved += advance
                    if not d["holding"]:
                        stop = "la mano se soltó de la jaladera"
                    elif advance < 0.001:     # the plan is within IK tolerance, but the arm is at its reach limit
                        stop = "la mano ya no avanza (límite de alcance)"
                    break
                if not done:
                    step /= 2
            if not done:
                stop = f"ya no alcanza un tramo de 1 cm más ({last.reason if last else 'sin plan'})"
        if self.held[side]:
            self.held[side].update(pitch=pitch, yaw=yaw)
        verb = "Jalé" if direction < 0 else "Empujé"
        end = self.kin.fk(side, self.robot.arm_q()[sl]).translation
        data = dict(hand=side, requested_m=distance, moved_m=moved, holding=bool(self.held[side]), reached=end,
                    stopped=stop)
        return (f"{verb} la jaladera {moved*100:.1f} cm de {distance*100:.1f} cm pedidos con la mano {side}."
                + (f" Me detuve: {stop}." if stop else "")
                + ("" if self.held[side] else " La mano ya no sostiene la jaladera.")), data, [self.look()]

    def pull_until(self, side, distance):
        return self._move_handle(side, distance, -1.0)

    def push_until(self, side, distance):
        return self._move_handle(side, distance, +1.0)

    def status(self):
        def s(side):
            if side not in self.arms:
                return "bloqueada (no se mueve en esta sesión)"
            if not self.held[side]:
                return "vacía"
            return (f"sostiene la jaladera '{self.held[side]['name']}'" if self.held[side].get("fixed")
                    else f"sostiene '{self.held[side]['name']}'")
        return f"Mano izquierda: {s('left')}. Mano derecha: {s('right')}."

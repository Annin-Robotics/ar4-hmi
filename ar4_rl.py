"""Grip training by trial and error (reinforcement learning) for a single part.

A student picks one part (a practice shape or their own STL), the virtual robot practises
gripping it hundreds of times, and the best grip it finds is saved as a small policy file
that the real robot then uses to pick the real part.

Pieces (no Tk here, so it can be tested on its own):
  * Part       - the part's shape: surface samples, centre of mass, the side it rests on.
  * Gripper    - finger sizes of a parallel-jaw gripper.
  * score_grip - the REFEREE (the reward function). Plain geometry rules written by a person;
                 it does not learn. Deal-breakers give 0; otherwise a grip quality 0-1, and
                 a dice roll against it decides whether the part held.
  * GripSim    - one practice try: the learner's grip + the errors a real camera / placement
                 / robot would add, scored by the referee. Reward +1 held, 0 slipped or
                 missed, -1 crashed (table, finger or gripper body hit something).
  * learners   - RandomSearch, HillClimb, CrossEntropy (evolution). They only ever see
                 "I tried this grip and got this reward"; never the rules.
  * Trainer    - runs the learner against the sim on a thread and keeps the history.
  * save_policy / load_policy - the learned grip as JSON (policies/ folder).

Grip (action), always in the PART's own frame - the frame a camera can see:
  origin = centre of the part's outline seen from above, X = its long axis, Z up from the
  table. along = grip centre along X (mm); angle = how far the jaws are turned from
  "straight across the long axis" (deg, -90..90); height = TCP height above the table (mm),
  the same meaning as the AI's grip-height setting.
"""
import json
import math
import os
import shutil
import threading
import time

import numpy as np

FORMAT = "ar4-grip-policy"
POLICY_DIR_NAME = "policies"

# ------------------------------------------------------------------ built-in shapes
# The practice-mode test objects (AR4.py draws them with these too). Native frame: lying on
# the table, centred on the origin, long parts along local Y.
BUILTIN = {'pen': "Pen", 'wrench': "Wrench", 'block': "Block", 'ball': "Ball"}


def builtin_source(kind):
    """(vtk algorithm, half height mm) for a practice shape."""
    import vtk
    if kind == 'pen':
        src = vtk.vtkCylinderSource()          # axis along local Y
        src.SetRadius(6.0)
        src.SetHeight(140.0)
        src.SetResolution(28)
        half = 6.0
    elif kind == 'wrench':                     # flat handle along local Y, a round head at each end
        src = vtk.vtkAppendPolyData()
        handle = vtk.vtkCubeSource()
        handle.SetXLength(12.0)
        handle.SetYLength(110.0)
        handle.SetZLength(5.0)
        src.AddInputConnection(handle.GetOutputPort())
        for y, r in ((60.0, 15.0), (-63.0, 12.0)):
            c = vtk.vtkCylinderSource()
            c.SetRadius(r)
            c.SetHeight(6.0)
            c.SetResolution(28)
            tf = vtk.vtkTransform()
            tf.Translate(0.0, y, 0.0)
            tf.RotateX(90.0)                   # cylinder axis Y -> Z (lies flat)
            f = vtk.vtkTransformPolyDataFilter()
            f.SetInputConnection(c.GetOutputPort())
            f.SetTransform(tf)
            src.AddInputConnection(f.GetOutputPort())
        half = 3.0
    elif kind == 'block':
        src = vtk.vtkCubeSource()
        src.SetXLength(30.0)
        src.SetYLength(30.0)
        src.SetZLength(30.0)
        half = 15.0
    else:
        src = vtk.vtkSphereSource()
        src.SetRadius(16.0)
        src.SetThetaResolution(28)
        src.SetPhiResolution(20)
        half = 16.0
    return src, half


def _triangles(polydata):
    """(N, 3, 3) float array of the triangles of a vtkPolyData."""
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    tri = vtk.vtkTriangleFilter()
    tri.SetInputData(polydata)
    tri.PassLinesOff()
    tri.PassVertsOff()
    tri.Update()
    out = tri.GetOutput()
    if out.GetNumberOfPoints() == 0 or out.GetNumberOfPolys() == 0:
        raise ValueError("the model has no surface triangles")
    pts = vtk_to_numpy(out.GetPoints().GetData()).astype(float)
    conn = vtk_to_numpy(out.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
    return pts[conn]


def builtin_triangles(kind):
    src, _half = builtin_source(kind)
    src.Update()
    return _triangles(src.GetOutput())


def stl_triangles(path, scale=1.0):
    import vtk
    r = vtk.vtkSTLReader()
    r.SetFileName(str(path))
    r.Update()
    return _triangles(r.GetOutput()) * float(scale)


def polydata_from_triangles(tris):
    """vtkPolyData for (N, 3, 3) triangles (to draw a part in the virtual robot)."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    n = len(tris)
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(tris.reshape(-1, 3), dtype=float), deep=True))
    ids = np.empty((n, 4), dtype=np.int64)
    ids[:, 0] = 3
    ids[:, 1:] = np.arange(3 * n).reshape(n, 3)
    cells = vtk.vtkCellArray()
    cells.SetCells(n, numpy_to_vtkIdTypeArray(ids.ravel(), deep=True))
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    clean = vtk.vtkCleanPolyData()             # share corners so normals smooth properly
    clean.SetInputData(pd)
    norms = vtk.vtkPolyDataNormals()
    norms.SetInputConnection(clean.GetOutputPort())
    norms.SetFeatureAngle(45.0)
    norms.Update()
    return norms.GetOutput()


# ------------------------------------------------------------------ geometry helpers
def _rot_to(a, b):
    """Rotation matrix turning unit vector a onto unit vector b."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        p = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0, 1.0, 0])
        k = np.cross(a, p)
        k /= np.linalg.norm(k)
        return 2 * np.outer(k, k) - np.eye(3)  # 180 deg about k
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def _rz(deg):
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _centre_of_mass(tris):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    vol = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0
    total = vol.sum()
    span = np.ptp(tris.reshape(-1, 3), axis=0)
    if abs(total) > 1e-3 * max(float(np.prod(span)), 1e-9):
        com = (vol[:, None] * (a + b + c) / 4.0).sum(0) / total
        lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        if np.all(com >= lo - 1) and np.all(com <= hi + 1):
            return com
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)   # open mesh: surface centroid
    return (area[:, None] * (a + b + c) / 3.0).sum(0) / max(area.sum(), 1e-9)


def _hull_area_contains(xy, p):
    """(area, inside) of the convex hull of 2-D points xy; inside: p within it (+0.5 mm)."""
    import cv2
    h = cv2.convexHull(np.asarray(xy, np.float32))
    area = float(cv2.contourArea(h))
    if area < 1.0:                             # point / line contact (ball): balanced if over it
        d = np.min(np.linalg.norm(np.asarray(xy) - p, axis=1))
        return area, d < 1.5
    return area, cv2.pointPolygonTest(h, (float(p[0]), float(p[1])), True) >= -0.5


# ------------------------------------------------------------------ the part
class Part:
    """A part resting on the table, in its own frame (see the module docstring)."""

    def __init__(self, name, tris, source, prefer_native=False, seed=1):
        self.name = name
        self.source = source                   # {'kind': 'builtin', 'shape': ..} or {'kind': 'stl', ..}
        self.raw = np.asarray(tris, float)
        if len(self.raw) == 0:
            raise ValueError("the model is empty")
        self.seed = seed
        self.poses = self._rest_poses(prefer_native)
        self.pose_i = 0
        self.set_pose(0)

    # -- which side it lies on
    def _rest_poses(self, prefer_native):
        """Stable resting rotations, most stable (lowest centre of mass) first."""
        V = self.raw.reshape(-1, 3)
        com = _centre_of_mass(self.raw)
        a, b, c = self.raw[:, 0], self.raw[:, 1], self.raw[:, 2]
        n = np.cross(b - a, c - a)
        area = np.linalg.norm(n, axis=1)
        ok = area > 1e-9
        n = n[ok] / area[ok][:, None]
        area = area[ok]
        cands = [np.array([0, 0, -1.0])]
        # big flat faces: area-weighted clusters of face normals
        keys = np.round(n * 20).astype(int)
        acc = {}
        for k, ar, nn in zip(map(tuple, keys), area, n):
            e = acc.setdefault(k, [0.0, np.zeros(3)])
            e[0] += ar
            e[1] += ar * nn
        for _ar, v in sorted(acc.values(), key=lambda e: -e[0])[:14]:
            if np.linalg.norm(v) > 1e-9:
                cands.append(v / np.linalg.norm(v))
        # principal axes, both ways
        _, _, vt = np.linalg.svd(V - V.mean(0), full_matrices=False)
        for ax in vt:
            cands += [ax, -ax]
        poses = []
        for d in cands:
            R = _rot_to(d, np.array([0, 0, -1.0]))
            P = V @ R.T
            zmin = P[:, 2].min()
            sup = P[P[:, 2] < zmin + 0.6][:, :2]
            cm = R @ com
            _area, inside = _hull_area_contains(sup, cm[:2])
            h = cm[2] - zmin
            if any(abs(h - q[1]) < 0.5 and np.allclose(R @ np.array([0, 0, 1.0]), q[0] @ np.array([0, 0, 1.0]), atol=0.05)
                   for q in poses):
                continue
            poses.append((R, h, inside, len(poses) == 0))
        stable = [p for p in poses if p[2]] or sorted(poses, key=lambda p: p[1])[:1]
        stable.sort(key=lambda p: p[1])
        nat = [i for i, p in enumerate(stable) if p[3]]
        if nat and (prefer_native or stable[nat[0]][1] <= stable[0][1] * 1.1 + 0.5):
            stable.insert(0, stable.pop(nat[0]))   # the side it was modelled on, if about as stable
        return [p[0] for p in stable[:8]]

    def set_pose(self, i):
        """Lay the part on resting side i: frame, surface samples, centre of mass, sizes."""
        import cv2
        self.pose_i = int(i) % len(self.poses)
        R = self.poses[self.pose_i]
        T = self.raw @ R.T
        V = T.reshape(-1, 3)
        (cx, cy), (w, h), ang = cv2.minAreaRect(np.asarray(V[:, :2], np.float32))
        if w < h:                              # long side along X
            ang += 90.0
            w, h = h, w
        Rz = _rz(-ang)
        T = (T - np.array([cx, cy, 0])) @ Rz.T
        T[..., 2] -= T[..., 2].min()
        V = T.reshape(-1, 3)
        (cx2, cy2), _, _ = cv2.minAreaRect(np.asarray(V[:, :2], np.float32))
        T[..., 0] -= cx2
        T[..., 1] -= cy2
        self.tris = T
        self.R = Rz @ R
        V = T.reshape(-1, 3)
        self.lo, self.hi = V.min(0), V.max(0)
        self.size = self.hi - self.lo                       # length, width, height
        self.has_axis = self.size[0] >= 1.25 * max(self.size[1], 1e-6)
        # what a camera can tell about its turn: 'long' (long axis, not which end), 'square'
        # (a squarish outline: its sides, every 90 deg alike) or 'round' (nothing)
        hull = cv2.convexHull(np.asarray(V[:, :2], np.float32))
        fill = float(cv2.contourArea(hull)) / max(float(self.size[0] * self.size[1]), 1e-9)
        self.outline = 'long' if self.has_axis else ('square' if fill > 0.9 else 'round')
        self.com = _centre_of_mass(T)
        self.balance = None                    # (x, y) mm a person set, or None: the centre of mass
        self._sample()

    def balance_xy(self):
        """The balance point the referee scores against: the one a person set, else the
        centre of mass (seen from above, part frame)."""
        return np.asarray(self.balance if self.balance is not None else self.com[:2], float)

    def set_balance(self, xy):
        """Move the balance point to (x, y) mm in the part frame (kept within the part's
        outline box), or None to go back to the centre of mass."""
        if xy is None:
            self.balance = None
        else:
            self.balance = (float(np.clip(xy[0], self.lo[0], self.hi[0])),
                            float(np.clip(xy[1], self.lo[1], self.hi[1])))

    def flip(self):
        """Next resting side. Returns False when there is only one."""
        if len(self.poses) < 2:
            return False
        self.set_pose(self.pose_i + 1)
        return True

    def _sample(self):
        """Points on the surface (area-weighted) with their face normals - what the
        referee looks at."""
        rng = np.random.default_rng(self.seed)
        a, b, c = self.tris[:, 0], self.tris[:, 1], self.tris[:, 2]
        cr = np.cross(b - a, c - a)
        area = 0.5 * np.linalg.norm(cr, axis=1)
        ok = area > 1e-9
        a, b, c, cr, area = a[ok], b[ok], c[ok], cr[ok], area[ok]
        total = float(area.sum())
        n = int(min(max(total * 3.0, 8000), 60000))
        idx = rng.choice(len(area), size=n, p=area / total)
        r1, r2 = rng.random(n), rng.random(n)
        flip = r1 + r2 > 1
        r1[flip], r2[flip] = 1 - r1[flip], 1 - r2[flip]
        pts = a[idx] + (b[idx] - a[idx]) * r1[:, None] + (c[idx] - a[idx]) * r2[:, None]
        nrm = cr[idx] / (2 * area[idx])[:, None]
        cn = np.repeat(cr / (2 * area)[:, None], 3, axis=0)   # corners count too
        self.pts = np.vstack([pts, np.vstack([a, b, c])])
        self.nrm = np.vstack([nrm, cn])
        self.area = total

    def describe(self):
        L, W, H = self.size
        txt = (f"{L:.0f} x {W:.0f} x {H:.0f} mm (long x wide x high), centre of mass "
               f"{self.com[0]:+.0f} mm along, {self.com[2]:.0f} mm up; "
               f"resting side {self.pose_i + 1} of {len(self.poses)}")
        if self.balance is not None:
            txt += (f"\nYour balance point: {self.balance[0]:+.0f} mm along, "
                    f"{self.balance[1]:+.0f} mm across")
        return txt


def make_part(name, source, scale=1.0, pose=0):
    """Part from a source dict: {'kind': 'builtin', 'shape': 'pen'} or {'kind': 'stl', 'path': ...}."""
    if source.get('kind') == 'builtin':
        tris = builtin_triangles(source['shape'])
        p = Part(name, tris, dict(source), prefer_native=True)
    else:
        tris = stl_triangles(source['path'], scale)
        p = Part(name, tris, dict(source, scale=float(scale)))
    if pose:
        p.set_pose(pose)
    return p


# ------------------------------------------------------------------ the gripper
GRIPPER_DEFAULTS = {
    'open': 40.0,         # gap between the jaws when open (mm)
    'finger_w': 18.0,     # finger width, along the jaw face (mm)
    'finger_t': 6.0,      # finger thickness (mm)
    'pad': 15.0,          # gripping face length, up from the tip (mm)
    'finger_len': 20.0,   # tip to gripper body (mm)
    'tip_below': 4.0,     # fingertips sit this far below the TCP (mm)
    'min_hold': 1.0,      # thinner than this between the jaws = closed on nothing (mm)
}
GRIPPER_LABELS = {
    'open': "Jaw opening (mm)", 'finger_w': "Finger width (mm)", 'finger_t': "Finger thickness (mm)",
    'pad': "Gripping face length (mm)", 'finger_len': "Finger length, tip to body (mm)",
    'tip_below': "Fingertips below the TCP (mm)", 'min_hold': "Thinnest it can hold (mm)",
}


def gripper(d=None):
    g = dict(GRIPPER_DEFAULTS)
    for k, v in (d or {}).items():
        if k in g:
            try:
                g[k] = float(v)
            except (TypeError, ValueError):
                pass
    return g


# ------------------------------------------------------------------ the referee
RULE_DEFAULTS = {
    'square': 1.0,        # weights: 0 switches a rule off, 2 makes it twice as strict
    'balance': 2.0,       # 2: the gentle balance curve alone barely steers the learner to the centre
    'depth': 1.0,
    'contact_mm': 1.5,    # deal-breaker: less contact height than this = only touching an edge
    'best_odds': 0.97,    # even a perfect grip fails now and then
}
RULE_LABELS = {
    'square': "Fingers square to the part (weight)",
    'balance': "Near the balance point (weight)",
    'depth': "Deep enough (weight)",
    'contact_mm': "Least contact height, deal-breaker (mm)",
    'best_odds': "Best possible odds (0-1)",
}
CRASHES = ('table', 'finger', 'body')


def rules(d=None):
    r = dict(RULE_DEFAULTS)
    for k, v in (d or {}).items():
        if k in r:
            try:
                r[k] = float(v)
            except (TypeError, ValueError):
                pass
    return r


def score_grip(part, g_xy, jaw_deg, tcp_h, grip, rule):
    """THE RULES. Grip centre g_xy and jaw closing direction jaw_deg in the part frame, TCP
    height tcp_h above the table. Returns a dict: quality 0-1, fail (None or one of
    'table', 'finger', 'body', 'nothing', 'edge'), why (a sentence), scores, width."""
    out = {'quality': 0.0, 'fail': None, 'scores': {}, 'width': None}
    tip = tcp_h - grip['tip_below']
    if tip < -0.5:
        out.update(fail='table', why=f"the fingertips hit the table ({-tip:.0f} mm too low)")
        return out
    t = math.radians(jaw_deg)
    c = np.array([math.cos(t), math.sin(t)])          # jaws close along c
    s_dir = np.array([-c[1], c[0]])                   # along the jaw face
    d = part.pts[:, :2] - np.asarray(g_xy, float)
    u = d @ c
    s = d @ s_dir
    z = part.pts[:, 2]
    half_open, fw = grip['open'] / 2.0, grip['finger_w'] / 2.0
    in_face = np.abs(s) <= fw
    # deal-breakers: the open fingers come down - do they land on the part?
    finger = in_face & (np.abs(u) > half_open + 0.3) & (np.abs(u) < half_open + grip['finger_t']) & \
        (z > tip + 0.3) & (z < tip + grip['finger_len'])
    if finger.any():
        out.update(fail='finger', why="a finger lands on the part (too wide here for the open "
                                      "jaws, or the grip is off-centre)")
        return out
    body = (np.abs(u) < half_open + grip['finger_t']) & (np.abs(s) < fw + 4.0) & \
        (z >= tip + grip['finger_len'])
    if body.any():
        out.update(fail='body', why="the gripper body hits the top of the part (gripping too low "
                                    "for such a tall part)")
        return out
    band = in_face & (np.abs(u) <= half_open) & (z >= tip) & (z <= tip + grip['pad'])
    if band.sum() < 3:
        out.update(fail='nothing', why="the jaws closed on nothing (missed the part, or gripping "
                                       "above it)")
        return out
    ub = u[band]
    umin, umax = float(ub.min()), float(ub.max())
    width = umax - umin
    out['width'] = width
    if width < grip['min_hold']:
        out.update(fail='nothing', why=f"the jaws closed on nothing (only {width:.1f} mm of part "
                                       "between them)")
        return out
    left = band.copy()
    left[band] = ub <= umin + 1.0
    right = band.copy()
    right[band] = ub >= umax - 1.0
    hc = min(float(np.ptp(z[left])), float(np.ptp(z[right]))) + 0.5
    if hc < rule['contact_mm']:
        out.update(fail='edge', why=f"only touching an edge ({hc:.1f} mm of contact height)")
        return out
    # quality: each rule 0..1
    sq = 1.0
    for side in (left, right):                         # top / bottom faces don't grip: skip them
        n_side = part.nrm[side]
        n_side = n_side[np.abs(n_side[:, 2]) < 0.8]
        sq *= float(np.mean(np.abs(n_side[:, :2] @ c))) if len(n_side) else 0.3
    face_h = min(0.6 * grip['pad'], 0.5 * max(part.size[2], 1.0))   # enough for a curved part too
    depth = min(1.0, hc / max(face_h, 1.0))
    span_s = min(float(np.ptp(s[left])), float(np.ptp(s[right])))
    arm = abs(float((part.balance_xy() - np.asarray(g_xy, float)) @ s_dir))
    r = arm / (span_s / 2.0 + 8.0)
    balance = 1.0 / (1.0 + (r / 2.5) ** 2)
    scores = {'square': sq, 'balance': balance, 'depth': depth}
    q = rule['best_odds']
    for k, v in scores.items():
        q *= max(v, 1e-6) ** rule[k]
    out.update(quality=float(q), scores=scores,
               why=f"square {sq:.2f} · balance {balance:.2f} · depth {depth:.2f} -> {q:.0%} chance")
    return out


# ------------------------------------------------------------------ one practice try
# The reward the learner gets for one try. 'slipped' is partial credit: the jaws closed on
# the part (a real gripper can tell - it stopped closing early) but it fell out. Without it
# nearly every early try scores the same 0 and the learner has nothing to go on.
REWARDS = {'held': 1.0, 'slipped': 0.2, 'missed': 0.0, 'crash': -1.0}
REWARD_LABELS = {'held': "Reward: it held", 'slipped': "Reward: touched it, but it slipped",
                 'missed': "Reward: closed on nothing", 'crash': "Reward: crashed (table / finger / body)"}
NOISE_DEFAULTS = {
    'camera': {'pos': 3.0, 'ang': 4.0, 'h': 1.0},    # camera finds it
    'placed': {'pos': 4.0, 'ang': 6.0, 'h': 1.0},    # a person puts it on a marked spot
}


class GripSim:
    """Practice tries on the virtual part.

    mode: 'camera' - the camera finds the part: it sees its centre and long axis (a few mm
                     and degrees off), but not which END is which, so half the time the
                     grip lands mirrored; a part without a long axis is seen at a random turn.
          'placed' - a person lays it on a marked spot the way the picture shows (a bit off).
    """

    def __init__(self, part, grip=None, rule=None, mode='camera', noise=None, ends_known=False, seed=None,
                 rewards=None):
        self.part = part
        self.grip = gripper(grip)
        self.rule = rules(rule)
        self.rewards = dict(REWARDS, **{k: float(v) for k, v in (rewards or {}).items() if k in REWARDS})
        self.mode = mode if mode in NOISE_DEFAULTS else 'camera'
        self.noise = dict(NOISE_DEFAULTS[self.mode], **(noise or {}))
        self.ends_known = bool(ends_known)
        self.rng = np.random.default_rng(seed)
        L, _W, H = part.size
        self.ranges = {'along': (-L / 2.0, L / 2.0), 'angle': (-90.0, 90.0),
                       'height': (0.0, H + self.grip['tip_below'] + 5.0)}

    # actions: normalised [0, 1]^3 for the learners <-> mm / degrees
    def to_grip(self, a01):
        a = np.clip(np.asarray(a01, float), 0.0, 1.0)
        out = {}
        for v, (k, (lo, hi)) in zip(a, self.ranges.items()):
            out[k] = lo + v * (hi - lo)
        return out

    def to_a01(self, grip):
        return np.array([(grip[k] - lo) / (hi - lo) if hi > lo else 0.5
                         for k, (lo, hi) in self.ranges.items()])

    def where(self, grip, rng=None):
        """What the grip really is on the part, after the errors: (g_xy, jaw_deg, tcp_h)."""
        rng = rng or self.rng
        n = self.noise
        err = rng.normal(0.0, n['ang'])
        if self.mode == 'camera':
            if self.part.outline == 'round':
                err = rng.uniform(0.0, 360.0)
            elif self.part.outline == 'square':
                err += 90.0 * int(rng.integers(4))
            elif not self.ends_known and rng.random() < 0.5:
                err += 180.0
        t = math.radians(err)
        c, s = math.cos(t), math.sin(t)
        gx, gy = grip['along'], 0.0
        g = np.array([c * gx - s * gy, s * gx + c * gy]) + rng.normal(0.0, n['pos'], 2)
        jaw = 90.0 + grip['angle'] + err
        return g, jaw, grip['height'] + rng.normal(0.0, n['h'])

    def trial(self, grip, rng=None):
        """One try. Returns (reward, info)."""
        rng = rng or self.rng
        g, jaw, h = self.where(grip, rng)
        res = score_grip(self.part, g, jaw, h, self.grip, self.rule)
        if res['fail']:
            held = False
            reward = self.rewards['crash'] if res['fail'] in CRASHES else (
                self.rewards['missed'] if res['fail'] == 'nothing' else self.rewards['slipped'])
        else:
            held = bool(rng.random() < res['quality'])
            reward = self.rewards['held'] if held else self.rewards['slipped']
        res.update(held=held, reward=reward, at=(float(g[0]), float(g[1]), float(jaw), float(h)))
        return reward, res

    def success_rate(self, grip, n=60, seed=None):
        rng = np.random.default_rng(seed)
        return sum(self.trial(grip, rng)[1]['held'] for _ in range(n)) / float(n)


def rule_code():
    """The source that scores every try, as it runs (for the 'See the code' window):
    GripSim.trial (one try: errors, referee, dice roll, reward) and score_grip (the referee)."""
    import inspect
    return [("GripSim.trial - one practice try", inspect.getsource(GripSim.trial)),
            ("score_grip - the referee's rules", inspect.getsource(score_grip))]


# ------------------------------------------------------------------ learners
# The angle (index 1) is circular: -90 and +90 degrees are the same jaw position.
CIRC = 1


def _wrap01(a):
    a = np.array(a, float)
    a[CIRC] %= 1.0
    for i in range(len(a)):
        if i != CIRC:
            a[i] = min(1.0, max(0.0, a[i]))
    return a


def _dist(A, b):
    d = np.abs(np.asarray(A, float) - b)
    d[..., CIRC] = np.minimum(d[..., CIRC], 1.0 - d[..., CIRC])
    return d


def _circ_mean(v):
    ang = np.asarray(v) * 2 * math.pi
    return (math.atan2(np.sin(ang).mean(), np.cos(ang).mean()) / (2 * math.pi)) % 1.0


class RandomSearch:
    """Baseline: try grips at random; the best is the area where tries held most often
    (nearby tries are averaged, so one lucky try doesn't win)."""
    name = "Random search"
    about = ("Tries grips completely at random and remembers how each went. It doesn't use "
             "what it learned to choose the next try, so it improves slowly - the baseline "
             "the smarter methods must beat.")

    def __init__(self, rng):
        self.rng = rng
        self.A, self.R = [], []
        self._pending = None

    def propose(self):
        self._pending = self.rng.random(3)
        return self._pending

    def observe(self, reward):
        self.A.append(self._pending)
        self.R.append(reward)

    def best(self):
        if not self.A:
            return np.full(3, 0.5), 0.0
        A, R = np.array(self.A[-1500:]), np.array(self.R[-1500:])
        k = np.exp(-0.5 * (np.linalg.norm(_dist(A[:, None, :], A[None, :, :]), axis=2) / 0.08) ** 2)
        est = (k @ R) / (k.sum(1) + 1.0)        # average reward nearby (+1 imaginary 0 try)
        i = int(np.argmax(est))
        return A[i], float(est[i])


class HillClimb:
    """Keep a current grip; try a small change several times; keep the change if it held
    more often. Steps grow after a success and shrink after a failure."""
    name = "Hill climbing"
    about = ("Starts from one grip, tries a small change a few times and keeps it if it worked "
             "more often. Fast, but it can get stuck on a 'hill' that isn't the highest one.")
    K = 5

    def __init__(self, rng):
        self.rng = rng
        self.cur = rng.random(3)
        self.cur_sum, self.cur_n = 0.0, 0
        self.step = 0.25
        self.cand = self.cur.copy()
        self.c_sum, self.c_n = 0.0, 0
        self.round = 0
        self.retest = True                       # first: measure the start grip

    def propose(self):
        return self.cur if self.retest else self.cand

    def observe(self, reward):
        held = float(reward)                     # average reward, not just "held"
        if self.retest:
            self.cur_sum += held
            self.cur_n += 1
            if self.cur_n % 3 == 0:                   # 3 more tries of the current grip
                self.retest = False
                self._new_candidate()
            return
        self.c_sum += held
        self.c_n += 1
        if self.c_n >= self.K:
            if self.c_sum / self.c_n >= self.cur_sum / max(self.cur_n, 1):
                self.cur, self.cur_sum, self.cur_n = self.cand, self.c_sum, self.c_n
                self.step = min(0.3, self.step * 1.15)
            else:
                self.step = max(0.03, self.step * 0.8)
            self.round += 1
            self.retest = self.round % 3 == 0     # re-measure the current one now and then
            self._new_candidate()

    def _new_candidate(self):
        self.cand = _wrap01(self.cur + self.rng.normal(0.0, self.step, 3))
        self.c_sum, self.c_n = 0.0, 0

    def best(self):
        return self.cur, self.cur_sum / max(self.cur_n, 1)


class CrossEntropy:
    """Evolution: try a population of grips around a guess, keep the best quarter, move the
    guess to them and narrow the search. Repeat."""
    name = "Evolution (cross-entropy)"
    about = ("Tries a whole 'generation' of grips spread around its guess, keeps the best few "
             "and breeds the next generation around them, narrowing in each time. Slower to "
             "start, but good at finding the best area.")
    POP, REPS, ELITE = 16, 3, 4

    def __init__(self, rng):
        self.rng = rng
        self.mu = np.full(3, 0.5)
        self.sd = np.array([0.3, 0.3, 0.3])
        self.best_rate = 0.0
        self._new_generation()

    def _new_generation(self):
        self.pop = [_wrap01(self.mu + self.rng.normal(0.0, 1.0, 3) * self.sd) for _ in range(self.POP)]
        self.sums = [0.0] * self.POP
        self.i, self.rep = 0, 0

    def propose(self):
        return self.pop[self.i]

    def observe(self, reward):
        self.sums[self.i] += reward
        self.rep += 1
        if self.rep >= self.REPS:
            self.rep = 0
            self.i += 1
            if self.i >= self.POP:
                order = np.argsort(self.sums)[::-1][:self.ELITE]
                elite = np.array([self.pop[j] for j in order])
                mu = elite.mean(0)
                mu[CIRC] = _circ_mean(elite[:, CIRC])
                sd = np.sqrt((_dist(elite, mu) ** 2).mean(0))
                self.mu, self.sd = mu, np.maximum(sd, 0.02)
                self.best_rate = max(0.0, float(np.mean([self.sums[j] for j in order])) / self.REPS)
                self._new_generation()

    def best(self):
        return self.mu, self.best_rate


LEARNERS = {cls.name: cls for cls in (RandomSearch, HillClimb, CrossEntropy)}


# ------------------------------------------------------------------ the training run
class Trainer:
    """Runs a learner against a GripSim on a thread. history: one dict per try; tests: the
    learner's current best grip measured every `test_every` tries (not counted as tries)."""

    def __init__(self, sim, learner_name, tries=300, seed=None, test_every=20, test_n=50, final_n=150,
                 final_k=5):
        self.sim = sim
        self.rng = np.random.default_rng(seed)
        self.learner = LEARNERS.get(learner_name, CrossEntropy)(self.rng)
        self.tries = int(tries)
        self.test_every, self.test_n = int(test_every), int(test_n)
        self.final_n, self.final_k = int(final_n), int(final_k)
        self.history, self.tests = [], []
        self.lock = threading.Lock()
        self.stop_flag = False
        self.done = False
        self.error = None
        self.started = time.time()
        self.thread = None
        self.delay = 0.0                       # seconds per try (slow motion for watching)

    def start(self):
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_flag = True

    def _run(self):
        try:
            for i in range(self.tries):
                if self.stop_flag:
                    break
                a = self.learner.propose()
                g = self.sim.to_grip(a)
                reward, info = self.sim.trial(g, self.rng)
                self.learner.observe(reward)
                rec = {'n': i + 1, 'a': [float(v) for v in a], 'grip': g, 'reward': reward,
                       'held': info['held'], 'fail': info['fail'], 'why': info.get('why', ''),
                       'quality': info['quality'], 'at': info['at']}
                test = None
                if (i + 1) % self.test_every == 0 or i + 1 == self.tries:
                    test = self._test()
                with self.lock:
                    self.history.append(rec)
                    if test:
                        self.tests.append(test)
                if self.delay:
                    time.sleep(self.delay)
            t = self._final()
            with self.lock:
                if self.tests and self.tests[-1]['n'] == t['n']:
                    self.tests[-1] = t
                else:
                    self.tests.append(t)
        except Exception as e:                 # shown in the window
            self.error = f"{type(e).__name__}: {e}"
        finally:
            self.done = True

    def _test(self):
        a, _est = self.learner.best()
        g = self.sim.to_grip(a)
        rate = self.sim.success_rate(g, self.test_n, seed=int(self.rng.integers(1 << 30)))
        return {'n': len(self.history) + 1, 'grip': g, 'a': [float(v) for v in a], 'rate': rate}

    def _final(self):
        """Run-off: the learner's favourite now and its favourites at the last few tests, each
        tried final_n times with the same luck; the best one is the learned grip. (50 tries
        alone can't tell a 90% grip from an 85% one.)"""
        a, _est = self.learner.best()
        cands = [[float(v) for v in a]] + [t['a'] for t in self.tests[-self.final_k:]]
        uniq = []
        for c in cands:
            if not any(np.allclose(c, u, atol=1e-3) for u in uniq):
                uniq.append(c)
        seed = int(self.rng.integers(1 << 30))
        best = None
        for c in uniq:
            g = self.sim.to_grip(c)
            rate = self.sim.success_rate(g, self.final_n, seed=seed)
            if best is None or rate > best['rate']:
                best = {'n': len(self.history), 'grip': g, 'a': c, 'rate': rate, 'final': True,
                        'compared': len(uniq)}
        return best

    def snapshot(self):
        with self.lock:
            return list(self.history), list(self.tests)

    def best(self):
        """(grip, measured success rate) of the latest test."""
        with self.lock:
            if self.tests:
                t = self.tests[-1]
                return t['grip'], t['rate']
        a, est = self.learner.best()
        return self.sim.to_grip(a), est


# ------------------------------------------------------------------ policy files
def policy_dir(base):
    d = os.path.join(base, POLICY_DIR_NAME)
    os.makedirs(d, exist_ok=True)
    return d


def _safe(name):
    s = "".join(ch if ch.isalnum() or ch in "-_ " else "_" for ch in name).strip().replace(" ", "_")
    return s[:60] or "part"


def save_policy(base, part, sim, method, grip, rate, tries, results=None, path=None, colour=None):
    """Write the learned grip as JSON (and copy an STL next to it, so the file is complete).
    Returns the path."""
    d = policy_dir(base)
    path = path or os.path.join(d, _safe(part.name) + ".json")
    src = dict(part.source)
    if src.get('kind') == 'stl':
        stl = os.path.join(d, _safe(part.name) + ".stl")
        if os.path.abspath(src['path']) != os.path.abspath(stl):
            shutil.copyfile(src['path'], stl)
        src['path'] = os.path.basename(stl)
    data = {
        'format': FORMAT, 'version': 1, 'name': part.name, 'saved': time.strftime("%Y-%m-%d %H:%M"),
        'part': {'source': src, 'pose': part.pose_i, 'size_mm': [round(float(v), 1) for v in part.size],
                 'colour': colour,
                 'balance': None if part.balance is None else [round(float(v), 2) for v in part.balance]},
        'grip': {k: round(float(v), 2) for k, v in grip.items()},
        'virtual_success': round(float(rate), 3),
        'training': {'method': method, 'tries': int(tries), 'where': sim.mode,
                     'noise': sim.noise, 'ends_known': sim.ends_known, 'rewards': sim.rewards},
        'gripper': sim.grip, 'rules': sim.rule,
        'results': results or [],
        'about': "Learned by trial and error on the virtual robot. grip: along = mm along the "
                 "part's long axis from the centre of its outline; angle = jaw turn from "
                 "straight across the long axis (deg); height = TCP above the table (mm).",
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    return path


def load_policy(path):
    """(data, part) from a policy file."""
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if data.get('format') != FORMAT:
        raise ValueError("not a grip policy file")
    src = dict(data['part']['source'])
    if src.get('kind') == 'stl':
        p = src['path']
        if not os.path.isabs(p):
            p = os.path.join(os.path.dirname(os.path.abspath(path)), p)
        src['path'] = p
    part = make_part(data['name'], src, src.get('scale', 1.0), data['part'].get('pose', 0))
    if data['part'].get('balance') is not None:
        part.set_balance(data['part']['balance'])
    return data, part


def add_result(path, where, ok):
    """Append one real / virtual pick result to a policy file."""
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    data.setdefault('results', []).append({'time': time.strftime("%Y-%m-%d %H:%M"), 'robot': where,
                                           'held': bool(ok)})
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    return data['results']


# ------------------------------------------------------------------ colour finder
# "Trained Model" on the AI tab finds its part without an AI: by colour, in plain OpenCV.
# Hue ranges are OpenCV's 0-180 scale; S and V 0-255. (lo, hi) pairs, red wraps around 0.
COLOUR_HSV = {
    'red':    [((0, 90, 60), (9, 255, 255)), ((170, 90, 60), (180, 255, 255))],
    'orange': [((10, 110, 80), (21, 255, 255))],
    'yellow': [((22, 90, 90), (36, 255, 255))],
    'green':  [((37, 70, 40), (88, 255, 255))],
    'blue':   [((95, 90, 40), (130, 255, 255))],
    'purple': [((131, 60, 40), (165, 255, 255))],
    'white':  [((0, 0, 200), (180, 40, 255))],
    'black':  [((0, 0, 0), (180, 255, 55))],
}


def colour_rule(colour):
    """The rule in words, for the trace: which pixels count as this colour."""
    rng = COLOUR_HSV.get(colour)
    if not rng:
        return f"unknown colour '{colour}'"
    return " or ".join(f"hue {lo[0]}-{hi[0]}, saturation {lo[1]}-{hi[1]}, brightness {lo[2]}-{hi[2]}"
                       for lo, hi in rng) + " (OpenCV HSV scale: hue 0-180)"


def find_colour(bgr, colour, label="part", min_frac=0.0004, keep=4):
    """Patches of `colour` in a BGR photo, biggest first, in the same form the AI's object
    finder gives: {'label', 'point': [y, x], 'box_2d': [ymin, xmin, ymax, xmax], 'ends':
    [[y, x], [y, x]] for a long patch} - all 0-1000 of the image size. Programmed, not learned:
    a fixed colour range, then the outline of each patch."""
    import cv2
    rng = COLOUR_HSV.get(colour)
    if bgr is None or not rng:
        return []
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros((h, w), np.uint8)
    for lo, hi in rng:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = max(3, int(round(min(w, h) / 240.0)) | 1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((2 * k + 1, 2 * k + 1), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in sorted(cs, key=cv2.contourArea, reverse=True)[:keep]:
        area = cv2.contourArea(c)
        if area < min_frac * w * h:
            break
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(c)
        x0, y0, bw, bh = cv2.boundingRect(c)
        ny, nx = 1000.0 / h, 1000.0 / w
        it = {'label': label, 'point': [cy * ny, cx * nx],
              'box_2d': [y0 * ny, x0 * nx, (y0 + bh) * ny, (x0 + bw) * nx],
              'area_px': int(area)}
        if max(rw, rh) > 1.6 * max(min(rw, rh), 1.0):          # long: the two ends of its long side
            t = math.radians(ang if rw >= rh else ang + 90.0)
            half = max(rw, rh) / 2.0
            dx, dy = math.cos(t) * half, math.sin(t) * half
            it['ends'] = [[(cy - dy) * ny, (cx - dx) * nx], [(cy + dy) * ny, (cx + dx) * nx]]
        out.append(it)
    return out


def result_summary(results):
    out = []
    for where in ('virtual', 'real'):
        r = [x['held'] for x in results if x.get('robot') == where]
        if r:
            out.append(f"{where} robot {sum(r)}/{len(r)} held")
    return ", ".join(out)

"""
ar4_camcal.py - camera-to-robot geometry and calibration for the AI Assist tab.

The robot-mounted camera is modelled as a pinhole camera with one radial lens-distortion
term (k1):

    camera pose  = TCP pose (forward kinematics) x mount offset/rotation (tool frame)
    pixel        -> normalized image point (focal length from the horizontal FOV)
                 -> undistorted with k1
                 -> ray from the camera -> intersection with the table plane Z = table_z

Calibration: the user marks an object in a photo and then jogs the tool tip onto it. Each
pair (pixel, robot X/Y) is one point. fit() adjusts FOV, mount rotation about the optical
axis, mount offset X/Y (and optionally k1) so the predicted X/Y match the touched X/Y.

Only numpy; no GUI code, so it can be tested on its own.
"""

import math

import numpy as np

FIT_LIMITS = {"fov": (20.0, 170.0), "k1": (-0.8, 0.8)}


def wrap90(deg):
    """Angle -> (-90, 90]: a two-jaw gripper is the same turned by 180 degrees."""
    d = (float(deg) + 90.0) % 180.0 - 90.0
    return 90.0 if d == -90.0 else d


def wrap180(deg):
    d = (float(deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def euler_zyx(rz, ry, rx):
    """AR4 Rz/Ry/Rx in degrees -> rotation matrix R = Rz * Ry * Rx."""
    z, y, x = map(math.radians, (rz, ry, rx))
    Rz = np.array([[math.cos(z), -math.sin(z), 0], [math.sin(z), math.cos(z), 0], [0, 0, 1]])
    Ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(x), -math.sin(x)], [0, math.sin(x), math.cos(x)]])
    return Rz @ Ry @ Rx


def mount_matrix(p):
    """Camera pose in the TCP frame from a params dict (ox oy oz mm, rz ry rx deg)."""
    H = np.eye(4)
    H[:3, :3] = euler_zyx(p["rz"], p["ry"], p["rx"])
    H[:3, 3] = [p["ox"], p["oy"], p["oz"]]
    return H


def focal(width, fov_deg):
    """Focal length in pixels from the horizontal field of view."""
    return (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)


def undistort(x, y, k1):
    """Distorted normalized point -> undistorted (model: distorted = undistorted*(1+k1 r^2))."""
    if not k1:
        return x, y
    xu, yu = x, y
    for _ in range(8):
        s = 1.0 + k1 * (xu * xu + yu * yu)
        if s <= 0.05:
            break
        xu, yu = x / s, y / s
    return xu, yu


def pixel_to_table(u, v, w, h, f, k1, cam_W, table_z):
    """Pixel (u, v) of a w x h image -> robot (X, Y) on the plane Z = table_z.
    Raises ValueError when the ray does not hit the table in front of the camera."""
    x, y = undistort((u - w / 2.0) / f, (v - h / 2.0) / f, k1)
    d = cam_W[:3, :3] @ np.array([x, y, 1.0])
    o = cam_W[:3, 3]
    if abs(d[2]) < 1e-9 or (table_z - o[2]) / d[2] <= 0:
        raise ValueError("That point is not on the table (the camera is not looking down at it)")
    p = o + d * ((table_z - o[2]) / d[2])
    return float(p[0]), float(p[1])


def predict(point, params, table_z):
    """Robot X/Y predicted for one calibration point with the given params."""
    cam_W = np.asarray(point["tcp_W"], float) @ mount_matrix(params)
    return pixel_to_table(point["u"], point["v"], point["w"], point["h"],
                          focal(point["w"], params["fov"]), params.get("k1", 0.0), cam_W, table_z)


def errors(points, params, table_z):
    """Distance in mm between predicted and touched X/Y for each point (inf if no hit)."""
    out = []
    for q in points:
        try:
            X, Y = predict(q, params, table_z)
            out.append(math.hypot(X - q["X"], Y - q["Y"]))
        except ValueError:
            out.append(float("inf"))
    return out


def _residuals(vec, names, base, points, table_z):
    p = dict(base)
    p.update(zip(names, vec))
    out = []
    for q in points:
        try:
            X, Y = predict(q, p, table_z)
            out += [X - q["X"], Y - q["Y"]]
        except ValueError:
            out += [1e4, 1e4]
    for n, (lo, hi) in FIT_LIMITS.items():     # soft walls keep the fit physical
        if n in names:
            val = p[n]
            out.append(0.0 if lo <= val <= hi else 1e3 * min(abs(val - lo), abs(val - hi)))
    return np.array(out, float)


def _levenberg_marquardt(fun, x0, iters=200):
    x = np.array(x0, float)
    r = fun(x)
    cost = float(r @ r)
    lam = 1e-3
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        for i in range(x.size):
            step = 1e-5 * max(1.0, abs(x[i]))
            xp = x.copy()
            xp[i] += step
            J[:, i] = (fun(xp) - r) / step
        A, g = J.T @ J, J.T @ r
        improved = False
        while lam < 1e10:
            try:
                dx = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            xn = x + dx
            rn = fun(xn)
            cn = float(rn @ rn)
            if cn < cost:
                x, r, cost = xn, rn, cn
                lam = max(lam / 3.0, 1e-12)
                improved = True
                break
            lam *= 4.0
        if not improved or np.linalg.norm(dx) < 1e-8 * (1.0 + np.linalg.norm(x)):
            break
    return x, cost


def fit(points, params, table_z, fit_k1=False):
    """Fit FOV, mount rotation Rz, mount offset X/Y (and k1) to the calibration points.

    points: list of dicts u, v (pixels), w, h (image size), tcp_W (4x4 TCP pose at the
            photo), X, Y (robot mm where the tool tip touched the object).
    params: current settings: fov, rz, ry, rx, ox, oy, oz, k1.
    Returns dict(params, errors_before, errors_after, rms_before, rms_after).
    """
    if len(points) < 3:
        raise ValueError("Record at least 3 points (5 or more spread over the image is better).")
    if fit_k1 and len(points) < 6:
        raise ValueError("Lens distortion needs at least 6 points.")
    base = {k: float(params.get(k, 0.0) or 0.0) for k in ("fov", "rz", "ry", "rx", "ox", "oy", "oz", "k1")}
    names = ["fov", "rz", "ox", "oy"] + (["k1"] if fit_k1 else [])
    best = None
    for turn in (0.0, 90.0, -90.0, 180.0):      # the camera may be turned a quarter off
        start = dict(base, rz=wrap180(base["rz"] + turn))
        x, cost = _levenberg_marquardt(
            lambda v: _residuals(v, names, base, points, table_z), [start[n] for n in names])
        if best is None or cost < best[1]:
            best = (x, cost)
    new = dict(base)
    new.update(zip(names, (float(v) for v in best[0])))
    new["rz"] = wrap180(new["rz"])

    def rms(e):
        finite = [v for v in e if math.isfinite(v)]
        return math.sqrt(sum(v * v for v in finite) / len(finite)) if finite else float("inf")

    eb, ea = errors(points, base, table_z), errors(points, new, table_z)
    return {"params": new, "errors_before": eb, "errors_after": ea,
            "rms_before": rms(eb), "rms_after": rms(ea)}


def jaw_offset(part_axis_deg, gripper_yaw_deg):
    """Gripper jaw offset from one alignment: the part's long axis (robot frame, degrees)
    and the yaw at which the jaws straddle it. The plain rule turns the jaws 90 degrees
    across the axis; the offset is what has to be added to that rule."""
    return wrap90(float(gripper_yaw_deg) - wrap90(float(part_axis_deg) + 90.0))

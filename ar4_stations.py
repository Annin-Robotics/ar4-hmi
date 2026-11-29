"""Tool stations for the AI Assist tab: vertical tool racks the robot fetches tools from and
returns them to, plus the user's tool list (colour tag, station, slot, where it is now).

Kept in ai_stations.json next to the program. Pure data - no robot or Tk code here, so the
AI thread and the Tk thread can both use it (every method takes the lock).

Geometry conventions (robot base frame, mm):
  side      which side of the robot the rack is on: "+X" (in front), "-X", "+Y" (robot's
            left), "-Y" (robot's right). The rack face is the plane  axis = face.
  into      unit vector from the robot toward the rack (the gripper points this way to grip).
  out       -into: away from the rack face, toward the robot.
  right     into x up: horizontal along the rack, to the right as seen from the robot.
  orient    tool orientation (Rz Ry Rx fields) taught at the rack face: gripper pointing into
            the rack, jaws turned the way they close on a hanging tool.
"""

import json
import os
import re
import sys
import threading

STATIONS_PATH = os.path.join(os.path.dirname(sys.executable if getattr(sys, "frozen", False) else os.path.abspath(__file__)), "ai_stations.json")

SIDES = {"+X": (0, 1.0), "-X": (0, -1.0), "+Y": (1, 1.0), "-Y": (1, -1.0)}
SIDE_LABELS = {"+X": "in front of the robot (+X)", "-X": "behind the robot (-X)",
               "+Y": "left of the robot (+Y)", "-Y": "right of the robot (-Y)"}

DEFAULT_RULES = {
    "standoff_mm": 60.0,      # approach point: this far out from the grip point
    "grip_out_mm": 10.0,      # grip point: TCP this far out from the rack face
    "removal": [["out", 80.0]],   # moves after closing, from the grip point
    "speed": 15.0,            # percent, for the moves near the rack
    "roll_trim": 0.0,         # extra gripper turn, deg counterclockwise as seen from the robot/camera
    "notes": "",              # anything else the user said (read by the AI)
    "confirmed": False,       # the user has said how to take tools off this rack
}
MOVE_DIRS = ("out", "in", "up", "down", "left", "right")
SLOT_MATCH_MM = 30.0          # a found tool this close to a known slot is "in" that slot


def vec_into(side):
    axis, sign = SIDES[side]
    v = [0.0, 0.0, 0.0]
    v[axis] = sign
    return v


def vec_right(side):
    """into x up (Z): horizontal along the rack face, right as seen from the robot."""
    i = vec_into(side)
    return [i[1], -i[0], 0.0]


def move_vector(side, direction):
    d = str(direction).lower()
    i, r = vec_into(side), vec_right(side)
    return {"in": i, "out": [-c for c in i], "right": r, "left": [-c for c in r],
            "up": [0.0, 0.0, 1.0], "down": [0.0, 0.0, -1.0]}[d]


def parse_moves(text):
    """'up 10, out 80' / [['up', 10], ['out', 80]] -> [['up', 10.0], ['out', 80.0]].
    Raises ValueError for anything it doesn't understand."""
    if isinstance(text, (list, tuple)):
        out = []
        for m in text:
            if isinstance(m, dict):
                m = [m.get("dir") or m.get("direction"), m.get("mm") or m.get("distance_mm")]
            d, mm = str(m[0]).strip().lower(), float(m[1])
            if d not in MOVE_DIRS:
                raise ValueError(f"unknown direction '{d}' (use {', '.join(MOVE_DIRS)})")
            if not 0 < abs(mm) <= 400:
                raise ValueError(f"move {d} {mm:g} mm is out of range (1-400 mm)")
            out.append([d, abs(mm)])
        return out
    out = []
    for part in re.split(r"[,;\n]|\bthen\b", str(text or "")):
        part = part.strip().lower()
        if not part:
            continue
        m = re.fullmatch(r"(out|in|up|down|left|right)\s*(-?\d+(?:\.\d+)?)\s*(?:mm)?", part)
        if not m:
            raise ValueError(f"can't read '{part}': write moves like 'up 10, out 80'")
        out += parse_moves([[m.group(1), m.group(2)]])
    return out


def moves_text(moves):
    return ", ".join(f"{d} {mm:g}" for d, mm in moves) or "(none)"


def _norm(name):
    return " ".join(str(name or "").lower().split())


class StationStore:
    def __init__(self, path=STATIONS_PATH):
        self.path = path
        self.lock = threading.RLock()
        self.version = 0              # bumped on every change (the Tk page polls it)
        self.stations = []
        self.tools = []
        self.hand_over = None         # joints J1-J6 of the hand-over pose, or None
        self.holding = ""             # name of the listed tool in the gripper, or ""
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.stations = [self._clean_station(s) for s in data.get("stations") or []]
            self.tools = [t for t in data.get("tools") or [] if t.get("name")]
            self.hand_over = data.get("hand_over")
            self.holding = str(data.get("holding") or "")
        except (OSError, ValueError, AttributeError, TypeError):
            pass

    # ---- persistence ---------------------------------------------------------------------
    @staticmethod
    def _clean_station(s):
        s = dict(s)
        s["rules"] = {**DEFAULT_RULES, **(s.get("rules") or {})}
        s["slots"] = {str(k): v for k, v in (s.get("slots") or {}).items()}
        if s.get("slot1_end") not in ("left", "right"):
            s["slot1_end"] = "left"
        return s

    def save(self):
        with self.lock:
            self.version += 1
            tmp = self.path + ".tmp"
            try:
                with open(tmp, "w", encoding="utf-8") as f:
                    json.dump({"stations": self.stations, "tools": self.tools,
                               "hand_over": self.hand_over, "holding": self.holding}, f, indent=1)
                os.replace(tmp, self.path)
            except OSError:
                pass

    # ---- stations --------------------------------------------------------------------------
    def names(self):
        with self.lock:
            return [s["name"] for s in self.stations]

    def get(self, name):
        """Station by name (case-insensitive); with one station, any name finds it."""
        with self.lock:
            n = _norm(name)
            for s in self.stations:
                if _norm(s["name"]) == n:
                    return s
            if len(self.stations) == 1 and not n:
                return self.stations[0]
            for s in self.stations:                       # "rack" finds "Tool rack"
                if n and n in _norm(s["name"]):
                    return s
            return None

    def add(self, name):
        with self.lock:
            name = " ".join(str(name).split())
            if not name:
                raise ValueError("give the station a name")
            if any(_norm(s["name"]) == _norm(name) for s in self.stations):
                raise ValueError(f"there is already a station called '{name}'")
            s = self._clean_station({"name": name, "side": "+Y", "face": None, "orient": None,
                                     "look_joints": None})
            self.stations.append(s)
            self.save()
            return s

    def remove(self, name):
        with self.lock:
            s = self.get(name)
            if s is None:
                return
            self.stations.remove(s)
            for t in self.tools:
                if _norm(t.get("station")) == _norm(s["name"]):
                    t["station"] = ""
            self.save()

    def rename(self, old, new):
        with self.lock:
            s = self.get(old)
            new = " ".join(str(new).split())
            if s is None or not new:
                return
            for t in self.tools:
                if _norm(t.get("station")) == _norm(s["name"]):
                    t["station"] = new
            s["name"] = new
            self.save()

    def update(self, name, **fields):
        with self.lock:
            s = self.get(name)
            if s is None:
                raise ValueError(f"no station called '{name}'")
            s.update(fields)
            self.save()
            return s

    def set_rules(self, name, standoff_mm=None, grip_out_mm=None, removal=None, speed=None,
                  notes=None, confirmed=True, roll_trim=None):
        with self.lock:
            s = self.get(name)
            if s is None:
                raise ValueError(f"no station called '{name}'")
            r = dict(s["rules"])
            if standoff_mm is not None:
                r["standoff_mm"] = max(20.0, min(200.0, float(standoff_mm)))
            if grip_out_mm is not None:
                r["grip_out_mm"] = max(-20.0, min(100.0, float(grip_out_mm)))
            if removal is not None:
                mv = parse_moves(removal)
                if not mv:
                    raise ValueError("the removal needs at least one move (e.g. 'out 80')")
                r["removal"] = mv
            if speed is not None:
                r["speed"] = max(1.0, min(100.0, float(speed)))
            if notes is not None:
                r["notes"] = " ".join(str(notes).split())[:400]
            if roll_trim is not None:
                r["roll_trim"] = max(-45.0, min(45.0, float(roll_trim)))
            r["confirmed"] = bool(confirmed)
            s["rules"] = r
            self.save()
            return r

    def set_slot(self, name, slot, pos):
        """pos: {'x','y','z','roll'} of the grip point, as last fetched from there."""
        with self.lock:
            s = self.get(name)
            if s is None or slot in (None, ""):
                return
            s["slots"][str(slot)] = {k: round(float(pos[k]), 1) for k in ("x", "y", "z", "roll")}
            self.save()

    def _along(self, s, p):
        """Position of a point along the rack, increasing from slot 1's end (mm)."""
        r = vec_right(s["side"])
        a = p["x"] * r[0] + p["y"] * r[1]
        return a if s.get("slot1_end", "left") == "left" else -a

    def nearest_slot(self, name, x, y, z):
        """Known slot a point on the rack belongs to, or None. Matched along the rack (tools
        hang at different heights), within less than half the spacing between slots."""
        with self.lock:
            s = self.get(name)
            if s is None or not s["slots"]:
                return None
            pts = sorted(self._along(s, p) for p in s["slots"].values())
            gaps = [b - a for a, b in zip(pts, pts[1:]) if b - a > 1.0]
            tol = min(SLOT_MATCH_MM, 0.45 * min(gaps)) if gaps else SLOT_MATCH_MM
            a = self._along(s, {"x": x, "y": y})
            best, dist = None, tol
            for k, p in s["slots"].items():
                d = abs(self._along(s, p) - a)
                if d < dist:
                    best, dist = k, d
            return best

    def number_rack(self, name, found):
        """Survey: found = [{'x_mm','y_mm','z_mm','roll_deg','label'}] for every tool hanging on
        the rack. Sorted along the rack from slot 1's end and numbered 1, 2, 3 ...
        Returns [{'slot', 'label', 'x', 'y', 'z', 'roll', 'gap_mm'}] (gap = distance from the
        previous one)."""
        with self.lock:
            s = self.get(name)
            if s is None:
                raise ValueError(f"no station called '{name}'")
            items = sorted(found, key=lambda f: self._along(s, {"x": f["x_mm"], "y": f["y_mm"]}))
            out, prev = [], None
            for n, f in enumerate(items, 1):
                a = self._along(s, {"x": f["x_mm"], "y": f["y_mm"]})
                out.append({"slot": str(n), "label": f.get("label", ""), "x": f["x_mm"], "y": f["y_mm"],
                            "z": f["z_mm"], "roll": f.get("roll_deg", 0.0),
                            "gap_mm": None if prev is None else round(a - prev, 1)})
                prev = a
            return out

    def replace_slots(self, name, numbered):
        with self.lock:
            s = self.get(name)
            if s is None:
                return
            s["slots"] = {o["slot"]: {k: round(float(o[k]), 1) for k in ("x", "y", "z", "roll")}
                          for o in numbered}
            self.save()

    def problems(self, s):
        """What still has to be taught before the AI can use this station."""
        out = []
        if s.get("face") is None or not s.get("orient"):
            out.append("rack face not taught")
        if not s.get("look_joints"):
            out.append("photo pose not taught")
        return out

    # ---- tools -----------------------------------------------------------------------------
    def tool(self, name):
        with self.lock:
            n = _norm(name)
            for t in self.tools:
                if _norm(t["name"]) == n:
                    return t
            return None

    def set_tool(self, name, tag=None, station=None, slot=None, where=None, replace=False):
        """Add or change a tool. Returns the tool. A slot already given to another tool is
        refused unless replace=True (that tool then loses its slot)."""
        with self.lock:
            name = " ".join(str(name or "").split())
            if not name:
                raise ValueError("the tool needs a name")
            t = self.tool(name)
            if station in (None, "") and t is None and len(self.stations) == 1:
                station = self.stations[0]["name"]     # one rack: new tools belong to it
            if station not in (None, ""):
                st = self.get(station)
                if st is None:
                    raise ValueError(f"no station called '{station}' (stations: {', '.join(self.names()) or 'none'})")
                station = st["name"]
            if slot not in (None, ""):
                slot = str(slot).strip()
                if slot.endswith(".0"):
                    slot = slot[:-2]
                st_name = station or (t or {}).get("station") or ""
                for o in self.tools:
                    if o is not t and str(o.get("slot")) == slot and _norm(o.get("station")) == _norm(st_name):
                        if not replace:
                            raise ValueError(f"slot {slot} already belongs to the {o['name']}")
                        o["slot"] = ""
            if t is None:
                t = {"name": name, "tag": "", "station": "", "slot": "", "where": "in its slot"}
                self.tools.append(t)
            if tag is not None:
                t["tag"] = " ".join(str(tag).split())
            if station is not None:
                t["station"] = station
            if slot is not None:
                t["slot"] = slot
            if where is not None:
                t["where"] = where
                if where == "in the gripper":
                    self.holding = t["name"]
                elif _norm(self.holding) == _norm(t["name"]):
                    self.holding = ""          # it's somewhere else now: the gripper is free
            self.save()
            return t

    def remove_tool(self, name):
        with self.lock:
            t = self.tool(name)
            if t is not None:
                self.tools.remove(t)
                if _norm(self.holding) == _norm(t["name"]):
                    self.holding = ""
                self.save()
            return t is not None

    def set_holding(self, name, where_released=None):
        """name: the tool now in the gripper ("" = nothing listed). where_released: what to
        record for the tool that was held before (e.g. 'on the table')."""
        with self.lock:
            prev = self.tool(self.holding) if self.holding else None
            if prev is not None and where_released:
                prev["where"] = where_released
            t = self.tool(name) if name else None
            if t is not None:
                t["where"] = "in the gripper"
            self.holding = t["name"] if t is not None else ""
            self.save()

    # ---- for the AI ------------------------------------------------------------------------
    def summary(self):
        """Compact state for the AI (attached to every request)."""
        with self.lock:
            sts = []
            for s in self.stations:
                r = s["rules"]
                sts.append({
                    "name": s["name"], "side": SIDE_LABELS.get(s.get("side"), s.get("side")),
                    "ready": not self.problems(s), "missing": self.problems(s),
                    "rules_confirmed": bool(r.get("confirmed")),
                    "rules": {"approach_from_mm": r["standoff_mm"], "grip_out_from_face_mm": r["grip_out_mm"],
                              "removal": moves_text(r["removal"]), "speed_pct": r["speed"],
                              "grip_angle_trim_deg_ccw": r.get("roll_trim", 0.0),
                              "notes": r.get("notes", "")},
                    "known_slots": sorted(s["slots"].keys(), key=lambda k: (len(k), k)),
                    "slot_1_end": f"{s.get('slot1_end', 'left')} end as seen from the robot / in the photo",
                })
            return {"stations": sts,
                    "tools": [{k: t.get(k, "") for k in ("name", "tag", "station", "slot", "where")}
                              for t in self.tools],
                    "holding_tool": self.holding or None,
                    "hand_over_pose_taught": bool(self.hand_over)}

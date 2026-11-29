"""AI trace: a step-by-step record of one AI command, for seeing how the agent works.

One Trace per command. Each step ("event") records one thing that happened, in order:

    command   what the user asked, which AI provider and model
    request   what was sent to the AI model (system prompt, the message with the standing
              instructions and robot state, the list of tools it may call)
    model     one AI turn: its thought summary (when the model gives one), what it said,
              the tools it chose to call, tokens used, seconds
    tool      one tool the AI called: its arguments, what it returned, seconds, photos
    vision    the object locator: the question, the model's raw answer, the items it found
              and, for each, the maths from image point to robot X/Y
    lesson / error / reply / note

Every event is plain data (text sections + JPEG photos), so the window that shows it, the
saved file and a replay all read the same thing. Pure Python: no Tk, no robot. Safe to
record from the AI thread and read from the UI thread.
"""
import json
import os
import re
import threading
import time

TRACE_DIR_NAME = "ai_traces"
KEEP_RUNS = 50                  # saved runs kept on disk (oldest deleted first)
# where a step's decision came from (the label shown next to each step)
TAGS = {"ai": "AI model", "learned": "Learned", "programmed": "Programmed"}


def _jsonable(v):
    """JSON text of any tool argument / result (bytes and odd types shown, not crashed on)."""
    try:
        return json.dumps(v, indent=2, ensure_ascii=False, default=lambda o: f"<{type(o).__name__}>")
    except Exception:
        return str(v)


class Trace:
    def __init__(self, command="", provider="", model=""):
        self.command = command
        self.provider = provider
        self.model = model
        self.started = time.time()
        self._t0 = time.monotonic()
        self.events = []
        self.version = 0            # bumps on every change: the window redraws when it moves
        self.finished = False
        self.outcome = ""
        self.saved_path = None
        self._lock = threading.Lock()

    # -- recording ----------------------------------------------------------------------
    def add(self, kind, title, sections=(), images=(), seconds=None, tokens=None, summary="", tag=None):
        """Record one step. sections: [(heading, text)], images: [(jpeg bytes, caption)],
        tokens: {'in': n, 'out': n, 'thinking': n}. tag: where the step's decision came from -
        one of TAGS ('ai' a big AI model, 'learned' a trained model's numbers, 'programmed'
        code a programmer wrote), or None. Returns the event."""
        ev = {"kind": kind, "title": title, "summary": summary, "tag": tag if tag in TAGS else None,
              "t": round(time.monotonic() - self._t0, 2),
              "seconds": None if seconds is None else round(float(seconds), 2),
              "tokens": {k: int(v) for k, v in (tokens or {}).items() if v},
              "sections": [[str(h), str(b)] for h, b in sections if b not in (None, "")],
              "images": [{"jpeg": j, "caption": str(c)} for j, c in images if j]}
        with self._lock:
            ev["i"] = len(self.events) + 1
            self.events.append(ev)
            self.version += 1
        return ev

    def finish(self, outcome):
        with self._lock:
            self.finished, self.outcome = True, str(outcome)
            self.version += 1

    def snapshot(self):
        with self._lock:
            return list(self.events)

    # -- totals -------------------------------------------------------------------------
    def totals(self):
        evs = self.snapshot()
        tok = {"in": 0, "out": 0, "thinking": 0}
        for e in evs:
            for k in tok:
                tok[k] += e["tokens"].get(k, 0)
        return {"model_turns": sum(e["kind"] == "model" for e in evs),
                "tools": sum(e["kind"] == "tool" for e in evs),
                "seconds": max((e["t"] + (e["seconds"] or 0) for e in evs), default=0.0),
                "tokens": tok}

    def label(self):
        when = time.strftime("%H:%M:%S", time.localtime(self.started))
        cmd = " ".join(self.command.split())
        return f"{when}  {cmd[:60]}{'…' if len(cmd) > 60 else ''}"

    # -- files --------------------------------------------------------------------------
    def save(self, folder):
        """Write the run to its own sub-folder of `folder` (trace.json + one .jpg per photo).
        Returns that sub-folder."""
        stamp = time.strftime("%Y-%m-%d_%H%M%S", time.localtime(self.started))
        slug = re.sub(r"[^A-Za-z0-9]+", "_", self.command).strip("_")[:40] or "command"
        out = os.path.join(folder, f"{stamp}_{slug}")
        os.makedirs(out, exist_ok=True)
        events = []
        for e in self.snapshot():
            e2 = {k: v for k, v in e.items() if k != "images"}
            e2["images"] = []
            for n, im in enumerate(e["images"], 1):
                name = f"step{e['i']:02d}_{n}.jpg"
                with open(os.path.join(out, name), "wb") as f:
                    f.write(im["jpeg"])
                e2["images"].append({"file": name, "caption": im["caption"]})
            events.append(e2)
        data = {"format": "ar4-ai-trace", "version": 1, "command": self.command,
                "provider": self.provider, "model": self.model, "started": self.started,
                "finished": self.finished, "outcome": self.outcome, "events": events}
        with open(os.path.join(out, "trace.json"), "w", encoding="utf-8") as f:
            json.dump(data, f, indent=1, ensure_ascii=False)
        self.saved_path = out
        return out

    @classmethod
    def load(cls, path):
        """A saved run (its folder, or its trace.json)."""
        if os.path.isdir(path):
            path = os.path.join(path, "trace.json")
        folder = os.path.dirname(path)
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        if data.get("format") != "ar4-ai-trace":
            raise ValueError("That file is not an AR4 AI trace.")
        tr = cls(data.get("command", ""), data.get("provider", ""), data.get("model", ""))
        tr.started = float(data.get("started") or time.time())
        tr.finished, tr.outcome = True, data.get("outcome", "")
        for e in data.get("events", []):
            imgs = []
            for im in e.get("images", []):
                try:
                    with open(os.path.join(folder, os.path.basename(im["file"])), "rb") as f:
                        imgs.append({"jpeg": f.read(), "caption": im.get("caption", "")})
                except OSError:
                    pass
            e["images"] = imgs
            e.setdefault("tokens", {})
            e.setdefault("sections", [])
            e.setdefault("tag", None)          # runs saved before the tags
            tr.events.append(e)
        tr.saved_path = folder
        tr.version = len(tr.events)
        return tr


def prune(folder, keep=KEEP_RUNS):
    """Delete the oldest saved runs beyond `keep` (only folders holding a trace.json)."""
    try:
        runs = sorted(d for d in os.listdir(folder)
                      if os.path.isfile(os.path.join(folder, d, "trace.json")))
    except OSError:
        return
    for d in runs[:max(0, len(runs) - keep)]:
        p = os.path.join(folder, d)
        try:
            for name in os.listdir(p):
                os.remove(os.path.join(p, name))
            os.rmdir(p)
        except OSError:
            pass


def fmt(v):
    """Readable text of a tool argument / result for a trace section."""
    return v if isinstance(v, str) else _jsonable(v)

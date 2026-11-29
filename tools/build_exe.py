"""Build a self-contained Windows folder of the AR4 HMI (AR4.exe plus everything it needs).

    python tools\\build_exe.py            -> dist\\AR4-HMI-<version>\\AR4.exe  and  dist\\AR4-HMI-<version>.zip
    python tools\\build_exe.py --no-zip   -> folder only

The target PC needs no Python and no pip packages. The folder is "one-dir": Python and the
libraries go in _internal\, while AR4.exe, configs, programs, STLs and data folders sit at the
top so AR4.exe is easy to find. Modules that keep files beside themselves (ar4_ai, ar4_ui,
ar4_splash, ar4_stations) use the AR4.exe folder when frozen.

Left out on purpose: ai_keys.json (private API keys), ai_memory.json, ai_traces\\ and policies\\
(this PC's AI history and learned grips), test.ar4, ErrorLog, .venv, git files and the developer
scripts. ai_stations.json ships empty so a new install starts with no stations.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"

# top-level files the program reads at run time (configs, robot STLs, programs, images, docs)
TOP_PATTERNS = ("*.json", "*.STL", "*.stl", "*.ar4", "*.AR4", "*.png", "*.gif", "*.jpg", "*.ico",
                "*.txt", "*.md")
TOP_SKIP = {"ai_keys.json", "ai_memory.json", "ai_stations.json", "test.ar4",
            "requirements.txt", "ErrorLog",
            "AR.ico", "AR.png"}           # old grey icon; the program uses assets\icon-*.png
# written fresh into the build instead of copying this PC's copy
EMPTY_FILES = {"ai_stations.json": '{\n "stations": [],\n "tools": [],\n "hand_over": null,\n "holding": ""\n}\n'}
# folders copied whole (minus caches / sources). policies\ is left out: the program makes it on first save.
DATA_DIRS = ("assets", "wakeword_models", "sketches",
             "ARrobots/CAD EOAT", "ARrobots/CAD Imported")
SKIP_NAMES = {"__pycache__", ".git", ".venv"}


def version():
    txt = (ROOT / "AR4.py").read_text(encoding="utf-8", errors="ignore")
    found = re.findall(r"^\s*VERSION\s+(\d+(?:\.\d+)+)", txt[:20000], re.M)   # header change log
    return found[-1] if found else "8.2"


def vosk_model_dir():
    """The small English model already on this PC (the program downloads it here on first use)."""
    for base in (os.environ.get("VOSK_MODEL_PATH"), Path.home() / ".cache" / "vosk",
                 Path.home() / "AppData" / "Local" / "vosk"):
        if base and Path(base).is_dir():
            for d in sorted(Path(base).iterdir()):
                if d.is_dir() and d.name.startswith("vosk-model-small-en-us"):
                    return d
    return None


def pyinstaller(name):
    hidden = ["ARrobots.robot_kinematics_py", "ARrobots.HMI.Calibration", "ARrobots.HMI.synching",
              "ARrobots.AR4config", "ARrobots.Logging", "ar4_splash",
              "win32com.client", "pythoncom", "pywintypes", "serial.tools.list_ports"]
    collect = ["ttkbootstrap", "ttkthemes", "cadquery"]
    collect_files = ["vosk", "openwakeword"]          # their DLLs / resource files, not every submodule
    # Not used by AR4, but dragged in by optional parts of vtk / openwakeword / vosk (training,
    # web viewers, the vosk CLI). Leaving them out saves ~250 MB.
    exclude = ["IPython", "pytest", "notebook", "jupyter", "PyQt5", "PyQt6", "PySide2", "PySide6",
               "tkinter.test", "anthropic", "numba", "llvmlite", "sklearn", "torch", "tensorflow",
               "trame", "trame_client", "trame_server", "trame_vtk", "trame_vuetify", "wslink",
               "aiohttp", "pandas", "openwakeword.train", "openwakeword.metrics",
               "vosk.transcriber"]
    cmd = [sys.executable, "-m", "PyInstaller", str(ROOT / "AR4.py"),
           "--name", name, "--onedir", "--windowed", "--noconfirm", "--clean",
           "--icon", str(ROOT / "assets" / "ar4.ico"),     # orange AR icon (same as the windows)
           "--distpath", str(ROOT / "dist"), "--workpath", str(BUILD / "work"),
           "--specpath", str(BUILD)]
    for h in hidden:
        cmd += ["--hidden-import", h]
    for c in collect:
        cmd += ["--collect-all", c]
    for c in collect_files:
        cmd += ["--collect-data", c, "--collect-binaries", c]
    for x in exclude:
        cmd += ["--exclude-module", x]
    print(" ".join(cmd), flush=True)
    subprocess.run(cmd, check=True, cwd=ROOT)


def copy_tree(src, dst):
    shutil.copytree(src, dst, dirs_exist_ok=True,
                    ignore=lambda d, names: [n for n in names if n in SKIP_NAMES])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-zip", action="store_true")
    a = ap.parse_args()

    ver = version()
    out = ROOT / "dist" / f"AR4-HMI-{ver}"
    if out.exists():
        shutil.rmtree(out)
    t0 = time.time()
    pyinstaller("AR4")                      # -> dist\AR4\AR4.exe
    for attempt in range(30):               # antivirus may still be scanning the new files
        try:
            (ROOT / "dist" / "AR4").rename(out)
            break
        except PermissionError:
            time.sleep(2)
    else:
        shutil.move(str(ROOT / "dist" / "AR4"), str(out))

    for pat in TOP_PATTERNS:
        for f in ROOT.glob(pat):
            if f.is_file() and f.name not in TOP_SKIP:
                shutil.copy2(f, out / f.name)
    for name, text in EMPTY_FILES.items():
        (out / name).write_text(text, encoding="utf-8")
    for d in DATA_DIRS:
        if (ROOT / d).is_dir():
            copy_tree(ROOT / d, out / d)

    vm = vosk_model_dir()
    if vm:
        copy_tree(vm, out / "vosk_model" / vm.name)
    else:
        print("WARNING: no Vosk model found on this PC - offline voice will download one on first use")

    size = sum(f.stat().st_size for f in out.rglob("*") if f.is_file()) / 1e6
    print(f"\nBuilt {out}  ({size:.0f} MB, {time.time() - t0:.0f} s)")
    if not a.no_zip:
        z = shutil.make_archive(str(out), "zip", root_dir=out.parent, base_dir=out.name)
        print(f"Zipped {z}  ({os.path.getsize(z) / 1e6:.0f} MB)")


if __name__ == "__main__":
    main()

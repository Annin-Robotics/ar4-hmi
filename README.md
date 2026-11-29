# AR4 HMI – Control Software for the AR4 Robot Arm
**Version 8.2 – November 2026**

![AR4 logo](assets/logo-dark-2x.png)

The **AR4 HMI** is the official open-source desktop application from Annin Robotics for
controlling the AR4 six-axis robot arm. It covers jogging, teaching and running programs,
calibration, vision, a 3D virtual robot, and, new in 8.2, an **AI Assist** tab that lets you
tell the robot what to do in plain language ("pick up the red pen").

It talks to the AR4 controller (a Teensy 4.1 running the AR4 firmware in [sketches/](sketches/)).
It also runs without a robot attached, in offline mode on the virtual robot.

---

## Download

**Windows, no install:** download `AR4-HMI-8.2.zip` from the
[latest release](https://github.com/Annin-Robotics/ar4-hmi/releases/latest), unzip it anywhere
and run `AR4.exe`. Python is not needed.

**Any platform from source:** see [Running from source](#running-from-source) below.

---

## Features

- **Motion:** live joint and Cartesian jogging, teach, record and play back positions, and
  smooth motion streaming (consecutive moves run without pauses, rounded Move L corners).
- **Programs:** the `.ar4` program editor with Run, Step and Stop, plus registers, IO and
  Modbus.
- **Virtual robot:** VTK 3D view. Offline mode turns on automatically when no robot is
  connected, and you can plug the robot in after startup. Hold ALT to snap.
- **Calibration:** limit-switch calibration and robot parameter tools.
- **Vision:** fixed-camera calibration, and object finding for pick and place.
- **Modern interface:** dark and light themes, a status bar showing the Teensy and IO board
  connections, and panels that scroll on small screens.
- **AI Assist (new in 8.2):** see below.

---

## AI Assist

Type, or say, what you want: "pick up the red pen", "put the pens in the box", "fetch the
10 mm wrench". The AI plans the steps, photographs the table, finds the objects, and moves
the robot. Stop ends the AI and halts the robot at any time.

**AI models:** pick one in *AI model and key*.

| Provider | Key from |
|---|---|
| Google Gemini (default) | aistudio.google.com |
| OpenAI ChatGPT | platform.openai.com |
| xAI Grok | console.x.ai |
| Anthropic Claude | console.anthropic.com (running from source only for now) |
| Local model (Ollama / LM Studio) | no key; runs on your own PC |

**Your API keys stay on your PC.** They are saved in `ai_keys.json` next to the program.
That file is excluded from git and from the Windows build, so it is never uploaded or shared.

**What's in the tab:**
- **Practice mode (virtual robot):** try it with no hardware. Click *Start practice*, then
  type "pick up the red pen". The virtual robot moves to the look pose, photographs the
  virtual table, finds the pen and picks it up.
- **Camera:** a camera mounted on the robot (set its field of view and mount offset from the
  TCP) or a fixed camera (uses the Vision tab calibration). The *Camera calibration wizard*
  fits the camera to the robot: mark an object in the photo, then jog the tool tip onto it.
- **Stations:** teach tool racks and a tool list so the robot can fetch, return and hand over
  tools.
- **Model Training (reinforcement learning):** the virtual robot practises gripping one part
  hundreds of times, and the best grip it finds is saved to `policies/` for the real robot to
  use.
- **Memory:** the AI keeps lessons from earlier attempts in `ai_memory.json`, so it improves
  on your setup. *Forget* clears them.
- **Traces:** every command is recorded step by step in `ai_traces/` (photos, AI decisions,
  tool calls), so you can see exactly what the robot did and why.
- **Voice:** push-to-talk, optional hands-free *Live mode* with a wake word, and spoken
  replies.

**Real hardware checklist:** choose the camera type, set the table height and the look pose
(*Look pose = current position*), set the gripper type, and test it with *Test open* /
*Test close*. All moves stay above the table surface.

---

## System requirements

| | |
|---|---|
| **Operating system** | Windows 10/11 x64 (Windows build or source). Linux and macOS from source. |
| **Python** (source only) | 3.12 – 3.14 |
| **Robot** | AR4 with a Teensy 4.1 controller running firmware 8.1 or later |
| **Linux extras** | `sudo apt-get install wmctrl`; `espeak-ng` for spoken AI replies |

---

## Running from source

```bash
git clone https://github.com/Annin-Robotics/ar4-hmi.git
cd ar4-hmi

# (optional) virtual environment
python -m venv venv
venv\Scripts\activate          # Windows
# source venv/bin/activate     # Linux / macOS

pip install -r requirements.txt
python AR4.py
```

`openwakeword`, `vosk` and `anthropic` in `requirements.txt` are optional: they are only
needed for hands-free live mode and for Claude, and the program runs without them.

**Kinematics module:** prebuilt binaries for Windows and Linux (x86_64, aarch64) are in
[ARrobots/](ARrobots/). If none matches your system and Python (including on macOS), the
program falls back to a pure-Python solver automatically. To compile your own, see
[ARrobots/src/](ARrobots/src/) (CMake + pybind11, or `build_kinematics.sh` on Linux and macOS).

**Optional settings:**
- `AR4_WINDOWED=1` starts in a 1600x900 window instead of maximized.
- `python tools/install_launcher.py` adds a Start menu or app menu shortcut.

**Build the Windows exe yourself:** `python tools/build_exe.py` creates
`dist/AR4-HMI-<version>/AR4.exe` and a zip. It needs PyInstaller (`pip install pyinstaller`).

---

## Firmware

Flash the Teensy 4.1 with [sketches/AR4_teensy41_sketch_v8.1/](sketches/AR4_teensy41_sketch_v8.1/)
using the Arduino IDE with Teensyduino. Sketches for the optional Mega and Nano boards are in
[sketches/AR4_mega_sketch_v2.0/](sketches/AR4_mega_sketch_v2.0/) and
[sketches/AR4_nano_sketch_v2.0/](sketches/AR4_nano_sketch_v2.0/).

---

## More documentation

- [README-UI.md](README-UI.md): the modern interface, themes and launcher.
- [Python_API_User_Guide.md](Python_API_User_Guide.md): controlling the AR4 from your own
  Python scripts.
- Manuals, videos and kits: [anninrobotics.com](https://www.anninrobotics.com)

---

## Troubleshooting

- **The robot doesn't connect:** check the COM port on System Setup and that the Teensy runs
  firmware 8.1 or later. The program starts in offline mode until the robot connects.
- **AI Assist says a package is missing:** install it with `pip install <name>` and restart
  the program. For Claude in the Windows build, run from source for now.
- **AI picks land in the wrong place:** run the *Camera calibration wizard*, and check the
  table height and look pose.

---

## License

Released under the **Annin Robotics Open Source Non-Commercial License v1.1 (2025)**.
You may use and modify the software for personal, educational or research purposes **only**.
Commercial use, resale or redistribution requires written permission.

See the full terms in [LICENSE.txt](LICENSE.txt).

---

## Credits and contact

Developed by **Chris Annin**, Annin Robotics
[anninrobotics.com](https://www.anninrobotics.com) · info@anninrobotics.com

Special thanks to **[Jason Kirk](https://github.com/jason-technology)** for major contributions
to the control software architecture and project development.

If you use the AR4 in research, teaching or your own projects, please share your work with
the community!

# 🤖 AR4-MK3 Control Software  
**Version 6.3.0 – January 2025**

![AR4 Logo](Control%20Software/AR.png)

The **Annin Robotics AR4-MK3 Control Software** is the official open-source, non-commercial desktop application for controlling the AR4 six-axis robotic arm.  
It provides real-time joint and Cartesian control, calibration utilities, teach-mode programming, and integration with the AR4-MK3 firmware running on a Teensy 4.1 controller.

---

## 🧭 Project Overview
This repository contains:

- **Control Software/** – Python-based GUI and modules for robot motion, visualization, and communications.  
- **sketches/** – Arduino/Teensy firmware and motion-control code.  
- **LICENSE.txt** – Annin Robotics Open Source Non-Commercial License.  
- **README.md** – Project information and usage guide.

### Features
- 6-axis robot control interface (Teensy 4.1 based)  
- Live joint & Cartesian jogging  
- Position teach, record, and playback  
- VTK 3D robot visualization  
- Integrated calibration tools  
- Optional packaged Windows EXE build  

---

## 🧩 System Requirements
| Component | Recommended |
|------------|-------------|
| **Operating System** | Windows 10/11 ×64 (Linux & macOS supported for source builds) |
| **Python** | 3.11 – 3.12 |
| **Libraries** | `tkinter`, `ttkbootstrap`, `pyserial`, `vtk`, `numpy`, `pandas`, `pybind11` |
| **Hardware** | Teensy 4.1 controller + AR4-MK3 robot |
| **Linux** | sudo apt-get install wmctrl |


---

## ⚙️ Setup & Running from Source
```bash
# Clone the repository
git clone https://github.com/Annin-Robotics/ar4-hmi.git
cd ar4-hmi/Control\ Software

# (Optional) Create a virtual environment
python -m venv venv
venv\Scripts\activate

# Install dependencies
pip install -r requirements.txt

# Run the control interface
python AR4.py

## 🗣️ AI Assist tab
Say or type "pick up the red pen" and the robot does it. The AI Assist tab runs Google's
Gemini Robotics-ER model (`ar4_ai.py`): it plans with function calling, finds objects with
agentic vision (it can zoom and crop the photo itself, and returns precise image points),
and transcribes push-to-talk voice, all with one key.

Quick start, no hardware: paste a Google AI key (aistudio.google.com, API keys; the
"Paste" and "From file" buttons accept the key text or a file containing it), click
"Add test objects", then type or say "pick up the red pen". The virtual robot moves to the
look pose, photographs the table with a camera mounted on its tool, finds the pen, and
picks it up.

Real hardware: choose "Camera on the robot" (eye-in-hand: set its field of view and its
mount offset/rotation from the TCP) or "Fixed camera" (uses the Vision tab calibration),
set the table height, and set the look pose ("Look pose = current position"). Moves stay
above the table surface; Stop ends the agent and halts the robot. Voice needs
`pip install sounddevice` (or `arecord` on Linux). The key is stored in plain text in
ARconfig.json.

---

## 🧠 Troubleshooting
- **Serial connection issues** → Verify correct COM port and Teensy 4.1 firmware version ≥ 6.3.  
- **Display lag in visualization** → Disable real-time rendering under *Settings → Viewer Options*.

---

## 📜 License
This project is released under the  
**Annin Robotics Open Source Non-Commercial License v1.1 (2025)**.  
You may use and modify the software for personal, educational, or research purposes **only**.  
Commercial use, resale, or redistribution requires written permission.

➡ See the full terms in the [LICENSE.txt](./LICENSE.txt) file.

---

## 🧾 Credits & Contact
Developed by **Chris Annin** – Annin Robotics  
🌐 [https://www.anninrobotics.com](https://www.anninrobotics.com)  
📧 info@anninrobotics.com  

Special thanks to **[Jason Kirk](https://github.com/jason-technology)** for major contributions to the control software architecture and project development.

If you use the AR4 in research, teaching, or projects, please share your work with the community!

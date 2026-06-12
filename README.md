# AI-Powered Real-Time Object Tracking Turret (Zynq FPGA + YOLO)

This repository contains the source code and hardware configuration files for an automated object-tracking turret system. The project utilizes a hybrid processing architecture: a PC running a deep learning model (YOLO-World) for high-level computer vision, and a Zynq AX7010 FPGA board for low-level, real-time PID motor control via UART telemetry.

## 📁 Repository Structure

* **`TestV15.py`**: The main Python script handling the webcam stream, YOLO-World AI inference, HUD overlay, and UART communication.
* **`top_system.bit`**: The pre-compiled FPGA bitstream file for quick deployment.
* **`pin.xdc`**: The Xilinx Design Constraints file mapping the physical pins for the Zynq AX7010 board (UART, PWM for Pan/Tilt servos).
* **Source Files (`.v` / `.vhd`)**: The 9 HDL source files containing the logic for the UART receiver/transmitter, PID controller, and PWM signal generators.

---

## 🛠️ Step 1: Hardware Setup (FPGA via Vivado)

You will need **Xilinx Vivado** installed on your computer to program the Zynq AX7010 FPGA board.

### Option A: Quick Deployment (Using the `.bit` file)
If you do not need to modify the Verilog/VHDL code, you can directly flash the board:
1. Connect your Zynq AX7010 board to your PC via the JTAG/PROG USB port.
2. Open **Vivado** and click on **Open Hardware Manager**.
3. Click **Open Target** > **Auto Connect**.
4. Right-click your FPGA device in the hardware window and select **Program Device**.
5. Browse and select the provided `top_system.bit` file, then click **Program**. 

### Option B: Full Rebuild (From Source Files)
If you want to synthesize the project from scratch:
1. Open Vivado and click **Create Project**.
2. Select the appropriate part number for the Zynq AX7010 board.
3. Click **Add Sources** and import all 9 HDL source files.
4. Click **Add Constraints** and import the `pin.xdc` file.
5. In the Flow Navigator, click **Generate Bitstream** (this will run Synthesis and Implementation automatically).
6. Once completed, open the Hardware Manager and program the device as described in Option A.

---

## 💻 Step 2: Software Setup (Python via VS Code)

The AI vision core requires Python 3.8+ and Visual Studio Code (VS Code). 

1. Download and install [Visual Studio Code](https://code.visualstudio.com/) and [Python](https://www.python.org/downloads/).
2. Open VS Code, go to **File > Open Folder**, and select the folder containing `TestV15.py`.
3. Open `TestV15.py` in the editor.
4. **Configure the COM Port:** Scroll down to the `System Configuration` section in the code and update the `COM_PORT` variable to match the USB Serial Port of your FPGA board.
```python
   # System Configuration
   COM_PORT = 'COM9' # Change this to your actual COM port (e.g., COM3, /dev/ttyUSB0)
   BAUD_RATE = 115200 
   ```
5. **Model Weights:** You do not need to manually download the YOLO model weights. The script uses the Ultralytics library, which will automatically download `yolov8s-world.pt` during the first execution.

---

## 🚀 Step 3: Running the System

1. Ensure your webcam is connected to the PC.
2. Ensure the FPGA board is powered on, programmed, and connected via UART.
3. In VS Code, open a New Terminal (`Ctrl + \``) and run the script:
```bash
   python TestV15.py
   ```
   *(Note: The script includes an Auto-Installer that will automatically install missing dependencies such as `opencv-python`, `ultralytics`, `pyserial`, and `torch` upon first run).*

### 🎮 Keyboard Controls & HUD Hotkeys
While the tracking window is active, you can use the following hotkeys to control the system:
* **`A`** : Toggle Auto-Tune (Dynamic confidence thresholding based on distance).
* **`R`** : Start/Stop background video recording (`.avi`).
* **`L`** : Start/Stop real-time CSV data logging for control system analysis.
* **`C`** : Calibrate focal length (Requires the target to be exactly at `CALIBRATION_DIST_M`).
* **`[` / `]`** : Manually decrease/increase the camera focal length for distance estimation.
* **`Q` or `ESC`** : Terminate the system gracefully.

---

## ⚖️ Copyright and License

Copyright (c) 2026 King Mongkut's University of Technology Thonburi (KMUTT). 
All rights reserved.

This source code is part of an undergraduate senior project at KMUTT. No part of this software, hardware design, or documentation may be reproduced, distributed, or transmitted in any form or by any means without the prior written permission of the university.

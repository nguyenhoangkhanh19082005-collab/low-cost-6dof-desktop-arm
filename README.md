# Low-cost 6-servo desktop robot arm

**English** | [Tiếng Việt](README.vi.md)

A 3D-printed desktop arm built from hobby servos and one ESP32-S3, with its own wrist and parallel gripper, closed-form kinematics, a browser-based 3D digital twin, and a planned machine-vision sorting cell.

[![tests](https://github.com/nguyenhoangkhanh19082005-collab/low-cost-6dof-desktop-arm/actions/workflows/tests.yml/badge.svg)](https://github.com/nguyenhoangkhanh19082005-collab/low-cost-6dof-desktop-arm/actions/workflows/tests.yml)
![status](https://img.shields.io/badge/status-assembly%20in%20progress-orange)
![python](https://img.shields.io/badge/Python-3.12-3776AB)
![mcu](https://img.shields.io/badge/MCU-ESP32--S3-E7352C)

<p align="center">
  <img src="kinematics/out/gap_tha.gif" width="620" alt="Rendered pick and place, driven by the inverse kinematics solver">
</p>

> [!IMPORTANT]
> **Project status, December 2026.** The design, firmware and software are written and pass their automated tests. The arm itself is still being assembled, so **nothing here has run on the real robot yet**. The animations are renders. Real photos and videos will be added after bring-up.

The structure (base, waist, upper arm, forearm) comes from the 4-axis arm by **[Mad Scientist](https://www.youtube.com/watch?v=wzj4bfTa_mA)**. This project adds the wrist, gripper, electronics and software. See [Credits](#credits).

## Try it without any hardware

You need [Git](https://git-scm.com) and [Python 3](https://www.python.org).

```bash
git clone https://github.com/nguyenhoangkhanh19082005-collab/low-cost-6dof-desktop-arm.git
cd low-cost-6dof-desktop-arm
python -m http.server 8765 --bind 127.0.0.1 --directory digital_twin
```

Open <http://127.0.0.1:8765>. The page starts in simulation mode (*Mô phỏng*): drag a joint slider to preview a pose, then press *Thực hiện* to run it. The interface is in Vietnamese.

![Digital twin with a previewed pose in amber](docs/images/digital_twin.png)

The screenshot uses the full CAD shapes. A fresh clone shows the four original parts as simplified solids, for the [licensing reason explained here](docs/ORIGINAL_FILES.md).

## Where to start

| I want to... | Go to |
|---|---|
| See how the arm moves | [Digital twin](digital_twin/README.md) |
| Print the parts | [Print sheet](GOI_IN_3D_robot6dof/PHIEU_IN_3D.txt) and [original files](docs/ORIGINAL_FILES.md) |
| Buy the parts | [Shopping list](DANH_SACH_MUA_SAM.md) |
| Assemble the arm | [Assembly manual, 26 pages](HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf) and [22 step animations](wrist_6dof/out/huong_dan_lap/gif) |
| Wire and solder the controller | [Wiring diagrams](SO_DO_MACH_DIEN_ROBOT_6DOF.pdf) |
| Flash with the Arduino IDE and run the arm for the first time | [First-run guide](HUONG_DAN_NAP_VA_CHAY_ROBOT.md) (Vietnamese) |
| Flash and operate the ESP32-S3 | [Firmware guide](firmware/README.md) |
| Send commands from my own program | [JSON protocol](firmware/PROTOCOL.md) |
| Understand the maths | [Kinematics](kinematics/README.md) |
| Calibrate a real arm | [Calibration, section 6](kinematics/README.md) |

The detailed guides are in Vietnamese. Code, comments and error messages are in English.

## Specifications

| | |
|---|---|
| Joints | 5 positioning joints (J1 to J5) plus a gripper (J6), six servos in total |
| Servos | 3 × MG996R (base, shoulder, elbow), 3 × MG90S (wrist roll, wrist pitch, gripper) |
| Payload | up to 50 g |
| Top-down picking range | 101 to 244 mm from the base axis, front half only |
| Gripper opening | about 1.6 to 35.6 mm, parallel jaws |
| Controller | ESP32-S3-DevKitC-1, driving the servos directly |
| Power | 12 V supply and a buck converter set to 6 V for the servos |
| Control | USB-C (Web Serial) and Wi-Fi, at the same time |
| Expected accuracy (95 %) | about 41 mm uncalibrated, about 6 mm after calibration, from simulation |

Five joints position the tool, so the gripper cannot turn freely about the vertical axis when picking straight down. The accuracy limit comes from open-loop hobby servos, not from the solver.

## How it fits together

```mermaid
flowchart LR
  CAD["CAD of the arm<br/>wrist_6dof/"] --> KIN["Kinematic model<br/>kinematics/"]
  KIN -->|geometry and test vectors| FW["ESP32-S3 firmware<br/>firmware/"]
  KIN -->|geometry and test vectors| TWIN["3D digital twin<br/>digital_twin/"]
  KIN -->|URDF and meshes| ROS["ROS 2 description<br/>ros2_ws/"]
  TWIN <-->|JSON over USB or Wi-Fi| FW
  VIS["Vision, HALCON<br/>vision/"] -->|pick and place commands| FW
  FW --> ARM["6 servos"]
```

The Python model is the reference. The C++ firmware and the JavaScript twin are checked against the same 1,398 test vectors, so all three describe the same machine.

Things worth a look:

- **Closed-form inverse kinematics** with joint limits and collision checks against the table and base.
- **Automatic detours** when a direct move would sweep through the base.
- **Power-loss recovery.** Hobby servos have no brakes, so the arm parks folded low and firmware saves its state.
- **Paper-sheet calibration.** Print a sheet, touch 10 points, fit the servo parameters.
- **A resistor-only controller board** that can be soldered on 9 × 7 cm perfboard.

## Status and roadmap

| Part | State |
|---|---|
| Wrist, gripper and servo cover design | Done, parts printed. Two revised parts are waiting for a reprint |
| Assembly manual, shopping list, wiring diagrams | Done |
| Kinematics, collision, URDF, calibration tool | Done, tested in software |
| ESP32-S3 firmware | Compiles, host tests pass. Not yet run on hardware |
| Digital twin | Works in simulation. Not yet connected to a real arm |
| Assembly, bring-up and calibration | **In progress** |
| Vision sorting with HALCON | Geometry and pick planning tested. HALCON code written but never run |
| ROS 2 | Description package generated, not yet run in ROS 2. MoveIt 2 and `ros2_control` planned ([roadmap](docs/ROS2.md)) |

## Repository layout

| Path | Contents |
|---|---|
| [`digital_twin/`](digital_twin/README.md) | Browser interface (three.js) with a simulator |
| [`firmware/`](firmware/README.md) | ESP32-S3 firmware (PlatformIO and Arduino IDE), protocol, wiring |
| [`kinematics/`](kinematics/README.md) | Solver, collision model, statics, calibration, exporters |
| [`wrist_6dof/`](wrist_6dof/HUONG_DAN_CO_TAY.md) | Parametric CAD (CadQuery) of the wrist and gripper, manual generator, STEP files |
| [`vision/`](vision/README.md) | Camera-to-robot geometry, pick planning, HALCON detection |
| `ros2_ws/` | ROS 2 description package |
| `GOI_IN_3D_robot6dof/` | STL files ready to print, with quantity and infill in each name |
| [`docs/`](docs/) | ROS 2 roadmap, original files, images |
| `DE_XUAT_ROBOT_6DOF.md` | First design proposal, kept as history. Later decisions replace parts of it |

## Development

```bash
pip install -r requirements.txt

cd kinematics && python -m pytest -q && cd ..            # solver, URDF
cd vision && python -m pytest -q && cd ..                # camera geometry, pick planning
node digital_twin/test/test_kinematics.mjs               # JavaScript against Python
node digital_twin/test/test_sim.mjs
node digital_twin/test/test_serial.mjs

pip install platformio ziglang
python firmware/test/host/run_host_test.py               # C++ against Python
cd firmware && pio run                                   # build for ESP32-S3
```

One kinematics test compares the URDF with the full CAD assembly. It is skipped unless the [original files](docs/ORIGINAL_FILES.md) are present.

## Safety

- The 12 V supply is fed by mains voltage. Cover its terminals, and never work on it while it is plugged in.
- Set the buck converter to 6.0 V **before** connecting servos.
- The arm drops when servo power is lost. Keep hands clear and park it before switching off.

## Credits

This project would not exist without **Mad Scientist** ([YouTube channel](https://www.youtube.com/@madScientist99)), who designed the 4-axis arm this one grew from and shared the files publicly in [How I Built This 3D Printed Robotic Arm](https://www.youtube.com/watch?v=wzj4bfTa_mA). Thank you for the idea and for sharing the work.

| From the original author | Added in this project |
|---|---|
| Base, waist, upper arm (Arm 01) and forearm (Arm 02) | Wrist pitch joint, parallel gripper, servo covers |
| The original 4-axis concept | Controller board, firmware, kinematics, digital twin, vision, documentation |

The original files are not redistributed here, because no licence is stated for them. [How to get them](docs/ORIGINAL_FILES.md).

Bundled third-party work: [three.js](https://threejs.org) (MIT, [licence](digital_twin/vendor/THREE_LICENSE.txt)) and the Barlow typeface (SIL OFL, [licence](digital_twin/fonts/OFL.txt)).

## Licence

| Files | Licence |
|---|---|
| Source code, except the CAD scripts below | [MIT](LICENSE) |
| Hardware designed in this project: the CAD scripts `wrist_6dof/wrist_cad.py` and `wrist_6dof/covers_cad.py`, STEP and STL files, 3D meshes, wiring diagrams | [CC BY-SA 4.0](LICENSE-HARDWARE) |
| Manuals, guides, images and animations | [CC BY-SA 4.0](LICENSE-HARDWARE) |
| Bundled three.js and Barlow | Their own licences, linked above |

These licences cover this project's own work only. They grant no rights to Mad Scientist's original design, including where it appears in renders, manuals or simplified meshes.

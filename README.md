# Camera-Guided SCARA Pick-and-Place

A 2-link SCARA arm that finds an object with a USB camera, converts its pixel position to workspace coordinates, and picks it up and places it in a repeating cycle. A Python/OpenCV program on the PC does the vision work. A Cypress PSoC 5LP microcontroller solves the inverse kinematics and drives the servos. The two talk over UART.

This was my final project for ASU EGR 455 (Robotics), Fall 2025. I did it solo, and the course allows it to be published.

## Results

| Metric | Value |
|---|---|
| Placement accuracy | ±0.5 cm |
| Pick-and-place cycle time | ~45 s |
| Workspace seen by camera | 22.0 × 14.7 cm at 640 × 480 |

<img src="Image/IMG for SCARA project.jpeg" alt="SCARA" width="400">

## How it works

```
USB camera ─▶ OpenCV detection ─▶ pixel→cm + rotation correction ─▶ UART (9600 baud)
                                                                          │
                                PSoC 5LP ◀────────────────────────────────┘
                                  ├─ 2-link inverse kinematics (atan2 + law of cosines)
                                  ├─ joint angle → PWM compare mapping
                                  └─ stepped servo motion: pick → drop-off → home → repeat
```

1. **Vision** (`vision/scara_vision.py`): finds the object in each frame. It converts pixel coordinates to centimeters (22.0 cm / 640 px by 14.7 cm / 480 px), then applies rotation matrices to correct for the camera's 3° skew and 180° flip.
2. **Link:** it sends each coordinate as a whole-number byte plus a decimal byte over serial, after a handshake.
3. **Firmware** (`firmware/main.c`): solves the joint angles in closed form, maps each angle linearly to a servo PWM compare value, and moves the joints in small steps so the motion stays smooth.

## Repository layout

```
firmware/                 PSoC Creator project (main.c, TopDesign schematic, project files)
vision/scara_vision.py    Camera detection and coordinate transform (Python)
demos/keypad-drawing/     Second demo: draw a square, triangle or circle from a 4x4 keypad
```

## Running it

**Firmware:** open `firmware/Cockerham_egr455_Final.cyprj` in PSoC Creator 4.4, build it, and program a CY8CKIT-059 (PSoC 5LP).

**Vision:**

```bash
pip install opencv-python numpy pyserial
python vision/scara_vision.py
```

Edit the camera index (`cv2.VideoCapture(1)`) and the serial port (`COM3`) at the top of the script to match your setup.

## Hardware

- 2-link SCARA arm with hobby servos. The 3D-printed brackets were provided by the course and aren't included here.
- USB webcam mounted above the workspace
- PSoC 5LP board, USB-UART

## Keypad drawing demo

`demos/keypad-drawing/` runs on the same arm: press 1, 2 or 3 on a 4×4 keypad and the arm draws a square, triangle or circle.

## Lessons learned

- Camera calibration and alignment: Camera positioning and calibration are critical for accurately identifying object locations and translating image coordinates into the SCARA robot's coordinate system.
- Mechanical precision: Small inaccuracies in the arm, joints, mounting points, or end effector can accumulate and negatively affect pick-and-place accuracy. 
- Integration challenges: Integrating the camera, robot, controller, and software requires ensuring that all subsystems communicate correctly and operate together reliably.
- Lighting and image processing: Consistent lighting and proper image-processing techniques are important for reliably detecting objects and determining their position and orientation.

## License

MIT. See [LICENSE](LICENSE).

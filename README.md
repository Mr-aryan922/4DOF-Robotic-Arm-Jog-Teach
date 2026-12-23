# 4DOF Robotic Arm – Jog & Teach Control

A four-degree-of-freedom (4DOF) robotic arm mini project with a Windows-based Jog & Teach application and ESP32-based control.

The current development focus is manual robot operation, teaching positions, and playing back recorded movements. ROS 2, MoveIt 2, and RViz integration are planned future development.

---

## Project Overview

This project combines the mechanical design, embedded control, and desktop software of a 4DOF robotic arm.

The Windows application provides an interface to jog the robot manually, record taught positions, and replay a sequence of positions. The ESP32 is used as the controller interface between the desktop application and the robot hardware through serial communication.

## Project Gallery

### Physical Robotic Arm

![Physical 4DOF robotic arm](<WhatsApp%20Image%202026-12-23%20at%201.57.42%20PM.jpeg>)

### Windows Jog & Teach Interface

![Windows Jog and Teach control interface](<Screenshot%202026-12-03%20100002.png>)

---

## Current Features

| Feature | Description |
|---|---|
| **4DOF robotic arm** | Four-degree-of-freedom robotic arm platform. |
| **Jog control** | Manually move the robot using the Windows application. |
| **Teach positions** | Record selected robot positions for a movement sequence. |
| **Playback** | Replay the recorded/taught positions. |
| **Gripper control** | Operate the gripper through the control application. |
| **ESP32 communication** | Send control commands between the Windows application and ESP32 over serial communication. |

## System Overview

The current control workflow is:

1. Connect the robotic arm controller to the Windows computer.
2. Open the Windows Jog & Teach application and establish serial communication.
3. Use the Jog controls to move the robot manually.
4. Record the required positions using the Teach function.
5. Use Playback to replay the taught sequence.
6. Operate the gripper using the application controls.

## Hardware and Software

### Hardware

- 4DOF robotic arm mechanical assembly
- ESP32 microcontroller
- Motor drivers and associated wiring
- Robotic arm gripper

Refer to the `hardware/` and `firmware/` folders for the project files and documentation currently available.

### Software

- Windows-based Jog & Teach control application
- ESP32 firmware
- Serial communication between the Windows application and ESP32

The `software/` folder contains the Windows application documentation and source-related files.

## Repository Structure

```text
4DOF-Robotic-Arm-Jog-Teach/
├── hardware/
│   ├── CAD/
│   ├── mechanical_design/
│   └── wiring_diagrams/
├── firmware/
│   └── ESP32/
├── software/
│   └── windows_jog_teach/
│       ├── source/
│       └── README.md
├── future_development/
│   └── README.md
└── README.md
```

Folder contents may expand as the project documentation and implementation are updated.

## Development Status

**Current stage:** Windows-based Jog & Teach control with ESP32 communication.

The current project documentation focuses on manual jogging, teaching positions, playback, and gripper operation.

## Future Development

The following areas are planned or under development and are not presented as completed features:

- ROS 2 Jazzy integration
- MoveIt 2 integration for motion planning
- RViz visualization
- Further integration between the existing robot controller and ROS 2

Progress will be documented as these features are implemented and tested.

## Safety Notes

- Keep hands and objects clear of the arm's moving joints and gripper.
- Check the mechanical assembly and wiring before powering the robot.
- Use suitable power supplies and motor-driver settings for the installed motors.
- Keep an emergency stop or safe power-disconnect method accessible during testing.

## Project

**Project type:** Mini Project  
**Project name:** 4DOF Robotic Arm – Jog & Teach Control  
**GitHub repository:** [Mr-aryan922/4DOF-Robotic-Arm-Jog-Teach](https://github.com/Mr-aryan922/4DOF-Robotic-Arm-Jog-Teach)

---

*This repository is being developed and documented as the project progresses.*

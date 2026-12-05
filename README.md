<div align="center">

# 🤖 Robot Arm Control Simulation

**A 3D robotic arm control and simulation project integrating Python, Arduino, and Proteus.**

[![Python](https://img.shields.io/badge/Python-3.14-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Arduino](https://img.shields.io/badge/Arduino-C%2FC%2B%2B-00979D?logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![PyVista](https://img.shields.io/badge/3D%20Twin-PyVista-150458)](https://docs.pyvista.org/)
[![Proteus](https://img.shields.io/badge/Simulation-Proteus-FF6F00)](https://www.labcenter.com/)

</div>

---

## 📸 Visual Preview

| 3D Digital Twin (Demo Mode) | 3D Digital Twin (Real / Proteus Mode) | Proteus Circuit Simulation |
| :---: | :---: | :---: |
| <img src="Media/Python_Demo.png" alt="Python 3D Digital Twin - Demo Mode" width="320"/> | <img src="Media/Python_Main.png" alt="Python 3D Digital Twin - Real Mode" width="320"/> | <img src="Media/Proteus.png" alt="Proteus Circuit Simulation" width="320"/> |

> 🎬 **Simulation Walkthrough Video:** [Watch the 2-Minute Demo on Google Drive](https://drive.google.com/file/d/12b2IqeJd08E1Jj_lKJWQuBlkKKHLgnHU/view?usp=drive_link)
---

## 📌 Project Overview

**Robot Arm Control Simulation** is an individual project developed as an optional practical project for the **Embedded Systems** course.

The project provides a graphical interface for controlling and visualizing a 5-DOF robotic arm in a simulated environment, combining Python-based control and 3D digital twin visualization, Arduino microcontroller programming, and Proteus circuit simulation.

---

## 🛠️ Technologies & Tools

| Category | Technologies |
| :--- | :--- |
| **Programming Languages** | Python, Arduino (C/C++) |
| **Python Libraries** | NumPy, PyVista, PySerial |
| **Development Environment** | Python, Arduino IDE |
| **Circuit Simulation** | Proteus Design Suite |
| **Serial Communication** | HHD Virtual Serial Port Tools |

---

## 📂 Project Structure

| Directory / File | Description |
| :--- | :--- |
| `Python/` | Contains the Python graphical interface and 3D visualization code (`Robot_Arm.py`). |
| `Arduino/` | Contains the Arduino source code responsible for the control logic (`Robot_Arm.ino` + `Robot_Arm.hex`). |
| `Proteus/` | Contains the complete Proteus circuit and simulation project files (`Robot Arm.pdsprj`). |
| `Media/` | Contains project screenshots and visual resources. |
| `README.md` | Project documentation. |
| `LICENSE` | Project license. |

---

## ⚙️ System Workflow

The project consists of three main components working together:

- **Python GUI (`Robot_Arm.py`):** Provides the graphical control interface, joint sliders, forward kinematics, and real-time 3D visualization of the robotic arm.
- **Arduino Code (`Robot_Arm.ino`):** Implements the control logic, automated sequences (`HOME`, `PICK`, `PUT`), motion smoothing, and floor-collision safety guard running on the simulated microcontroller.
- **Proteus Circuit (`Robot Arm.pdsprj`):** Simulates the electronic circuit, potentiometers, push-buttons, and servo motors of the robotic arm environment.

Communication between the Python application and Proteus is established through a virtual serial connection using **HHD Virtual Serial Port Tools** (`9600` baud), with the COM port settings already configured in the project code.

---

## 📋 Requirements

### Software

| Software | Purpose |
| :--- | :--- |
| **Windows** | Operating system |
| **Python 3.14** | Running the 3D graphical application |
| **Arduino IDE** | Running the arduino `.ino` code file |
| **Proteus Design Suite** | Opening and running the circuit simulation |
| **HHD Virtual Serial Port Tools** | Providing virtual serial communication (`COM1` ↔ `COM2`) |

### Hardware Configuration

| Component | Specification |
| :--- | :--- |
| **Microcontroller Board** | Arduino Nano (configured in Proteus schematic) |
| **Actuators & Inputs** | 5 Servo Motors, 5 Potentiometers, 3 Push-Buttons (`HOME`, `PICK`, `PUT`), 2 Status LEDs |

### Python Dependencies

Install all required Python libraries using:

    pip install numpy pyvista pyserial

*(Other modules used by the application are included in Python's standard library and do not require separate installation.)*

---

## 🚀 How to Run

Follow these steps to run the project:

### 1. Configure Proteus
1. Open `Proteus/Robot Arm.pdsprj` in **Proteus Design Suite**.
2. Double-click the Arduino component in the schematic to open its properties.
3. Set the generated `.hex` file as its **Program File**.
4. Save the project.

### 2. Run the Project
1. Open **HHD Virtual Serial Port Tools** to activate the virtual serial connection (`COM1` ↔ `COM2`).
2. Start the simulation in **Proteus**.
3. Run the Python application to open the 3D graphical control interface:

       python Python/Robot_Arm.py --port COM2 --baud 9600

   *(Optional — to test the 3D interface without Proteus, run: `python Python/Robot_Arm.py --demo`)*

3. The application and simulation will now communicate through the preconfigured virtual serial ports.

> **Note:** The default serial port settings (`COM2`, `9600` baud) are already defined in the project code, so no manual COM port assignment is required during normal setup.

---

## 🎓 Project Context

This project was developed individually as an optional practical project for the **Embedded Systems** course.

It demonstrates the integration of graphical control, 3D digital twin visualization, microcontroller programming, forward-kinematics collision safety, electronic circuit simulation, and virtual serial communication.

---

## 👨‍💻 Author

**Abdelhaleem Abushawish**
- **GitHub:** [haleem-ai](https://github.com/haleem-ai)
- **LinkedIn:** [Abdelhaleem Abushawish](http://www.linkedin.com/in/abdelhaleem-abushawish-21573242a)
- **Brand:** Haleem.AI

<p align="center"><i>Built with curiosity, engineering, and a passion for intelligent systems.</i></p>

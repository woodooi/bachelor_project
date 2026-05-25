# Magnetic Compass Calibration & Quality Control System

This repository contains a complete hardware-software suite for evaluating the metrological quality, calibrating, and testing **RM3100** magnetometers. It was developed to automatically assess sensors based on predefined tolerances and to perform Hard Iron (HI) and Soft Iron (SI) calibration.

## 🚀 Project Overview

The system consists of a motorized test stand that rotates the compass 360 degrees while collecting magnetic field data. The data is processed both on the microcontroller (for real-time basic evaluation) and on a PC application (for deep mathematical analysis and visualization).

### 1. Firmware (`compass_Stm32`)
A C++ project built with **PlatformIO** for the **STM32** microcontroller.
- **Hardware Abstraction:** Non-blocking I2C communication with the RM3100 sensor.
- **Motor Control:** Precise NEMA 17 stepper motor control via hardware timers (Interrupt-driven `HardwareTimer` at 20kHz) to eliminate vibration and blockages.
- **Math Engine:** Embedded Gradient Descent algorithm for on-the-fly Soft Iron calibration without heavy matrix operations.
- **Signal Processing:** Implements a discrete Fourier transform (Quadrature Detection) to extract signal phase and compute SNR.
- **Mechanical Hysteresis Fix:** "Binning" algorithm that averages CW (clockwise) and CCW (counter-clockwise) rotations to cancel out mechanical backlash.
- **UI:** SSD1306 OLED integration for local status display.

### 2. Software GUI (`compass`)
A **Python** application using `Tkinter` and `matplotlib` for the reference mathematical model and visualization.
- **Non-blocking Architecture:** Serial communication runs in a background daemon thread using callbacks to prevent UI freezing.
- **Reference Math Model:** Implements robust Ellipsoid Fitting (Least Squares method via `scipy.optimize`) to calculate Hard Iron offsets and the Soft Iron transformation matrix.
- **Automated Quality Control:** Evaluates the sensor against strict metrological thresholds:
  - **Phase Difference** (Orthogonality of axes)
  - **F_mean** (Absolute magnetic field intensity matching WMM)
  - **Ripple / Variance** (Peak-to-peak fluctuations)
- **Data Export:** Automated logging and exporting of test results to `.xlsx` (Excel) for batch tracking.

## ⚙️ Tolerances & Binning

Sensors are automatically graded into one of three categories:
- 🟢 **PASS (Green):** Phase err < 3°, F_mean inside [36.2..54.9] µT, Ripple < 0.5 µT.
- 🟡 **WARNING (Yellow):** Phase err 3°-5°, Ripple 0.5-1.0 µT.
- 🔴 **FAIL (Red):** Exceeds any hard limits.

*(For detailed limits, see `thresholds.md`)*.

## 🛠 Tech Stack
- **Hardware:** STM32, RM3100 Magnetometer, NEMA 17 Stepper, A4988 Driver, SSD1306 OLED.
- **Firmware:** C++, PlatformIO, STM32 HAL / Arduino core.
- **Software:** Python 3, Tkinter, Matplotlib, NumPy, SciPy, PySerial.

## 📂 Repository Structure
- `/compass_Stm32` - The PlatformIO C++ firmware source code.
- `/compass` - The Python PC application source code.
- `/thresholds.md` - Documentation of the metrological quality standards.

# Wireless Gesture-Controlled Mobile Robot via 6-DoF IMU Kalman Sensor Fusion & Adaptive Curvature PWM Drive

[![Firmware CI](https://github.com/phucphamdo/Controlling-Robot-Car/actions/workflows/firmware-ci.yml/badge.svg)](https://github.com/phucphamdo/Controlling-Robot-Car/actions/workflows/firmware-ci.yml)
[![MCU](https://img.shields.io/badge/MCU-Dual_STM32F103C8T6_(ARM_Cortex--M3)-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)](https://www.st.com/en/microcontrollers-microprocessors/stm32f103c8.html)
[![Language](https://img.shields.io/badge/Firmware-Embedded_C_(STM32_HAL)-00599C?style=flat-square&logo=c&logoColor=white)](./Tx_car)
[![DSP](https://img.shields.io/badge/Sensor_Fusion-2--State_Discrete_Kalman_Filter-D97706?style=flat-square)](./Tx_car/Core/Src/kalman.c)
[![Build](https://img.shields.io/badge/Build-CMake_%2B_arm--none--eabi--gcc-064F8C?style=flat-square&logo=cmake&logoColor=white)](./Tx_car/CMakeLists.txt)
[![Institution](https://img.shields.io/badge/HCMUT_(VNU--HCM)-MLIoT_Lab-0284C7?style=flat-square)](./Report)

<div align="center">
  <img src="./assets/robot-car-kalman-anim.svg" width="100%" alt="Live Dual-STM32 Kalman IMU Sensor Fusion & 4WD Adaptive Curvature Robot Control" />
</div>

## Abstract

This repository presents the end-to-end hardware architecture, embedded C firmware, mathematical control formulation, and experimental validation of a **wireless gesture-controlled four-wheel-drive (4WD) robotic vehicle** built on a dual-microcontroller **STM32F103C8T6 (ARM Cortex-M3)** platform.

The wearable transmitter node (**`Tx_car`**) acquires raw 3-axis accelerometer and 3-axis gyroscope measurements from an **MPU6050** inertial measurement unit (IMU) over `I2C`, estimates drift-compensated pitch and roll angles in real time via a **2-state discrete-time linear Kalman filter**, shapes human hand-tilt commands through a **piecewise quadratic deadzone control law**, and streams deterministic ASCII frames over an **HC-05 Bluetooth SPP (`UART`)** wireless link. The onboard receiver node (**`Rx_car`**) decodes incoming motion vectors and actuates four DC motors across an **8-direction adaptive curvature control space** using 4-channel hardware timer PWM (`TIM_CHANNEL_1..4`) and H-bridge drivers.

---

## System Architecture

```mermaid
flowchart LR
    subgraph TX["Wearable Transmitter Node (Tx_car — STM32F103C8T6)"]
        IMU["MPU6050 6-DoF IMU<br/>(Accel + Gyro)"] -- "I2C Bus" --> KF["2-State Discrete<br/>Kalman Filter"]
        KF -- "Pitch θ, Roll φ" --> CTRL["Quadratic Deadzone<br/>Control Law"]
        CTRL -- "(Forward, Turn)" --> ENC["ASCII Frame Encoder<br/>F:&lt;int16&gt; T:&lt;int16&gt;\n"]
    end

    ENC -- "UART / HC-05<br/>Bluetooth SPP" --> DEC

    subgraph RX["Mobile Chassis Receiver Node (Rx_car — STM32F103C8T6)"]
        IRQ["USART1_IRQn + 64B<br/>SPSC Ring Buffer"] --> DEC["UART Protocol Parser<br/>&amp; 300 ms Failsafe"]
        DEC -- "(F, T) Vector" --> KIN["8-Direction Adaptive<br/>Curvature Kinematics"]
        KIN -- "4x TIM PWM<br/>(CH1..CH4)" --> DRV["Dual H-Bridge<br/>Motor Drivers"]
        DRV --> MOT["4WD DC Motor<br/>Chassis (LF, RF, LR, RR)"]
    end
```

---

## Mathematical Formulation & Control Algorithms

### 1. Discrete-Time 2-State Kalman Filter (`Tx_car/Core/Src/kalman.c`)

To eliminate high-frequency accelerometer vibration noise alongside low-frequency gyroscope integration drift, attitude estimation on each axis models the state vector $\mathbf{x}_k = [\theta_k,\; b_k]^T$, where $\theta_k$ denotes the true tilt angle and $b_k$ denotes the instantaneous gyroscope bias:

$$\hat{\theta}_{k|k-1} = \hat{\theta}_{k-1|k-1} + \Delta t \cdot (\omega_k - \hat{b}_{k-1|k-1})$$

$$\mathbf{P}_{k|k-1} = \begin{bmatrix} 1 & -\Delta t \\ 0 & 1 \end{bmatrix} \mathbf{P}_{k-1|k-1} \begin{bmatrix} 1 & 0 \\ -\Delta t & 1 \end{bmatrix} + \begin{bmatrix} Q_{\theta}\,\Delta t & 0 \\ 0 & Q_{b}\,\Delta t \end{bmatrix}$$

Given accelerometer inclination measurement $z_k$, the innovation $y_k = z_k - \hat{\theta}_{k|k-1}$ and innovation variance $S_k = P_{00,k|k-1} + R_{\text{measure}}$ yield the Kalman gain $\mathbf{K}_k = [P_{00,k|k-1}/S_k,\; P_{10,k|k-1}/S_k]^T$ and posterior state update:

$$\begin{bmatrix} \hat{\theta}_{k|k} \\ \hat{b}_{k|k} \end{bmatrix} = \begin{bmatrix} \hat{\theta}_{k|k-1} \\ \hat{b}_{k-1|k-1} \end{bmatrix} + \mathbf{K}_k \, y_k$$

Empirically tuned covariance parameters in firmware: $Q_{\theta} = 0.001$, $Q_b = 0.003$, $R_{\text{measure}} = 0.03$.

### 2. Piecewise Quadratic Deadzone Control Law (`Tx_car/Core/Src/control.c`)

To suppress unintentional micro-tremors near a neutral hand posture while preserving full control authority at larger tilt angles, pitch and roll angles are mapped via an exponential (quadratic) response curve with deadzone threshold $\theta_{\text{dead}} = 8^\circ$, saturation ceiling $\theta_{\max} = 60^\circ$, and peak command magnitude $U_{\max} = 80$:

$$u(\theta) = \begin{cases} 0, & |\theta| \le \theta_{\text{dead}} \\[6pt] \operatorname{sgn}(\theta) \cdot U_{\max} \cdot \left(\dfrac{|\theta| - \theta_{\text{dead}}}{\theta_{\max} - \theta_{\text{dead}}}\right)^2, & \theta_{\text{dead}} < |\theta| < \theta_{\max} \\[8pt] \operatorname{sgn}(\theta) \cdot U_{\max}, & |\theta| \ge \theta_{\max} \end{cases}$$

### 3. Wireless Telemetry Frame & Adaptive Curvature Drive (`protocol.c`, `motor.c`)

- **Frame Encoding:** Bounded buffer serialization (`PROTOCOL_BUFFER_SIZE = 32`) formats commands as newline-delimited frames `F:<forward> T:<turn>\n` over UART/HC-05.
- **8-Sector Actuation Space:** The receiver maps $(F, T) \in [-100, 100]^2$ onto 9 discrete and continuous curvature states (`CAR_STOP`, `CAR_FORWARD`, `CAR_BACKWARD`, `CAR_TURN_LEFT`, `CAR_TURN_RIGHT`, `CAR_FORWARD_LEFT`, `CAR_FORWARD_RIGHT`, `CAR_BACKWARD_LEFT`, `CAR_BACKWARD_RIGHT`), driving four independent PWM compare registers (`TIM_CHANNEL_1` through `TIM_CHANNEL_4`, `MOTOR_PWM_MAX = 99`).

---

## Repository Structure

```text
Controlling-Robot-Car/
├── Tx_car/                     # STM32F103C8T6 Transmitter Firmware (CubeMX .ioc + CMake)
│   └── Core/
│       ├── Inc/                # mpu6050.h, kalman.h, control.h, protocol.h, hc05.h
│       └── Src/                # Sensor driver, Kalman filter, quadratic mapping & UART framing
├── Rx_car/                     # STM32F103C8T6 Receiver Firmware (CubeMX .ioc + CMake)
│   └── Core/
│       ├── Inc/                # motor.h, protocol.h, ring_buffer.h, hc05.h
│       └── Src/                # USART1 IRQ + 64B SPSC ring buffer, parser, 4-ch TIM PWM & kinematics
├── Report/                     # Full XeLaTeX Technical Report & TikZ / Draw.io FSM Schematics
├── Presentation/               # Academic Beamer LaTeX & Slide Deck (MLIoT Lab)
├── Demo/                       # Hardware-in-the-loop verification (FullDemo.mp4, uart.mp4, Wire.jpg)
├── tests/
│   ├── test_firmware_sil.c             # TX C99 SIL unit tests (Kalman convergence, control law, framing)
│   └── test_rx_protocol_and_loopback.c # RX UART parser, 64B SPSC ring buffer, 11 RC cmds & fuzz recovery
├── tools/                              # 200 Hz IMU Kalman SNR (+18.39 dB) & 9-sector kinematics benchmark
├── LICENSE                             # MIT License
└── .github/workflows/                  # Automated SIL unit test + ARM Cortex-M3 ELF cross-compile CI
```

---

## Verified ARM Cortex-M3 Memory Footprint (`STM32F103C8T6` — 64 KB Flash / 20 KB SRAM)

Measured via `arm-none-eabi-size` (`GNU Arm Embedded Toolchain 14.2.1`, **0 compiler warnings** on both targets):

| Target Binary | `.text` (B) | `.data` (B) | `.bss` (B) | Flash Used (`.text+.data`) | SRAM Used (`.data+.bss`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`Tx_car.elf`** *(IMU + Kalman + HC-05)* | `24,372` | `92` | `2,260` | **`24,464 B` (`37.3%`)** | **`2,352 B` (`11.5%`)** |
| **`Rx_car.elf`** *(IRQ + RingBuf + 4-Ch PWM)* | `17,056` | `92` | `2,180` | **`17,148 B` (`26.2%`)** | **`2,272 B` (`11.1%`)** |

**Receiver Safety & Real-Time Architecture:**
- **Non-Blocking Interrupt RX + Lock-Free SPSC Ring Buffer (`Rx_car/Core/Src/ring_buffer.c`):** `USART1_IRQHandler` pushes each incoming byte into a 64-byte power-of-2 ring buffer (`HAL_UART_Receive_IT`) and recovers automatically from UART overrun/framing errors (`HAL_UART_ErrorCallback` clears `ORE` and re-arms RX).
- **300 ms Bluetooth Failsafe Watchdog:** If no valid packet arrives for `> 300 ms`, `Rx_car` forces `Motor_Stop(&motor)` and resets commanded velocities to `(0, 0)` (`CAR_STOP`).
- **Clean Zero-Warning Builds:** Unused `HC05_AT_Command` helper in `Tx_car/Core/Src/main.c` is guarded behind `#ifdef HC05_ENABLE_AT_CONFIG`.

---

## Software-in-the-Loop (SIL) Verification & Target Build

### 1. Run Host C99 SIL Unit Tests (TX + RX) & 200 Hz Kalman SNR Benchmark
```bash
gcc -std=c99 -Wall -Wextra -Werror -O2 -ITx_car/Core/Inc \
  tests/test_firmware_sil.c Tx_car/Core/Src/kalman.c \
  Tx_car/Core/Src/control.c Tx_car/Core/Src/protocol.c -lm -o test_tx_sil && ./test_tx_sil

gcc -std=c99 -Wall -Wextra -Werror -O2 -IRx_car/Core/Inc \
  tests/test_rx_protocol_and_loopback.c Rx_car/Core/Src/protocol.c \
  Rx_car/Core/Src/ring_buffer.c -o test_rx_sil && ./test_rx_sil

python3 tools/kalman_control_benchmark.py --verify
```
> **Verification Scope Note (SIL vs Hardware Bench):** The `+18.39 dB` attenuation figure (`3.463°` raw RMSE $\rightarrow$ `0.417°` filtered RMSE, `< 0.06°` bias error under `+2.5°/s` drift) is measured on the **synthetic 200 Hz Software-in-the-Loop (SIL) benchmark** (`tools/kalman_control_benchmark.py`), distinct from the physical Bluetooth/4WD chassis demonstrations recorded in `Demo/` (`FullDemo.mp4`, `uart.mp4`). The RX interrupt + ring-buffer upgrade is host-unit-tested and cross-compiled cleanly for Cortex-M3; re-flashing and physical RF-loss timing verification remain recommended before field use.

### 2. Cross-Compile STM32F103 Target Firmware

Both `Tx_car` and `Rx_car` provide standalone `CMakeLists.txt` configurations compatible with the **GNU Arm Embedded Toolchain (`arm-none-eabi-gcc`)** and **STM32CubeMX** (`.ioc`):

```bash
# Build Transmitter Firmware
cmake -S Tx_car -B Tx_car/build -G Ninja
cmake --build Tx_car/build

# Build Receiver Firmware
cmake -S Rx_car -B Rx_car/build -G Ninja
cmake --build Rx_car/build
```

Flash the generated `.elf`/`.bin` binaries onto each **STM32F103C8T6 Blue Pill** board via `ST-LINK` (`STM32_Programmer_CLI` or `OpenOCD`).

---

## License

Released under the [MIT License](./LICENSE). Copyright (c) 2026 Phạm Đỗ Hồng Phúc.

---

## Authors & Academic Context

Developed as the Capstone Embedded C Project at **Machine Learning & IoT Lab (MLIoT Lab)** — **Ho Chi Minh City University of Technology (HCMUT – VNU-HCM)**.

- **Advisor / Mentor:** Võ Quang Vinh
- **Engineering Team:**
  - **Phạm Đỗ Hồng Phúc** — *Embedded C firmware architecture, TX/RX SIL verification suites (`tests/`), Kalman DSP benchmark (`tools/`), CI pipeline, and non-blocking `USART1_IRQn` + ring-buffer refactor*
  - **Nguyễn Công Tú · Mạch Viễn An · Nguyễn Phúc Khải** — *Collaborative team hardware integration, chassis wiring, STM32CubeMX peripheral bring-up, report & demo presentation*

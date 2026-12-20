# Controlling-Robot-Car

[![CI](https://github.com/phucphamdo/Controlling-Robot-Car/actions/workflows/firmware-ci.yml/badge.svg)](https://github.com/phucphamdo/Controlling-Robot-Car/actions/workflows/firmware-ci.yml)

A 4-wheel robot car you steer by tilting your hand. A glove-side STM32F103 reads an MPU6050, filters the angles with a Kalman filter and sends commands over a Bluetooth HC-05. A second STM32F103 on the car receives them and drives four motors with PWM. Group project at MLIoT Lab (HCMUT), advisor Võ Quang Vinh.

<div align="center">
  <img src="./Demo/Wire.jpg" width="60%" alt="Wiring of the car" />
</div>

## How it works

```
MPU6050 -> Kalman (pitch, roll) -> deadzone/curve -> "F:<fwd> T:<turn>\n" -> HC-05 ~~> HC-05 -> parser -> 4x PWM -> motors
          [Tx_car]                                                                     [Rx_car]
```

- **Tx_car**: reads the IMU over I2C, runs one 2-state Kalman filter per axis (angle + gyro bias), maps the tilt to a command. Small tilts (under 8 deg) are ignored, then the response grows quadratically up to 60 deg.
- **Rx_car**: receives bytes on USART1 by interrupt into a 64-byte ring buffer, parses the frames (also the single-letter commands from a phone app: F B L R G I H J S), and sets 4 PWM channels for 9 driving states. If no valid packet arrives for 300 ms the car stops.

## My part

I worked on the firmware side: the Kalman filter and control code, the packet parser, the host-side tests in `tests/`, the CI, and later the interrupt + ring buffer on the receiver. Hardware wiring, CubeMX setup, the report and demo were done together with Nguyễn Công Tú, Mạch Viễn An and Nguyễn Phúc Khải.

## Build and test

Host tests (plain gcc, no board needed):

```bash
gcc -std=c99 -Wall -Wextra -Werror -ITx_car/Core/Inc tests/test_firmware_sil.c \
    Tx_car/Core/Src/kalman.c Tx_car/Core/Src/control.c Tx_car/Core/Src/protocol.c -lm -o test_tx && ./test_tx

gcc -std=c99 -Wall -Wextra -Werror -IRx_car/Core/Inc tests/test_rx_protocol_and_loopback.c \
    Rx_car/Core/Src/protocol.c Rx_car/Core/Src/ring_buffer.c -o test_rx && ./test_rx

python3 tools/kalman_control_benchmark.py --verify
```

Firmware (arm-none-eabi-gcc + CMake + Ninja):

```bash
cmake -S Tx_car -B Tx_car/build -G Ninja && cmake --build Tx_car/build
cmake -S Rx_car -B Rx_car/build -G Ninja && cmake --build Rx_car/build
```

Size from `arm-none-eabi-size` (both build without warnings):

| | flash | RAM |
| :-- | --: | --: |
| Tx_car.elf | 24.5 KB | 2.4 KB |
| Rx_car.elf | 17.1 KB | 2.3 KB |

## Results, and what they mean

The benchmark script simulates a 200 Hz IMU with noise and a gyro bias: raw accelerometer error 3.46 deg RMS goes down to 0.42 deg after the filter (about 18 dB). That is a simulation, not a measurement on the real glove. The real car was only tested by driving it; see `Demo/` for the videos.

The interrupt-driven receiver was added after the demo. It compiles and the ring buffer is unit-tested on the PC, but I have not re-flashed the car with it yet.

## Folders

- `Tx_car/`, `Rx_car/` - the two CubeMX/CMake projects
- `tests/`, `tools/` - host tests and the Kalman benchmark
- `Report/`, `Presentation/`, `Demo/` - report, slides, photos/videos

MIT license.

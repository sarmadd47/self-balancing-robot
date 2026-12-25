# Self-Balancing Robot

Two-wheeled self-balancing robot built around an STM32F446RE, with a custom PCB planned later.

**Status: work in progress.** The robot does not balance yet. So far the IMU driver, tilt estimation and a verified 200 Hz loop are working; motors and control are still to come.

<img src="docs/bench_setup.jpg" alt="Bench setup" width="450">

*Bench setup: NUCLEO-F446RE with an LSM6DSOX IMU over STEMMA QT; logic analyzer probing PA5 (D13) for loop timing.*

## Hardware (so far)

- NUCLEO-F446RE (STM32F446RE, 84 MHz from HSI via PLL)
- Adafruit LSM6DSOX 6-DoF IMU over STEMMA QT, on I2C1 (PB8 = SCL, PB9 = SDA) at 400 kHz

### IMU wiring

| STEMMA QT wire | Signal | Nucleo pin |
|---|---|---|
| Red | 3V3 | 3V3 |
| Black | GND | GND |
| Blue | SDA | D14 / PB9 |
| Yellow | SCL | D15 / PB8 |

## Firmware

C with no RTOS; STM32 HAL for peripheral initialisation, register-level I2C transfers.

- **I2C:** register-level read/write routines (SR1/SR2 polling, ACK/NACK handling, timeouts).
- **IMU:** configured for 208 Hz output, ±2 g accelerometer, 250 dps gyro, with block data update and register auto-increment. Data is read as a 12-byte burst.
- **Control loop:** a TIM6 interrupt at 200 Hz sets a flag; the main loop does the work (nothing in the ISR). An overrun counter detects missed deadlines.
- **IMU fault handling:** at startup the WHO_AM_I value, the config writes and every calibration read are checked; on failure the firmware prints the error once per second and does not start the loop. In the loop, failed reads are counted (`rf` in the serial output). After any I2C error or timeout, `i2c_recover()` frees a stuck bus (up to 9 SCL pulses and a manual STOP) and re-initialises the peripheral. I2C timeouts are about 1 ms. At boot the bus is recovered and the IMU is soft-reset (CTRL3_C `SW_RESET`) before it is configured, since the IMU keeps its state across an MCU reset. `Error_Handler` reports over UART and blinks LD2 instead of hanging silently.
- **Tilt estimation:** gyro bias is calibrated at startup (400 samples over 2 s), then a complementary filter (alpha = 0.98) fuses the gyro rate with the accelerometer angle from `atan2`. After repeated tilting, gyro-only integration drifted to about -146° while the fused estimate tracked the accelerometer at about -109°.

## Timing verification

PA5 (D13) goes high during each loop iteration. It was measured with a logic analyzer in PulseView.

| Metric | Result |
|---|---|
| Loop period | 5.006 ms (199.76 Hz) |
| Loop execution time | 365 µs (~7.3% of the 5 ms budget) |
| Overruns | 0 |

The 0.12% period offset is within the HSI oscillator's ±1% tolerance. Execution time is dominated by the ~340 µs blocking I2C transfer.

The 365 µs / 7.3% figure covers the loop work only. Every 40th iteration also does a ~45-character blocking UART print (~3.9 ms at 115200 baud). That still fits inside the 5 ms budget (zero overruns), but it will be moved off the blocking path before the motor/PID code is added.

![Loop period](docs/loop_period.png)
![Loop width](docs/loop_width.png)

## Fault handling: before and after

A code review of the first version found that I2C failures were silent and the I2C timeout was far longer than the loop period. To test it, I unplugged the IMU while the loop was running.

**Before (original firmware):** the angles freeze on stale data with no warning, and the overrun counter jumps by about 320 per print line. Each failed read blocked for tens of milliseconds, so the 200 Hz loop missed hundreds of deadlines.

![Fault before](docs/fault_before.png)

**After (fault handling added):** the read-failure counter `rf` climbs by exactly 40 per line (every read fails, and there are 40 loop iterations per print), while `ov` stays at 0, so the loop keeps its 5 ms period. Resetting with the IMU disconnected stops at the startup check with a clear error instead of running on bad data.

![Fault after](docs/fault_after.png)

Normal boot with the startup progress messages:

![Boot log](docs/boot_log.png)

*Note: plugging the IMU in while the board is powered and then pressing RESET can leave the Nucleo's on-board ST-LINK unresponsive (no serial output, and the debugger reports a USB communication error) until the board is power-cycled. Power the board off before connecting or disconnecting sensors.*

## Motor and encoder bring-up

- **Driver and motors:** TB6612FNG breakout driving two Pololu 50:1 micro metal gearmotors (12 V) with 12 CPR magnetic encoders. The encoders are powered from 3.3 V, so their outputs are 3.3 V logic.
- **Power:** 12 V from a bench supply on VM, current-limited to 0.5 A for testing. The logic, encoders and IMU run from the Nucleo's 3.3 V.
- **PWM:** TIM1 CH1/CH2 on PA8 (D7) / PA9 (D8), 20 kHz (84 MHz / 4200).
- **Direction pins:** AIN1 PA4 (A2), AIN2 PB0 (A3), BIN1 PC1 (A4), BIN2 PC0 (A5), STBY PA10 (D2).
- **Encoders (quadrature, x4 mode):** left on TIM2 (PA0/A0, PA1/A1, 32-bit); right on TIM3 (PA6/D12, PA7/D11, 16-bit, to be extended in software later).

**Test:** the Nucleo user button cycles STOP / A FWD / A REV / B FWD / B REV at 30% duty. Each motor moved only its own encoder count, and the count direction reversed with the command. At 30% duty each encoder read roughly 300-315 counts per 200 ms (about 1,500 counts/s). There were zero loop overruns and zero IMU read failures throughout.

**Notes for the balance controller:**

- Both motors count negative on "forward".
- The motors are mirror-mounted, so one motor's direction will be inverted in software.
- There is about a 5% speed difference between the two motors at the same duty.

## Chassis v1 (foam board)

<p>
  <img src="docs/chassis_front.jpg" width="300" alt="Chassis front: Nucleo on the spine, IMU on the base">
  <img src="docs/chassis_back.jpg" width="300" alt="Chassis back: breadboard with the motor driver">
  <img src="docs/chassis_motor.jpg" width="300" alt="Gearmotor in its bracket under the base">
</p>

- **Frame:** hand-cut 3/16 in (4.8 mm) black foam board, hot-glued: a 114 x 68 mm base, two side walls (70 x 190 mm), a center spine (86.5 x 190 mm) and a top plate with a battery tray. It was laid out as a 3D model first, with a cut list.
- **Layout:** the motors hang under the base on the axle line, and the IMU sits low on the base near the axle. The Nucleo is on the front of the spine with its USB port on top, and the breadboard is on the back. The battery will sit high in the tray: a tall robot with its mass high falls more slowly, which makes it easier to balance.
- **Battery tray:** its walls are taller than the pack, so a fall lands on foam rather than on the LiPo.
- **Motor mounts:** Pololu #989 brackets, held with #2-56 screws through the base. Popsicle-stick backers under the screw heads stop them from crushing the foam.
- **Fixes during the build:**
  - The encoder end of each motor pushed against the base and tilted the wheels inward. I carved a shallow pocket in the base for each one.
  - The Nucleo's mounting holes land behind the breadboard, so its standoffs are hot-glued to the spine instead of bolted through it.
  - A motor driver that wasn't fully seated in the breadboard stopped both motors. I pressed it in with the spine supported from behind.
- **Verified on the chassis:** IMU WHO_AM_I and configuration ok; both encoders count; all motor modes pass at 12 V / 0.5 A; zero overruns and zero read failures throughout.

## Build and flash

1. Open the folder in VS Code with the STM32Cube extension.
2. Select the CMake **Debug** preset and build.
3. Flash using the **ST-LINK GDB server** debug configuration.

Serial output is on the ST-LINK virtual COM port at 115200 baud.

## Roadmap

- [x] TB6612FNG motor driver with Pololu 50:1 micro metal gearmotors with encoders (bring-up verified)
- [x] Chassis v1 (foam board), fully wired and tested
- [ ] Cascaded PID balance control
- [ ] Battery power (3S LiPo + 5 V regulator)
- [ ] Custom PCB
- [ ] FreeRTOS and DMA/interrupt-driven I2C

## License

My own code is under the [MIT License](LICENSE). The HAL, CMSIS and BSP files in `Drivers/` keep their original ST and Arm licenses (see the `LICENSE.txt` files there).

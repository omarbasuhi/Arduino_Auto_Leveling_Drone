# YMFC-AL Quadcopter Flight Controller (v2.0)

An Arduino (ATmega328P) quadcopter flight controller built with **PlatformIO**. It is a cleaned-up, modular, safer rewrite of the YMFC-AL flight controller by Joop Brokking ([brokking.net](http://www.brokking.net)), keeping the same hardware, wiring, EEPROM layout and tuning, so existing builds work unchanged.

> ## ⚠️ Safety
> A quadcopter can seriously injure people. **Remove the propellers** for all bench work (setup, ESC calibration, arming tests). Fly only in an open area, away from people, and at your own risk. This firmware is provided as-is, without any warranty. Read the code and test carefully before the first flight.

## Features

- 250 Hz control loop (exactly 4000 µs), PID rate control with **auto-level** (accelerometer + gyro complementary filter)
- MPU-6050 IMU over I²C at 400 kHz, PPM-per-channel receiver on D8–D11, 4 ESCs on D4–D7
- Battery voltage monitoring with low-voltage LED warning and thrust compensation
- **Radio failsafe**: on signal loss the craft levels itself, ramps the throttle down and disarms
- **IMU watchdog**: disarms if the MPU-6050 stops answering
- **Fault codes** on the LED instead of silently hanging
- Separate **setup program** (receiver + gyro calibration, written to EEPROM)
- Optional serial telemetry debug build (bench only)

## Hardware

| Function | Pin |
|---|---|
| ESC 1 – front-right, CCW | D4 |
| ESC 2 – rear-right, CW | D5 |
| ESC 3 – rear-left, CCW | D6 |
| ESC 4 – front-left, CW | D7 |
| Receiver channel 1–4 | D8, D9, D10, D11 |
| Status / warning LED | D12 (D13 on-board) |
| Battery voltage divider | A0 (≈5 V at 12.6 V, plus diode compensation) |
| MPU-6050 SDA / SCL | A4 / A5 |

Tested configuration assumed: Arduino Nano/Uno @ 16 MHz, MPU-6050, 3S LiPo, X-frame. **Only the MPU-6050 is supported by the flight firmware** (the setup program can still detect the L3G4200D / L3GD20H, but the flight firmware will refuse to start with them).

## Project layout

```
├── platformio.ini        # build environments
├── include/
│   ├── config.h          # ALL tunables: PID, filters, limits, failsafe, battery
│   ├── settings.h        # EEPROM layout
│   ├── imu.h  pid.h  receiver.h
└── src/
    ├── main.cpp          # setup(), 250 Hz loop, arming, mixer, ESC pulses
    ├── imu.cpp           # MPU-6050 driver, angle estimation
    ├── pid.cpp           # PID controller
    ├── receiver.cpp      # pin-change ISR + stick calibration/conversion
    ├── settings.cpp      # EEPROM loader
    └── setup/setup.cpp   # one-time setup program (separate build)
```

## Getting started

1. Install [VS Code](https://code.visualstudio.com/) and the **PlatformIO IDE** extension.
2. Clone this repository and open the folder in VS Code.
3. Connect the Arduino over USB (**remove the propellers and disconnect the flight battery**).

### Step 1 – Run the setup program (once)

```bash
pio run -e setup_nano -t upload
pio device monitor -b 57600
```

Use `setup_nano_new` for the new Nano bootloader or `setup_uno` for an Uno. Follow the instructions in the serial monitor: switch on the transmitter, centre the sticks, move each stick as requested, then tilt the quad when asked so the gyro axes are detected. At the end the data is stored in the EEPROM with the signature `JMB`.

### Step 2 – Calibrate your ESCs

Follow your ESC manufacturer's procedure (propellers off). The flight firmware sends 1000 µs "idle" pulses at power-up and while waiting for the receiver, and ESCs are usually calibrated with the standard ESC-calibration sketch for this project.

### Step 3 – Upload the flight firmware

```bash
pio run -e nanoatmega328 -t upload
```

(or `nanoatmega328new` / `uno`). Run `pio run` first to just compile.

## Start-up sequence

1. Power on the quad **flat and still**. The LED is on, the ESCs get ~5 s of idle pulses, then the gyro is calibrated (~8 s, LED blinks).
2. Switch the transmitter on, throttle down. The LED blinks until a valid throttle-low signal is received, then turns off.

### Arming / disarming

| Action | Sticks |
|---|---|
| **Arm** | throttle low + yaw **left**, then return yaw to centre |
| **Disarm** | throttle low + yaw **full right** |

Raising the throttle before yaw returns to centre cancels the arming request.

## LED codes

| LED | Meaning |
|---|---|
| 1 blink, pause, repeat | EEPROM empty – run the setup program |
| 2 blinks | MPU-6050 not found / unsupported gyro type |
| 3 blinks | I²C read errors during gyro calibration |
| Blinking slowly after start-up | Waiting for receiver (throttle low, yaw not left) |
| Solid on after start-up | Battery low (< 10.0 V), loop time > 4050 µs, or IMU lost |

## Tuning

Everything lives in `include/config.h`:

- `PID_GAINS_ROLL / PITCH / YAW` – `{P, I, D, limit}` (defaults: roll/pitch `1.3 / 0.04 / 18.0`, yaw `4.0 / 0.02 / 0`)
- `AUTO_LEVEL`, `LEVEL_ADJUST_GAIN`, `ACC_PITCH_TRIM`, `ACC_ROLL_TRIM` (spirit-level calibration)
- `FAILSAFE_*`, battery thresholds, throttle limits

Tune with props **on and the quad restrained** only if you know what you are doing; change one value at a time.

## Debug build (bench only)

```bash
pio run -e nanoatmega328_debug -t upload
pio device monitor -b 115200
```

Prints roll/pitch angle, battery value, arm state and the longest loop time at ~5 Hz. Serial output can disturb timing: **never fly with this build.**

## What changed from the original

**Bug fixes**
- `Wire.read()<<8 | Wire.read()` relied on undefined evaluation order → explicit byte reads
- Receiver values written in the ISR are now `volatile` and read atomically
- Accelerometer vector was computed in a `long` that can overflow at ±8 g → `float`
- ESC pulse end-time comparison is now rollover-safe (original misbehaves after ~70 min uptime)
- Corrupt EEPROM / divide-by-zero guards in the stick conversion
- Roll↔pitch yaw-coupling now uses the same pre-update values for both axes
- Setup program: missing braces in `check_gyro_axes()` (pitch/yaw axis could be overwritten), receiver check accepted a single valid channel

**New**
- Modular code base, all constants in `config.h`
- Radio failsafe, IMU watchdog, arming state machine (cancel on early throttle)
- Glitch filtering of receiver pulses, I-term reset when disarmed / at idle
- Register read-back verification of the MPU-6050 (all three config registers)
- Fault-code LED blinks, PlatformIO environments, optional debug telemetry

## Known limitations

- Written for the ATmega328P (direct port manipulation); it will not build for other MCUs.
- The code has been prepared but **not flight-tested by the author of this rewrite**; verify every step on the bench first and consider the failsafe settings carefully for your craft.
- Auto-level only; no acro-only mode, GPS, barometer or telemetry link.

## Credits and license

Based on the YMFC-AL project by **Joop Brokking** (brokking.net). Check the original author's terms of use before redistributing or using commercially, and add a `LICENSE` file that matches them before publishing.

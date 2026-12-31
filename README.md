# ServoHub-8: 8-channel servo controller with current limit and IMU

A controller for small robots: it drives eight hobby servos from a 2S or 3S battery, watches the total servo current and tilt, and cuts the servo signals on a stall or when the E-STOP button is pressed.

![ServoHub-8 rev 1.1, rendered from the design files](docs/img/cover.jpg)

*Rendered from the KiCad and CAD files.*

> **Status:** Rev 1.1 is a checked design, not a tested product. No board has been built yet. Order a small batch first and bring it up with a current-limited supply. Do not build rev 1.0; its pin assignments were wrong.

Project page: https://nguyenhuuthang1206-byte.github.io/servohub-8/

## Specification

| Part | Choice | Notes |
|---|---|---|
| Input | 2S or 3S LiPo, 6 to 12.6 V | 3 A fuse and SMBJ15A clamp |
| Servo supply | TPS54302 buck, 5.08 V, 3 A maximum | 10 uH / 4.6 A inductor, 330 uF bulk capacitor |
| Controller | ESP32-C3-WROOM-02 | USB serial for commands and telemetry |
| Servo outputs | PCA9685 at 0x40, 8 channels, 220 Ohm series resistors | Outputs are off during power-up |
| Current sense | INA219 at 0x41, 20 mOhm shunt | Read every 2 ms; three readings above 2.6 A switch the signals off |
| Tilt | MPU-6050 at 0x68 | Pitch and roll from a complementary filter |
| E-STOP | Push button wired to the PCA9685 output-enable line | Overrides the controller in hardware while pressed, then firmware latches the fault |
| Board | 80 x 52 mm, 2 layers, 1.6 mm, 1 oz | 62 parts, 0.15 mm minimum clearance |
| Case | 85.0 x 57.0 x 22.1 mm, 3D printed | M3 inserts, M3 x 12 screws |

## How it behaves

- The current limit runs in firmware. The E-STOP button acts in hardware.
- Switching the PCA9685 off stops the servo signals. It does not remove 5 V from the servos.
- The board can be programmed from USB alone. USB does not feed the servo rail.
- 3 A is shared by all eight servos. It suits micro servos, not large ones stalling together.

## Build

1. Solder the board (all SMD parts are on the top side), then the screw terminal and the eight servo headers.
2. Press four M3 x 6 mm heat-set inserts (4.0 mm hole) into the base.
3. Drop the printed E-STOP plunger into the lid from the inside.
4. Close the lid with four M3 x 12 screws. Four ears take M3 screws on the robot.

Check part availability before ordering. Component substitutions need the same footprint and ratings.

![Exploded view](docs/img/exploded.jpg)

## What was checked

- KiCad 10 electrical rules: 0 errors. Design rules: 0 errors, 0 unconnected, 0 schematic mismatches. The remaining warnings are silkscreen only.
- Every IC pin number and pin name comes from the KiCad library or the datasheet, and was listed from the finished board and read through once more.
- The case was checked against the 3D board with its components: no collisions (121 bodies).
- The firmware compiles with PlatformIO for the module on the board. It has not run on hardware yet.

## Changes from rev 1.0

- ESP32-C3, PCA9685, MPU-6050 and USB-C pins now follow the datasheets. In rev 1.0 they did not.
- INA219 moved to address 0x41. In rev 1.0 it shared 0x40 with the PCA9685.
- TPS54302 enable pin left open. Rev 1.0 tied it to the battery, above its 7 V limit.
- The logic supply can now run from the battery or from USB.
- Firmware reads the real sensors. The rev 1.0 firmware used fixed numbers.

## Files

- `hardware/` KiCad 10 project, Gerber and drill zip, BOM with manufacturer part numbers, placement file, STEP
- `firmware/` PlatformIO project
- `mechanical/` Case as STEP and STL, and the FreeCAD script `build_case.py`
- `docs/` Schematic and assembly drawing as PDF
- `software/` PC-side Python tools and tests

## License

Hardware and case: CERN-OHL-S v2. Firmware and software: MIT.

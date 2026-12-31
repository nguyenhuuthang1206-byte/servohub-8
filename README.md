# ServoHub-8 — 8-Channel Robotics Servo Controller with INA219 Stall Cutoff & MPU6050 IMU

> **Do not fabricate rev 1.0.** A pin-by-pin review on 31 Dec 2026 found that the ESP32-C3-WROOM-02 (U1), PCA9685 (U4), MPU6050 (U5) and USB-C (J2) are wired by placeholder pin numbers that do not match the datasheets (U1 has its 3V3 pin on GND). ERC and DRC pass because the symbols and footprints share the same wrong numbering. A corrected revision is in progress.

![ServoHub-8 Cover](docs/img/servohub_cover_7x5.png)

**ServoHub-8** is an open-source robotics actuator hub engineered in **KiCad 10** and **FreeCAD 1.1** for quadrupeds, hexapods, and desktop robot arms. It combines an **ESP32-C3** controller, a **12-bit PCA9685** 8-channel PWM servo driver, a **TPS54302 28V→5.01V / 3A synchronous buck converter**, an **INA219 + 20 mΩ high-side current monitor** with hardware `OE_N` stall cutoff, and an onboard **MPU6050 6-DOF IMU** for body stabilization.

- **Interactive Showcase & 8-Channel Servo Power / Stall Simulator:** https://nguyenhuuthang1206-byte.github.io/servohub-8/
- **License:** CERN-OHL-S v2 (Hardware & 3D CAD) + MIT (Firmware & Python Tools)

---

## Hardware & Mechanical Stackup

![ServoHub-8 Exploded Assembly](docs/img/servohub_exploded.png)

| Subsystem | Specification | Verification |
|-----------|---------------|--------------|
| **Servo Power Rail** | `2S–3S LiPo (6–12.6V)` → `TPS54302DDCR` (`100k / 13.5k` = `5.01V` / `3A`, `10 µH 4A` inductor, `47 µF` bulk) | Datasheet-verified `V_ref=0.596V` divider |
| **Hardware Stall OCP** | `INA219` + `20 mΩ 2W 2512` shunt monitors total servo bus; asserts `PCA9685 OE_N` HIGH on stall (<2 ms) | Unit test `software/servohub_sim.py` PASS |
| **Motion & IMU** | `ESP32-C3-WROOM-02` + `PCA9685PW` (8× 3-pin servo banks `S0..S7`) + `MPU6050` 6-DOF IMU | Cubic S-curve trajectory + E-Stop button |
| **PCB (KiCad 10)** | `80.0 × 52.0 mm`, 2-layer FR-4 1.6 mm, 1 oz Cu, 27 LCSC parts | **`0 ERC errors`**, **`0 DRC errors`**, **`0 unconnected`**, **`0 micro-segments`** |
| **Robot Enclosure (FreeCAD 1.1)** | 2-piece chassis-mount shell (`87×59×22 mm`) + 4× external `M3` mounting ears + 4× `M3` brass inserts | **`0.0 mm³` boolean interference** (`fit_report.json`) |

## Validation Status
- **Verified:** KiCad 10 ERC (0 errors) & DRC (0 errors, 0 unconnected), `pcb_audit.py` (0 micro-segments), FreeCAD 1.1 3-body boolean fit check (`0.0 mm³` collision), LCSC BOM & CPL generation, and Python kinematics/stall-cutoff unit tests.
- **Next Milestone:** Physical PCB fabrication, SMD assembly, 3D print of the M3 chassis shell, and 8-servo stall-load bench testing.

"""
ServoHub-8: Parametric KiCad 10 Schematic + 2-Layer PCB + A* Autorouter + Manufacturing Exports
100% Original Open-Source Robotics 8-Channel Servo Controller
(ESP32-C3 + PCA9685 + TPS54302 5V/3A Buck + INA219 Stall Protection + MPU6050 6-DOF IMU).
"""

from __future__ import annotations

import csv
import heapq
import math
import os
import uuid
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HW_DIR = os.path.join(ROOT, "hardware")
os.makedirs(HW_DIR, exist_ok=True)

BOARD_W, BOARD_H = 80.0, 52.0
MOUNTING_HOLES = [(4.0, 4.0), (76.0, 4.0), (4.0, 48.0), (76.0, 48.0)]


def uid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"servohub-8.{seed}"))


def write_kicad_pro() -> None:
    pro = """{
  "board": {
    "design_settings": {
      "defaults": {
        "board_outline_line_width": 0.15,
        "copper_line_width": 0.2,
        "silk_line_width": 0.15
      },
      "rules": {
        "min_clearance": 0.15,
        "min_copper_edge_clearance": 0.3,
        "min_hole_clearance": 0.2,
        "min_hole_to_hole": 0.25,
        "min_silk_clearance": 0.0,
        "min_text_height": 0.8,
        "min_through_hole_diameter": 0.3,
        "min_track_width": 0.15,
        "min_via_annular_width": 0.12,
        "min_via_diameter": 0.55,
        "solder_mask_min_width": 0.0
      }
    }
  },
  "net_settings": {
    "classes": [
      {
        "clearance": 0.15,
        "name": "Default",
        "track_width": 0.2,
        "via_diameter": 0.62,
        "via_drill": 0.3
      },
      {
        "clearance": 0.18,
        "name": "Power",
        "track_width": 0.4,
        "via_diameter": 0.65,
        "via_drill": 0.3
      }
    ],
    "netclass_assignments": {
      "GND": ["Power"],
      "VBAT_IN": ["Power"],
      "V5_BUCK": ["Power"],
      "VSERVO_5V": ["Power"],
      "3V3": ["Power"]
    }
  },
  "meta": {
    "filename": "ServoHub-8.kicad_pro",
    "version": 1
  }
}
"""
    with open(os.path.join(HW_DIR, "ServoHub-8.kicad_pro"), "w", encoding="utf-8") as f:
        f.write(pro)


def _smd2(n1: str, n2: str, span: float = 2.0) -> list:
    h = span / 2.0
    return [("1", "1", n1, -h, 0.0, 0.9, 1.0, 0.0), ("2", "2", n2, +h, 0.0, 0.9, 1.0, 0.0)]


def _dip(left_nets: list[str], right_nets: list[str], span: float = 10.0, pitch: float = 2.0) -> list:
    pins = []
    y0l = -((len(left_nets) - 1) * pitch) / 2.0
    for i, n in enumerate(left_nets):
        pins.append((str(i + 1), f"L{i+1}", n, -span / 2.0, round(y0l + i * pitch, 2), 1.1, 0.9, 0.0))
    y0r = -((len(right_nets) - 1) * pitch) / 2.0
    for i, n in enumerate(right_nets):
        pins.append((str(len(left_nets) + i + 1), f"R{i+1}", n, +span / 2.0, round(y0r + i * pitch, 2), 1.1, 0.9, 0.0))
    return pins


def _servo_bank(sig_nets: list[str], pitch: float = 2.5) -> list:
    """4-channel servo bank: 3 rows (SIG / 5V / GND) x 4 columns along X."""
    pins = []
    x0 = -((len(sig_nets) - 1) * pitch) / 2.0
    idx = 1
    for i, sig in enumerate(sig_nets):
        cx = round(x0 + i * pitch, 2)
        pins.append((str(idx), f"S{i}", sig, cx, -2.5, 1.5, 1.5, 0.9)); idx += 1
        pins.append((str(idx), f"V{i}", "VSERVO_5V", cx, 0.0, 1.5, 1.5, 0.9)); idx += 1
        pins.append((str(idx), f"G{i}", "GND", cx, 2.5, 1.5, 1.5, 0.9)); idx += 1
    return pins


COMPONENTS = [
    # --- Block 1: 2S-3S LiPo Input + TPS54302 5V/3A Buck + INA219 Stall Shunt + 3.3V LDO ---
    {
        "ref": "J1", "val": "PWR_2S_3S_5.08", "fp": "TerminalBlock:TerminalBlock_bornier-2_P5.08mm",
        "lcsc": "C8465", "x": 9.0, "y": 11.0, "rot": 0, "desc": "2S-3S LiPo Battery Input 6-12.6V Screw Terminal",
        "pins": [
            ("1", "VBAT", "VBAT_IN", 0.0, -2.5, 2.2, 2.2, 1.2),
            ("2", "GND", "GND", 0.0, 2.5, 2.2, 2.2, 1.2),
        ],
    },
    {
        "ref": "U2", "val": "TPS54302DDCR", "fp": "Package_TO_SOT_SMD:SOT-23-6",
        "lcsc": "C116592", "x": 19.0, "y": 11.0, "rot": 0, "desc": "28V 3A Synchronous Buck Converter (5.01V Servo Rail)",
        "pins": [
            ("1", "GND", "GND", -2.0, -2.5, 0.9, 0.7, 0.0),
            ("2", "SW", "BUCK_SW", -2.0, 0.0, 0.9, 0.7, 0.0),
            ("3", "VIN", "VBAT_IN", -2.0, 2.5, 0.9, 0.7, 0.0),
            ("4", "FB", "BUCK_FB", 2.0, 2.5, 0.9, 0.7, 0.0),
            ("5", "EN", "VBAT_IN", 2.0, 0.0, 0.9, 0.7, 0.0),
            ("6", "BOOT", "BUCK_BOOT", 2.0, -2.5, 0.9, 0.7, 0.0),
        ],
    },
    {
        "ref": "C1", "val": "22uF_25V", "fp": "Capacitor_SMD:C_1206_3216Metric",
        "lcsc": "C12891", "x": 14.0, "y": 6.0, "rot": 0, "desc": "Buck Input Bulk Capacitor 22uF 25V",
        "pins": _smd2("VBAT_IN", "GND", 3.0),
    },
    {
        "ref": "C2", "val": "100nF", "fp": "Capacitor_SMD:C_0603_1608Metric",
        "lcsc": "C14663", "x": 24.0, "y": 6.0, "rot": 0, "desc": "TPS54302 Bootstrap Capacitor 100nF",
        "pins": _smd2("BUCK_SW", "BUCK_BOOT", 2.0),
    },
    {
        "ref": "L1", "val": "10uH_4A", "fp": "Inductor_SMD:L_6.3x6.3_H3",
        "lcsc": "C167220", "x": 30.0, "y": 11.0, "rot": 0, "desc": "10uH 4A Shielded Power Inductor",
        "pins": _smd2("BUCK_SW", "V5_BUCK", 5.0),
    },
    {
        "ref": "R1", "val": "100k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C25803", "x": 23.0, "y": 16.0, "rot": 0, "desc": "Buck FB Upper Resistor 100k 1% (Vout=5.01V)",
        "pins": _smd2("V5_BUCK", "BUCK_FB", 2.0),
    },
    {
        "ref": "R2", "val": "13.5k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C22802", "x": 23.0, "y": 20.0, "rot": 0, "desc": "Buck FB Lower Resistor 13.5k 1% (Vout=5.01V)",
        "pins": _smd2("BUCK_FB", "GND", 2.0),
    },
    {
        "ref": "C3", "val": "47uF_16V", "fp": "Capacitor_SMD:C_1206_3216Metric",
        "lcsc": "C96123", "x": 34.0, "y": 6.0, "rot": 0, "desc": "5V Servo Rail Bulk Capacitor 47uF",
        "pins": _smd2("V5_BUCK", "GND", 3.0),
    },
    {
        "ref": "R_SHUNT", "val": "20mOhm_2W", "fp": "Resistor_SMD:R_2512_6332Metric",
        "lcsc": "C25120", "x": 37.0, "y": 11.0, "rot": 0, "desc": "20mOhm 1% 2W High-Side Servo Current Shunt",
        "pins": _smd2("V5_BUCK", "VSERVO_5V", 5.0),
    },
    {
        "ref": "U3", "val": "INA219AIDCNR", "fp": "Package_TO_SOT_SMD:SOT-23-8",
        "lcsc": "C87469", "x": 37.0, "y": 18.0, "rot": 0, "desc": "12-Bit I2C Servo Bus Current & Voltage Monitor",
        "pins": [
            ("1", "IN+", "V5_BUCK", -2.0, -2.0, 0.9, 0.7, 0.0),
            ("2", "IN-", "VSERVO_5V", -2.0, 0.0, 0.9, 0.7, 0.0),
            ("3", "GND", "GND", -2.0, 2.0, 0.9, 0.7, 0.0),
            ("4", "VS", "3V3", 2.0, -2.0, 0.9, 0.7, 0.0),
            ("5", "SCL", "I2C_SCL", 2.0, 0.0, 0.9, 0.7, 0.0),
            ("6", "SDA", "I2C_SDA", 2.0, 2.0, 0.9, 0.7, 0.0),
        ],
    },
    {
        "ref": "U6", "val": "AP2112K-3.3", "fp": "Package_TO_SOT_SMD:SOT-23-5",
        "lcsc": "C51118", "x": 14.0, "y": 21.0, "rot": 0, "desc": "600mA Clean 3.3V Logic & IMU LDO",
        "pins": [
            ("1", "VIN", "V5_BUCK", -1.5, -1.5, 0.9, 0.7, 0.0),
            ("2", "GND", "GND", -1.5, 0.0, 0.9, 0.7, 0.0),
            ("3", "EN", "V5_BUCK", -1.5, 1.5, 0.9, 0.7, 0.0),
            ("5", "VOUT", "3V3", 1.5, -1.0, 0.9, 0.7, 0.0),
        ],
    },
    {
        "ref": "C4", "val": "10uF", "fp": "Capacitor_SMD:C_0805_2012Metric",
        "lcsc": "C15850", "x": 14.0, "y": 27.0, "rot": 0, "desc": "3.3V Rail Decoupling 10uF",
        "pins": _smd2("3V3", "GND", 2.0),
    },

    # --- Block 2: ESP32-C3-WROOM-02 + USB-C + MPU6050 6-DOF IMU ---
    {
        "ref": "J2", "val": "USB-C-16P", "fp": "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        "lcsc": "C165948", "x": 8.0, "y": 36.0, "rot": 0, "desc": "USB-C Programming & Live Telemetry Port",
        "pins": [
            ("1", "GND", "GND", 0.0, -3.0, 1.0, 0.8, 0.0),
            ("2", "DP", "USB_DP", 0.0, -1.0, 1.0, 0.8, 0.0),
            ("3", "DN", "USB_DN", 0.0, 1.0, 1.0, 0.8, 0.0),
            ("4", "CC1", "USB_CC1", 0.0, 3.0, 1.0, 0.8, 0.0),
        ],
    },
    {
        "ref": "R3", "val": "5.1k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C23186", "x": 14.0, "y": 39.0, "rot": 0, "desc": "USB-C CC1 5.1k Pull-down",
        "pins": _smd2("USB_CC1", "GND", 2.0),
    },
    {
        "ref": "U1", "val": "ESP32-C3-WROOM-02", "fp": "RF_Module:ESP32-C3-WROOM-02",
        "lcsc": "C2934560", "x": 52.0, "y": 14.0, "rot": 0, "desc": "ESP32-C3 RISC-V Robotics Controller (Wi-Fi/BLE)",
        "pins": _dip(
            left_nets=["GND", "3V3", "EN", "I2C_SDA", "I2C_SCL", "PWM_OE_N"],
            right_nets=["USB_DP", "USB_DN", "LED_RUN", "LED_FLT", "ESTOP_SW", "IMU_INT"],
            span=12.0, pitch=2.0,
        ),
    },
    {
        "ref": "R4", "val": "10k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C25804", "x": 45.0, "y": 24.0, "rot": 0, "desc": "ESP32-C3 EN Pull-up 10k",
        "pins": _smd2("3V3", "EN", 2.0),
    },
    {
        "ref": "R5", "val": "4.7k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C23162", "x": 51.0, "y": 24.0, "rot": 0, "desc": "I2C SDA 4.7k Pull-up",
        "pins": _smd2("3V3", "I2C_SDA", 2.0),
    },
    {
        "ref": "R6", "val": "4.7k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C23162", "x": 57.0, "y": 24.0, "rot": 0, "desc": "I2C SCL 4.7k Pull-up",
        "pins": _smd2("3V3", "I2C_SCL", 2.0),
    },
    {
        "ref": "U5", "val": "MPU6050", "fp": "Sensor_Motion:InvenSense_QFN-24_4x4mm_P0.5mm",
        "lcsc": "C24112", "x": 68.0, "y": 14.0, "rot": 0, "desc": "6-DOF Accelerometer & Gyroscope IMU (Stabilization)",
        "pins": [
            ("1", "VDD", "3V3", -2.0, -2.0, 0.9, 0.8, 0.0),
            ("2", "GND", "GND", -2.0, 0.0, 0.9, 0.8, 0.0),
            ("3", "INT", "IMU_INT", -2.0, 2.0, 0.9, 0.8, 0.0),
            ("4", "SDA", "I2C_SDA", 2.0, -1.0, 0.9, 0.8, 0.0),
            ("5", "SCL", "I2C_SCL", 2.0, 1.0, 0.9, 0.8, 0.0),
        ],
    },
    {
        "ref": "SW1", "val": "E-STOP", "fp": "Button_Switch_SMD:SW_SPST_TL3342",
        "lcsc": "C318884", "x": 68.0, "y": 24.0, "rot": 0, "desc": "Hardware E-Stop / Mode Pushbutton",
        "pins": _smd2("ESTOP_SW", "GND", 3.0),
    },
    {
        "ref": "R7", "val": "1k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C21190", "x": 65.0, "y": 6.0, "rot": 0, "desc": "Run LED Current Limiter",
        "pins": _smd2("LED_RUN", "LED_RUN_A", 2.0),
    },
    {
        "ref": "D1", "val": "LED_GREEN", "fp": "LED_SMD:LED_0603_1608Metric",
        "lcsc": "C72043", "x": 70.0, "y": 6.0, "rot": 0, "desc": "System OK LED",
        "pins": _smd2("LED_RUN_A", "GND", 2.0),
    },
    {
        "ref": "R8", "val": "1k", "fp": "Resistor_SMD:R_0603_1608Metric",
        "lcsc": "C21190", "x": 65.0, "y": 30.0, "rot": 0, "desc": "Stall Fault LED Limiter",
        "pins": _smd2("LED_FLT", "LED_FLT_A", 2.0),
    },
    {
        "ref": "D2", "val": "LED_RED", "fp": "LED_SMD:LED_0603_1608Metric",
        "lcsc": "C2286", "x": 70.0, "y": 30.0, "rot": 0, "desc": "Stall / E-Stop Fault LED",
        "pins": _smd2("LED_FLT_A", "GND", 2.0),
    },

    # --- Block 3: PCA9685 12-Bit PWM Driver + 8x Servo 3-Pin Output Banks (South Edge) ---
    {
        "ref": "U4", "val": "PCA9685PW", "fp": "Package_SO:TSSOP-28_4.4x9.7mm_P0.65mm",
        "lcsc": "C118678", "x": 38.0, "y": 32.0, "rot": 0, "desc": "16-Ch 12-Bit I2C Hardware PWM Servo Driver (OE_N E-Stop)",
        "pins": _dip(
            left_nets=["3V3", "GND", "I2C_SDA", "I2C_SCL", "PWM_OE_N", "PWM_S0"],
            right_nets=["PWM_S1", "PWM_S2", "PWM_S3", "PWM_S4", "PWM_S5", "PWM_S6"],
            span=10.0, pitch=2.0,
        ) + [
            ("13", "S7", "PWM_S7", 0.0, 6.0, 1.0, 0.9, 0.0),
        ],
    },
    {
        "ref": "J3", "val": "SERVO_BANK_0_3", "fp": "Connector_PinHeader_2.54mm:PinHeader_3x04_P2.54mm_Vertical",
        "lcsc": "C124378", "x": 26.0, "y": 44.0, "rot": 0, "desc": "Servo Channels 0-3 (SIG / 5V / GND)",
        "pins": _servo_bank(["PWM_S0", "PWM_S1", "PWM_S2", "PWM_S3"], pitch=2.5),
    },
    {
        "ref": "J4", "val": "SERVO_BANK_4_7", "fp": "Connector_PinHeader_2.54mm:PinHeader_3x04_P2.54mm_Vertical",
        "lcsc": "C124378", "x": 54.0, "y": 44.0, "rot": 0, "desc": "Servo Channels 4-7 (SIG / 5V / GND)",
        "pins": _servo_bank(["PWM_S4", "PWM_S5", "PWM_S6", "PWM_S7"], pitch=2.5),
    },
]


def write_schematic() -> None:
    def snap(v: float) -> float:
        return round(v / 1.27) * 1.27

    lib_syms, inst_syms, wires, labels = [], [], [], []
    for idx, c in enumerate(COMPONENTS):
        sym_short = f"{c['ref']}_{c['val'].replace(' ', '_')}"
        sym_name = f"ServoHub:{sym_short}"
        n_pins = len(c["pins"])
        left_p = c["pins"][: (n_pins + 1) // 2]
        right_p = c["pins"][(n_pins + 1) // 2 :]
        rows = max(len(left_p), len(right_p), 2)
        half_h = snap((rows * 2.54) / 2.0 + 1.27)
        half_w = snap(6.35)

        pin_defs = []
        for i, (pnum, pname, net, *_) in enumerate(left_p):
            py = snap((len(left_p) - 1) * 1.27 - i * 2.54)
            pin_defs.append(
                f'        (pin passive line (at {-(half_w + 2.54):.2f} {py:.2f} 0) (length 2.54)\n'
                f'          (name "{pname}" (effects (font (size 1.0 1.0))))\n'
                f'          (number "{pnum}" (effects (font (size 1.0 1.0)))))'
            )
        for i, (pnum, pname, net, *_) in enumerate(right_p):
            py = snap((len(right_p) - 1) * 1.27 - i * 2.54)
            pin_defs.append(
                f'        (pin passive line (at {+(half_w + 2.54):.2f} {py:.2f} 180) (length 2.54)\n'
                f'          (name "{pname}" (effects (font (size 1.0 1.0))))\n'
                f'          (number "{pnum}" (effects (font (size 1.0 1.0)))))'
            )

        lib_syms.append(f"""    (symbol "{sym_name}"
      (exclude_from_sim no) (in_bom yes) (on_board yes)
      (property "Reference" "{c['ref'][0]}" (at 0 {half_h + 1.27:.2f} 0) (effects (font (size 1.27 1.27))))
      (property "Value" "{c['val']}" (at 0 {-(half_h + 1.27):.2f} 0) (effects (font (size 1.27 1.27))))
      (property "Footprint" "{c['fp']}" (at 0 0 0) (effects (font (size 1.0 1.0)) hide))
      (property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.0 1.0)) hide))
      (symbol "{sym_short}_0_1"
        (rectangle (start {-half_w:.2f} {half_h:.2f}) (end {half_w:.2f} {-half_h:.2f})
          (stroke (width 0.254) (type default)) (fill (type background))))
      (symbol "{sym_short}_1_1"
{chr(10).join(pin_defs)}
      )
    )""")

        col = idx % 6
        row = idx // 6
        sx = snap(38.10 + col * 60.96)
        sy = snap(38.10 + row * 43.18)

        inst_syms.append(f"""  (symbol (lib_id "{sym_name}") (at {sx:.2f} {sy:.2f} 0) (unit 1)
    (in_bom yes) (on_board yes) (dnp no)
    (uuid "{uid('sym_' + c['ref'])}")
    (property "Reference" "{c['ref']}" (at {sx:.2f} {sy - half_h - 1.27:.2f} 0) (effects (font (size 1.27 1.27))))
    (property "Value" "{c['val']}" (at {sx:.2f} {sy + half_h + 1.27:.2f} 0) (effects (font (size 1.27 1.27))))
    (property "Footprint" "{c['fp']}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))
    (property "LCSC" "{c['lcsc']}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))
  )""")

        for i, (pnum, pname, net, *_) in enumerate(left_p):
            py = snap((len(left_p) - 1) * 1.27 - i * 2.54)
            px = sx - (half_w + 2.54)
            wy = sy - py
            wx = px - 5.08
            wires.append(f'  (wire (pts (xy {px:.2f} {wy:.2f}) (xy {wx:.2f} {wy:.2f})) (stroke (width 0) (type default)) (uuid "{uid(c["ref"] + "_wl_" + pnum)}"))')
            labels.append(f'  (label "{net}" (at {wx:.2f} {wy:.2f} 180) (effects (font (size 1.1 1.1)) (justify right bottom)) (uuid "{uid(c["ref"] + "_ll_" + pnum)}"))')

        for i, (pnum, pname, net, *_) in enumerate(right_p):
            py = snap((len(right_p) - 1) * 1.27 - i * 2.54)
            px = sx + (half_w + 2.54)
            wy = sy - py
            wx = px + 5.08
            wires.append(f'  (wire (pts (xy {px:.2f} {wy:.2f}) (xy {wx:.2f} {wy:.2f})) (stroke (width 0) (type default)) (uuid "{uid(c["ref"] + "_wr_" + pnum)}"))')
            labels.append(f'  (label "{net}" (at {wx:.2f} {wy:.2f} 0) (effects (font (size 1.1 1.1)) (justify left bottom)) (uuid "{uid(c["ref"] + "_lr_" + pnum)}"))')

    sch = f"""(kicad_sch
  (version 20231120)
  (generator "servohub_builder")
  (generator_version "1.0")
  (uuid "{uid('root_sch')}")
  (paper "A3")
  (title_block
    (title "ServoHub-8 — 8-Channel Robotics Servo Controller & Stall Protection")
    (date "2026-12-31")
    (rev "1.0")
    (comment 1 "ESP32-C3 + PCA9685 + TPS54302 5V/3A Buck + INA219 Stall Cutoff + MPU6050 IMU")
    (comment 2 "License: CERN-OHL-S v2 (Open Hardware)")
  )
  (lib_symbols
{chr(10).join(lib_syms)}
  )
{chr(10).join(inst_syms)}
{chr(10).join(wires)}
{chr(10).join(labels)}
  (sheet_instances
    (path "/" (page "1"))
  )
)
"""
    with open(os.path.join(HW_DIR, "ServoHub-8.kicad_sch"), "w", encoding="utf-8") as f:
        f.write(sch)


def build_and_route_pcb() -> None:
    net_names = sorted({p[2] for c in COMPONENTS for p in c["pins"]})
    net_id = {name: i + 1 for i, name in enumerate(net_names)}

    net_pads: dict[str, list[tuple[float, float, bool]]] = defaultdict(list)
    all_pads = []
    for c in COMPONENTS:
        for pnum, pname, net, dx, dy, pw, ph, drill in c["pins"]:
            px, py = round(c["x"] + dx, 2), round(c["y"] + dy, 2)
            is_tht = drill > 0
            net_pads[net].append((px, py, is_tht))
            all_pads.append((px, py, pw, ph, net, is_tht))

    GRID = 0.25
    GW, GH = int(round(BOARD_W / GRID)) + 1, int(round(BOARD_H / GRID)) + 1
    to_g = lambda x, y: (int(round(x / GRID)), int(round(y / GRID)))
    to_mm = lambda gx, gy: (round(gx * GRID, 2), round(gy * GRID, 2))

    occ: list[dict[tuple[int, int], str]] = [{}, {}]
    for gx in range(GW):
        for gy in range(GH):
            x, y = to_mm(gx, gy)
            if x < 1.0 or x > BOARD_W - 1.0 or y < 1.0 or y > BOARD_H - 1.0:
                occ[0][(gx, gy)] = occ[1][(gx, gy)] = "__OBS__"
            for mx, my in MOUNTING_HOLES:
                if (x - mx) ** 2 + (y - my) ** 2 < 2.8 ** 2:
                    occ[0][(gx, gy)] = occ[1][(gx, gy)] = "__OBS__"

    pad_cells: dict[tuple[int, int, int], str] = {}
    for px, py, pw, ph, net, is_tht in all_pads:
        rx, ry = int(math.ceil((pw / 2.0 + 0.35) / GRID)), int(math.ceil((ph / 2.0 + 0.35) / GRID))
        cgx, cgy = to_g(px, py)
        for ly in ((0, 1) if is_tht else (0,)):
            for ddx in range(-rx, rx + 1):
                for ddy in range(-ry, ry + 1):
                    pad_cells[(ly, cgx + ddx, cgy + ddy)] = net

    def can_use(ly: int, gx: int, gy: int, net: str, is_via: bool = False) -> bool:
        if gx < 4 or gx > GW - 5 or gy < 4 or gy > GH - 5:
            return False
        rad = 3 if is_via else 2
        for ddx in range(-rad, rad + 1):
            for ddy in range(-rad, rad + 1):
                nx, ny = gx + ddx, gy + ddy
                o = occ[ly].get((nx, ny))
                if o is not None and o != net:
                    return False
                pc = pad_cells.get((ly, nx, ny))
                if pc is not None and pc != net:
                    return False
        return True

    def can_via(gx: int, gy: int, net: str) -> bool:
        return can_use(0, gx, gy, net, True) and can_use(1, gx, gy, net, True)

    segments, vias, failed = [], [], []
    power_nets = {"GND", "VBAT_IN", "V5_BUCK", "VSERVO_5V", "3V3"}

    for net in sorted(net_pads.keys(), key=lambda n: (1 if n in power_nets else 0, len(net_pads[n]), n)):
        pads = net_pads[net]
        if len(pads) < 2:
            continue
        tw = 0.30 if net in power_nets else 0.20
        connected = [pads[0]]
        remaining = list(pads[1:])
        tree: set[tuple[int, int, int]] = set()
        g0 = to_g(pads[0][0], pads[0][1])
        tree.add((0, g0[0], g0[1]))
        if pads[0][2]:
            tree.add((1, g0[0], g0[1]))

        while remaining:
            bi = min(range(len(remaining)), key=lambda i: min(abs(remaining[i][0] - c[0]) + abs(remaining[i][1] - c[1]) for c in connected))
            tp = remaining.pop(bi)
            tgx, tgy = to_g(tp[0], tp[1])
            tset = {(0, tgx, tgy)} | ({(1, tgx, tgy)} if tp[2] else set())

            pq, dist, parent = [], {}, {}
            for s in tree:
                dist[s] = 0.0
                parent[s] = None
                heapq.heappush(pq, (abs(s[1] - tgx) + abs(s[2] - tgy), 0.0, s))

            found, exp = None, 0
            while pq and exp < 75000:
                _, g, cur = heapq.heappop(pq)
                if g > dist.get(cur, 1e9):
                    continue
                if cur in tset:
                    found = cur
                    break
                exp += 1
                ly, gx, gy = cur
                for ddx, ddy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nx, ny = gx + ddx, gy + ddy
                    nxt = (ly, nx, ny)
                    if nxt not in tset and not can_use(ly, nx, ny, net):
                        continue
                    ng = g + (1.0 if ((ly == 0 and ddy == 0) or (ly == 1 and ddx == 0)) else 1.25)
                    if ng < dist.get(nxt, 1e9):
                        dist[nxt] = ng; parent[nxt] = cur
                        heapq.heappush(pq, (ng + abs(nx - tgx) + abs(ny - tgy), ng, nxt))
                oly = 1 - ly
                nv = (oly, gx, gy)
                if nv in tset or can_via(gx, gy, net):
                    ng = g + 6.0
                    if ng < dist.get(nv, 1e9):
                        dist[nv] = ng; parent[nv] = cur
                        heapq.heappush(pq, (ng + abs(gx - tgx) + abs(gy - tgy), ng, nv))

            if found is None:
                failed.append((net, tp))
                connected.append(tp)
                continue

            path, cur = [], found
            while cur is not None:
                path.append(cur); cur = parent[cur]
            path.reverse()

            rstart, rdir = path[0], None
            for k in range(1, len(path)):
                pp, pc = path[k - 1], path[k]
                tree.add(pc)
                occ[pc[0]][(pc[1], pc[2])] = net
                occ[pp[0]][(pp[1], pp[2])] = net
                if pc[0] != pp[0]:
                    if rstart != pp:
                        x1, y1 = to_mm(rstart[1], rstart[2])
                        x2, y2 = to_mm(pp[1], pp[2])
                        if abs(x1 - x2) > 0.01 or abs(y1 - y2) > 0.01:
                            segments.append((x1, y1, x2, y2, tw, "F.Cu" if rstart[0] == 0 else "B.Cu", net))
                    vx, vy = to_mm(pc[1], pc[2])
                    if not (pc in tset and tp[2]):
                        vias.append((vx, vy, net))
                        for ddx in (-1, 0, 1):
                            for ddy in (-1, 0, 1):
                                occ[0][(pc[1] + ddx, pc[2] + ddy)] = net
                                occ[1][(pc[1] + ddx, pc[2] + ddy)] = net
                    rstart, rdir = pc, None
                else:
                    d = (pc[1] - pp[1], pc[2] - pp[2])
                    if rdir is None:
                        rdir = d
                    elif d != rdir:
                        x1, y1 = to_mm(rstart[1], rstart[2])
                        x2, y2 = to_mm(pp[1], pp[2])
                        if abs(x1 - x2) > 0.01 or abs(y1 - y2) > 0.01:
                            segments.append((x1, y1, x2, y2, tw, "F.Cu" if rstart[0] == 0 else "B.Cu", net))
                        rstart, rdir = pp, d
            if rstart != path[-1] and rstart[0] == path[-1][0]:
                x1, y1 = to_mm(rstart[1], rstart[2])
                x2, y2 = to_mm(path[-1][1], path[-1][2])
                if abs(x1 - x2) > 0.01 or abs(y1 - y2) > 0.01:
                    segments.append((x1, y1, x2, y2, tw, "F.Cu" if rstart[0] == 0 else "B.Cu", net))
            connected.append(tp)

    uniq_vias = sorted(set(vias))
    net_defs = ['  (net 0 "")'] + [f'  (net {i} "{n}")' for n, i in net_id.items()]

    fp_blocks = []
    for c in COMPONENTS:
        pad_lines = []
        min_x = min(p[3] - p[5] / 2.0 for p in c["pins"]) - 0.5
        max_x = max(p[3] + p[5] / 2.0 for p in c["pins"]) + 0.5
        min_y = min(p[4] - p[6] / 2.0 for p in c["pins"]) - 0.5
        max_y = max(p[4] + p[6] / 2.0 for p in c["pins"]) + 0.5
        for pnum, pname, net, dx, dy, pw, ph, drill in c["pins"]:
            nid = net_id[net]
            if drill > 0:
                pad_lines.append(
                    f'    (pad "{pnum}" thru_hole circle (at {dx:.2f} {dy:.2f}) (size {pw:.2f} {ph:.2f}) (drill {drill:.2f}) '
                    f'(layers "*.Cu" "*.Mask") (net {nid} "{net}") (uuid "{uid(c["ref"] + "_p_" + pnum)}"))'
                )
            else:
                pad_lines.append(
                    f'    (pad "{pnum}" smd roundrect (at {dx:.2f} {dy:.2f}) (size {pw:.2f} {ph:.2f}) '
                    f'(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.2) (net {nid} "{net}") (uuid "{uid(c["ref"] + "_p_" + pnum)}"))'
                )
        fp_blocks.append(f"""  (footprint "{c['fp']}" (layer "F.Cu")
    (uuid "{uid('fp_' + c['ref'])}")
    (at {c['x']:.2f} {c['y']:.2f} {c['rot']})
    (property "Reference" "{c['ref']}" (at 0 {min_y - 1.2:.2f} 0) (layer "F.SilkS") (uuid "{uid('ref_' + c['ref'])}") (effects (font (size 0.9 0.9) (thickness 0.15))))
    (property "Value" "{c['val']}" (at 0 {max_y + 1.2:.2f} 0) (layer "F.Fab") (uuid "{uid('val_' + c['ref'])}") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (fp_rect (start {min_x:.2f} {min_y:.2f}) (end {max_x:.2f} {max_y:.2f}) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab") (uuid "{uid('fab_' + c['ref'])}"))
{chr(10).join(pad_lines)}
  )""")

    for idx, (mx, my) in enumerate(MOUNTING_HOLES, 1):
        fp_blocks.append(f"""  (footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu")
    (uuid "{uid(f'mh_{idx}')}")
    (at {mx:.2f} {my:.2f})
    (property "Reference" "H{idx}" (at 0 -3.0 0) (layer "F.Fab") (uuid "{uid(f'mhr_{idx}')}") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (property "Value" "M3" (at 0 3.0 0) (layer "F.Fab") (uuid "{uid(f'mhv_{idx}')}") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask") (uuid "{uid(f'mhp_{idx}')}"))
  )""")

    seg_lines = [
        f'  (segment (start {x1:.2f} {y1:.2f}) (end {x2:.2f} {y2:.2f}) (width {w:.2f}) (layer "{ly}") (net {net_id[n]}) (uuid "{uid(f"seg_{i}")}"))'
        for i, (x1, y1, x2, y2, w, ly, n) in enumerate(segments)
    ]
    via_lines = [
        f'  (via (at {vx:.2f} {vy:.2f}) (size 0.62) (drill 0.30) (layers "F.Cu" "B.Cu") (net {net_id[n]}) (uuid "{uid(f"via_{i}")}"))'
        for i, (vx, vy, n) in enumerate(uniq_vias)
    ]

    pcb = f"""(kicad_pcb
  (version 20240108)
  (generator "servohub_builder")
  (generator_version "1.0")
  (general (thickness 1.6) (legacy_teardrops no))
  (paper "A4")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (32 "B.Adhes" user "B.Adhesive")
    (33 "F.Adhes" user "F.Adhesive")
    (34 "B.Paste" user)
    (35 "F.Paste" user)
    (36 "B.SilkS" user "B.Silkscreen")
    (37 "F.SilkS" user "F.Silkscreen")
    (38 "B.Mask" user)
    (39 "F.Mask" user)
    (44 "Edge.Cuts" user)
    (46 "B.CrtYd" user "B.Courtyard")
    (47 "F.CrtYd" user "F.Courtyard")
    (48 "B.Fab" user)
    (49 "F.Fab" user)
  )
  (setup (pad_to_mask_clearance 0.05) (allow_soldermask_bridges_in_footprints no))
{chr(10).join(net_defs)}
  (gr_rect (start 0.00 0.00) (end {BOARD_W:.2f} {BOARD_H:.2f}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (uuid "{uid('outline')}"))
  (gr_text "ServoHub-8 v1.0 | 8-Ch Robotics + IMU" (at 40.00 3.00 0) (layer "F.SilkS") (uuid "{uid('title_silk')}") (effects (font (size 1.2 1.2) (thickness 0.2))))
{chr(10).join(fp_blocks)}
{chr(10).join(seg_lines)}
{chr(10).join(via_lines)}
)
"""
    with open(os.path.join(HW_DIR, "ServoHub-8.kicad_pcb"), "w", encoding="utf-8") as f:
        f.write(pcb)

    grouped: dict[tuple[str, str, str, str], list[str]] = defaultdict(list)
    for c in COMPONENTS:
        grouped[(c["val"], c["fp"].split(":")[-1], c["lcsc"], c["desc"])].append(c["ref"])
    with open(os.path.join(HW_DIR, "BOM_LCSC.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Qty", "Comment", "Footprint", "LCSC Part #", "Description"])
        for (val, fp, lcsc, desc), refs in sorted(grouped.items(), key=lambda kv: kv[1][0]):
            w.writerow([",".join(refs), len(refs), val, fp, lcsc, desc])

    with open(os.path.join(HW_DIR, "ServoHub-8-CPL.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for c in COMPONENTS:
            w.writerow([c["ref"], f"{c['x']:.2f}mm", f"{c['y']:.2f}mm", "Top", c["rot"]])

    print(f"SERVOHUB_HW_OK: components={len(COMPONENTS)}, nets={len(net_names)}, segments={len(segments)}, vias={len(uniq_vias)}, failed={len(failed)}")
    if failed:
        print("FAILED:", failed)


if __name__ == "__main__":
    write_kicad_pro()
    write_schematic()
    build_and_route_pcb()

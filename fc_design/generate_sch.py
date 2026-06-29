#!/usr/bin/env python3
"""
NanoPilot H7 — KiCad Schematic Generator
Generates a valid .kicad_sch file for KiCad 7.0+
"""

import uuid
import os

# KiCad UUID format: 00000000-0000-0000-0000-000000000000
def kicad_uuid(seed=None):
    """Generate a KiCad-compatible UUID."""
    if seed is not None:
        return f"00000000-0000-0000-0000-{seed:012d}"
    return str(uuid.uuid4())

# Output file
output_path = os.path.join(os.path.dirname(__file__), "nanopilot_h7.kicad_sch")

# Symbol library references (KiCad standard library)
LIB = {
    "GND": "power:GND",
    "VDD": "power:VDD",
    "VCC": "power:VCC",
    "PWR_FLAG": "power:PWR_FLAG",
    "R": "Device:R",
    "C": "Device:C",
    "C_POL": "Device:CP",
    "L": "Device:L",
    "D": "Device:D",
    "D_SCHOTTKY": "Device:D_Schottky",
    "D_TVS": "Device:D_TVS",
    "Q_PMOS": "Device:Q_PMOS_GSD",
    "Q_NMOS": "Device:Q_NMOS_GSD",
    "LED": "Device:LED",
    "FUSE": "Device:Fuse",
    "CONN_2P": "Connector:Conn_01x02",
    "CONN_4P": "Connector:Conn_01x04",
    "CONN_6P": "Connector:Conn_01x06",
    "CONN_8P": "Connector:Conn_01x08",
    "SW_PUSH": "Switch:SW_Push",
    "CRYSTAL": "Device:Crystal",
    "FERRITE": "Device:FerriteBead",
    "TEST": "Connector:TestPoint",
    "MCU": "MCU_ST_STM32:STM32H743VIHx",
    "BUCK": "Regulator_Switching:TPS5450DDAR",
    "LDO_AMS": "Regulator_Linear:AMS1117-3.3",
    "LDO_TPS": "Regulator_Linear:TPS7A2033PDBVR",
    "IMU": "Sensor_Motion:ICM-42688-P",
    "BARO": "Sensor_Pressure:BMP390",
    "MAG": "Sensor_Magnetic:IST8310",
    "USB_C": "Connector:USB_C_Receptacle_USB2.0",
    "SD_SOCKET": "Connector:TF-01A",
    "INA180": "Amplifier_Current:INA180A2",
    "JUMPER": "Jumper:Jumper_2_Open",
}

# =============================================================================
# SCHEMATIC GENERATION
# =============================================================================

def gen_header():
    """Generate the file header."""
    return f"""(kicad_sch (version 20230121) (generator "NanoPilot_H7_Generator")
  (paper "A3")
  (title_block
    (title "NanoPilot H7 Flight Controller")
    (date "2024-01")
    (rev "v1.0")
    (company "Open Source")
    (comment 1 "STM32H743VI + Dual ICM-42688 + BMP390 + IST8310")
    (comment 2 "30.5x30.5mm 4-Layer")
  )
  (lib_symbols
"""

def gen_symbol_defs():
    """Generate library symbol definitions for power symbols."""
    syms = []
    # GND symbol
    syms.append('''    (symbol "power:GND" (power) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "#PWR" (at 0 5.08 0) (hide yes))
      (property "Value" "GND" (at 0 -5.08 0))
      (property "Footprint" "" (at 0 0 0) (hide yes))
      (property "Datasheet" "" (at 0 0 0) (hide yes))
      (symbol "GND_0"
        (polyline (pts (xy 0 0) (xy 1.27 0) (xy 0 -1.27) (xy -1.27 0) (xy 0 0)))
      )
      (symbol "GND_1" (rectangle (start -1.27 -2.54) (end 1.27 -2.54)))
      (pin power_in line (at 0 2.54 270) (length 2.54) (name "GND" (effects (font (size 1.27 1.27)))))
    )''')
    # +3V3 symbol
    syms.append('''    (symbol "power:VDD" (power) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "#PWR" (at 0 5.08 0) (hide yes))
      (property "Value" "+3V3" (at 0 -5.08 0))
      (symbol "VDD_0"
        (polyline (pts (xy 0 0) (xy 0 -2.54) (xy 0 -2.54)))
      )
      (symbol "VDD_1" (rectangle (start -1.27 -1.27) (end 1.27 -2.54)))
      (pin power_out line (at 0 2.54 90) (length 2.54) (name "+3V3" (effects (font (size 1.27 1.27)))))
    )''')
    # +5V symbol
    syms.append('''    (symbol "power:+5V" (power) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "#PWR" (at 0 5.08 0) (hide yes))
      (property "Value" "+5V" (at 0 -5.08 0))
      (symbol "+5V_0"
        (polyline (pts (xy 0 0) (xy 0 -2.54) (xy 0 -2.54)))
      )
      (symbol "+5V_1"
        (rectangle (start -1.27 -1.27) (end 1.27 -2.54))
      )
      (pin power_out line (at 0 2.54 90) (length 2.54) (name "+5V" (effects (font (size 1.27 1.27)))))
    )''')
    # VBAT symbol
    syms.append('''    (symbol "power:VBAT" (power) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "#PWR" (at 0 5.08 0) (hide yes))
      (property "Value" "VBAT" (at 0 -5.08 0))
      (symbol "VBAT_0"
        (polyline (pts (xy 0 0) (xy 0 -2.54) (xy 0 -2.54)))
      )
      (symbol "VBAT_1"
        (rectangle (start -1.27 -1.27) (end 1.27 -2.54))
      )
      (pin power_out line (at 0 2.54 90) (length 2.54) (name "VBAT" (effects (font (size 1.27 1.27)))))
    )''')
    return '\n'.join(syms) + '\n'

def gen_symbol_instance(lib_id, ref, value, x, y, orientation=0, unit=1, footprint="", bom=True, props=None):
    """Generate a symbol instance."""
    lines = [f'    (symbol (lib_id "{lib_id}") (at {x} {y} {orientation}) (unit {unit})']
    lines.append(f'      (in_bom {"yes" if bom else "no"}) (on_board yes)')
    lines.append(f'      (uuid "{kicad_uuid()}")')

    # Properties
    properties = {
        "Reference": ref,
        "Value": value,
        "Footprint": footprint,
        "Datasheet": "",
    }
    if props:
        properties.update(props)

    for i, (k, v) in enumerate(properties.items()):
        hide = "hide" if k in ["Footprint", "Datasheet"] else ""
        px = x
        if k == "Reference":
            py = y + 100
        elif k == "Value":
            py = y - 100
        elif k == "Footprint":
            py = y + 200
        else:
            py = y

        if hide:
            lines.append(f'      (property "{k}" "{v}" (at {px} {py} 0) (effects (font (size 1.27 1.27)) hide))')
        else:
            lines.append(f'      (property "{k}" "{v}" (at {px} {py} 0) (effects (font (size 1.27 1.27))))')

    lines.append('    )')
    return '\n'.join(lines)

def gen_wire(x1, y1, x2, y2):
    """Generate a wire."""
    return f'    (wire (pts (xy {x1} {y1}) (xy {x2} {y2})) (uuid "{kicad_uuid()}"))'

def gen_label(text, x, y, orientation=0, style="input"):
    """Generate a net label."""
    return f'    (label "{text}" (at {x} {y} {orientation}) (effects (font (size 1.27 1.27))) (uuid "{kicad_uuid()}"))'

def gen_global_label(text, x, y, orientation=0):
    """Generate a global label."""
    return f'    (global_label "{text}" (shape input) (at {x} {y} {orientation}) (effects (font (size 1.27 1.27))) (uuid "{kicad_uuid()}"))'

def gen_junction(x, y):
    """Generate a junction dot."""
    return f'    (junction (at {x} {y}) (uuid "{kicad_uuid()}"))'

def gen_no_connect(x, y):
    """Generate a no-connect marker."""
    return f'    (no_connect (at {x} {y}) (uuid "{kicad_uuid()}"))'

def gen_text(text, x, y, size=2.54):
    """Generate a text note."""
    return f'    (text "{text}" (at {x} {y} 0) (effects (font (size {size} {size}))) (uuid "{kicad_uuid()}"))'

def gen_sheet_start(title, page_number):
    """Start a hierarchical sheet."""
    return f'''
  (symbol_instances
    (path "/{page_number:08d}-0000-0000-0000-0000{page_number:012d}"
      (reference "#PWR?") (unit 1) (value "Power") (footprint "")
    )
  )
  (sheet (at 10 10) (size 1000 700) (uuid "{kicad_uuid()}")
    (property "Sheet name" "{title}")'''

def gen_sheet_end():
    """End a hierarchical sheet."""
    return '  )\n'

# =============================================================================
# MAIN SCHEMATIC GENERATION
# =============================================================================

def generate_full_schematic():
    """Generate the complete .kicad_sch file."""

    lines = [gen_header()]
    lines.append(gen_symbol_defs())
    lines.append('  )\n')  # end lib_symbols

    # Global net labels for inter-sheet connections
    global_labels = [
        ("VBAT", 100, 100),
        ("+5V", 100, 200),
        ("+3V3_D", 100, 300),
        ("+3V3_A", 100, 400),
        ("SPI1_SCK", 100, 500),
        ("SPI1_MISO", 100, 600),
        ("SPI1_MOSI", 100, 700),
        ("SPI1_CS1", 100, 800),
        ("SPI1_INT1", 100, 900),
        ("SPI1_INT2", 100, 1000),
        ("SPI4_SCK", 200, 500),
        ("SPI4_MISO", 200, 600),
        ("SPI4_MOSI", 200, 700),
        ("SPI4_CS2", 200, 800),
        ("SPI4_INT1", 200, 900),
        ("SPI4_INT2", 200, 1000),
        ("I2C1_SCL", 300, 500),
        ("I2C1_SDA", 300, 600),
    ]

    # =========================================================================
    # SHEET 1: POWER
    # =========================================================================
    lines.append(gen_sheet_start("1 - Power Supply", 1))

    # VBAT input connector (2-pin for power module cable)
    lines.append(gen_text("=== POWER SUPPLY ===", 200, 650, 3.0))
    lines.append(gen_symbol_instance(LIB["CONN_2P"], "J1", "VBAT_IN", 200, 500, 0, 1, "Connector_JST_GH:GH1.25-2P"))

    # Anti-reverse PMOS SI2301
    lines.append(gen_symbol_instance(LIB["Q_PMOS"], "Q1", "SI2301", 350, 500, 0, 1, "Package_TO_SOT_SMD:SOT-23"))

    # TVS diode SMAJ33A
    lines.append(gen_symbol_instance(LIB["D_TVS"], "D1", "SMAJ33A", 450, 500, 0, 1, "Diode_SMD:D_SMA"))

    # Input capacitor 100uF/50V
    lines.append(gen_symbol_instance(LIB["C_POL"], "C1", "100uF/50V", 500, 500, 0, 1, "Capacitor_SMD:C_1210"))

    # TPS5450 buck converter
    lines.append(gen_symbol_instance(LIB["BUCK"], "U1", "TPS5450DDAR", 600, 500, 0, 1, "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"))

    # Buck output components
    lines.append(gen_symbol_instance(LIB["L"], "L1", "22uH", 700, 550, 0, 1, "Inductor_SMD:L_7.3x7.3mm"))
    lines.append(gen_symbol_instance(LIB["C"], "C2", "22uF/10V", 700, 450, 0, 1, "Capacitor_SMD:C_1210"))
    lines.append(gen_symbol_instance(LIB["D_SCHOTTKY"], "D2", "SS34", 650, 400, 0, 1, "Diode_SMD:D_SMA"))

    # +5.3V rail
    lines.append(gen_text("+5.3V Rail", 750, 650, 2.0))
    lines.append(gen_symbol_instance(LIB["VCC"], "VCC_5V3", "+5.3V", 800, 500, 0, 1, "", False))

    # AMS1117-3.3 for digital
    lines.append(gen_text("=== DIGITAL 3.3V ===", 200, 350, 2.0))
    lines.append(gen_symbol_instance(LIB["LDO_AMS"], "U2", "AMS1117-3.3", 400, 300, 0, 1, "Package_TO_SOT_SMD:SOT-223-3_TabPin3"))
    lines.append(gen_symbol_instance(LIB["C"], "C3", "10uF", 300, 300, 0, 1, "Capacitor_SMD:C_0805"))
    lines.append(gen_symbol_instance(LIB["C"], "C4", "22uF", 500, 300, 0, 1, "Capacitor_SMD:C_0805"))

    # TPS7A20-3.3 for analog
    lines.append(gen_text("=== ANALOG 3.3V (low noise) ===", 200, 100, 2.0))
    lines.append(gen_symbol_instance(LIB["LDO_TPS"], "U3", "TPS7A2033PDBVR", 400, 50, 0, 1, "Package_TO_SOT_SMD:SOT-23-5"))
    lines.append(gen_symbol_instance(LIB["C"], "C5", "1uF", 300, 50, 0, 1, "Capacitor_SMD:C_0603"))
    lines.append(gen_symbol_instance(LIB["C"], "C6", "2.2uF", 500, 50, 0, 1, "Capacitor_SMD:C_0603"))

    # USB power OR-ing
    lines.append(gen_text("=== USB POWER ===", 600, 250, 2.0))
    lines.append(gen_symbol_instance(LIB["D_SCHOTTKY"], "D3", "MBR0520", 700, 200, 0, 1, "Diode_SMD:D_SOD-323"))
    lines.append(gen_symbol_instance(LIB["FUSE"], "F1", "500mA", 800, 200, 0, 1, "Fuse:Fuse_0603"))

    # GND / PWR references
    for i in range(1, 10):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 2: MCU
    # =========================================================================
    lines.append(gen_sheet_start("2 - MCU (STM32H743VIH6)", 2))

    lines.append(gen_text("=== MCU ===", 400, 900, 3.0))
    # STM32H743VIH6 in LQFP-100
    lines.append(gen_symbol_instance(LIB["MCU"], "U4", "STM32H743VIH6", 400, 600, 0, 1, "Package_QFP:LQFP-100_14x14mm_P0.5mm"))

    # Crystal 24MHz
    lines.append(gen_text("=== HSE 24MHz ===", 600, 900, 2.0))
    lines.append(gen_symbol_instance(LIB["CRYSTAL"], "X1", "24MHz", 700, 800, 0, 1, "Crystal:Crystal_SMD_3225-4Pin"))
    lines.append(gen_symbol_instance(LIB["C"], "C7", "22pF", 650, 750, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C8", "22pF", 750, 750, 0, 1, "Capacitor_SMD:C_0402"))

    # Decoupling capacitors (8× 100nF for VDD pins)
    lines.append(gen_text("=== Decoupling Caps ===", 100, 400, 2.0))
    for i, (cx, cy) in enumerate([(100,350),(200,350),(300,350),(400,350),(500,350),(600,350),(700,350),(100,280)]):
        lines.append(gen_symbol_instance(LIB["C"], f"C9{i}", "100nF", cx, cy, 0, 1, "Capacitor_SMD:C_0402"))

    # VCAP caps
    lines.append(gen_symbol_instance(LIB["C"], "C17", "2.2uF", 100, 280, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C18", "2.2uF", 300, 280, 0, 1, "Capacitor_SMD:C_0402"))

    # BOOT0/NRST
    lines.append(gen_text("=== BOOT/RESET ===", 700, 400, 2.0))
    lines.append(gen_symbol_instance(LIB["R"], "R1", "10K", 800, 350, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["SW_PUSH"], "SW1", "RESET", 800, 280, 0, 1, "Button_SMD:SW_SPST_EVQP7J"))
    lines.append(gen_symbol_instance(LIB["C"], "C19", "100nF", 900, 280, 0, 1, "Capacitor_SMD:C_0402"))

    for i in range(10, 20):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 3: IMU ×2 (ICM-42688-P)
    # =========================================================================
    lines.append(gen_sheet_start("3 - Dual IMU (ICM-42688-P)", 3))

    lines.append(gen_text("=== IMU1 (ICM-42688-P #1) - SPI1 ===", 100, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["IMU"], "U5", "ICM-42688-P #1", 300, 700, 0, 1, "Sensor_Motion:LGA-14_3x2.5mm_P0.5mm"))
    lines.append(gen_symbol_instance(LIB["C"], "C20", "100nF", 200, 700, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C21", "100nF", 250, 700, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C22", "1uF", 350, 700, 0, 1, "Capacitor_SMD:C_0402"))

    lines.append(gen_text("=== IMU2 (ICM-42688-P #2) - SPI4 (90° rotated) ===", 500, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["IMU"], "U6", "ICM-42688-P #2", 700, 700, 0, 1, "Sensor_Motion:LGA-14_3x2.5mm_P0.5mm"))
    lines.append(gen_symbol_instance(LIB["C"], "C23", "100nF", 600, 700, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C24", "100nF", 650, 700, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C25", "1uF", 750, 700, 0, 1, "Capacitor_SMD:C_0402"))

    for i in range(20, 25):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 4: BARO + MAG
    # =========================================================================
    lines.append(gen_sheet_start("4 - Barometer + Magnetometer", 4))

    lines.append(gen_text("=== BMP390 Barometer (I2C1) ===", 100, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["BARO"], "U7", "BMP390", 300, 700, 0, 1, "Sensor_Pressure:LGA-10_2x2mm_P0.4mm"))
    lines.append(gen_symbol_instance(LIB["C"], "C26", "100nF", 200, 700, 0, 1, "Capacitor_SMD:C_0402"))

    lines.append(gen_text("=== IST8310 Magnetometer (I2C1) ===", 500, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["MAG"], "U8", "IST8310", 700, 700, 0, 1, "Sensor_Magnetic:LGA-16_3x3mm_P0.5mm"))
    lines.append(gen_symbol_instance(LIB["C"], "C27", "100nF", 600, 700, 0, 1, "Capacitor_SMD:C_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C28", "4.7uF", 800, 700, 0, 1, "Capacitor_SMD:C_0603"))

    # I2C pull-ups
    lines.append(gen_symbol_instance(LIB["R"], "R2", "2.2K", 300, 600, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["R"], "R3", "2.2K", 700, 600, 0, 1, "Resistor_SMD:R_0402"))

    for i in range(25, 30):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 5: SD CARD
    # =========================================================================
    lines.append(gen_sheet_start("5 - microSD Card", 5))

    lines.append(gen_text("=== TF-01A microSD Socket (SDIO 4-bit) ===", 100, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["SD_SOCKET"], "J2", "TF-01A", 400, 700, 0, 1, "Connector:TF-SMD_TF-01A"))

    # Pull-up resistors for SDIO
    for i, name in enumerate(["D0","D1","D2","D3","CMD"]):
        lines.append(gen_symbol_instance(LIB["R"], f"R{4+i}", "47K", 200 + i*100, 600, 0, 1, "Resistor_SMD:R_0402"))

    lines.append(gen_symbol_instance(LIB["C"], "C29", "100nF", 400, 550, 0, 1, "Capacitor_SMD:C_0402"))

    for i in range(30, 33):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 6: INTERFACES (USB-C, UARTs, PWM, CAN, SWD)
    # =========================================================================
    lines.append(gen_sheet_start("6 - Interfaces", 6))

    lines.append(gen_text("=== USB-C ===", 100, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["USB_C"], "J3", "USB-C", 300, 750, 0, 1, "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"))
    lines.append(gen_symbol_instance(LIB["D"], "D4", "USBLC6-2", 400, 750, 0, 1, "Package_TO_SOT_SMD:SOT-23-6"))
    lines.append(gen_symbol_instance(LIB["R"], "R9", "5.1K", 200, 800, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["R"], "R10", "5.1K", 200, 700, 0, 1, "Resistor_SMD:R_0402"))

    # GPS connector (UART7 + I2C3)
    lines.append(gen_text("=== GPS+MAG (GH1.25-6P) ===", 500, 900, 2.5))
    lines.append(gen_symbol_instance(LIB["CONN_6P"], "J4", "GPS+MAG", 700, 750, 0, 1, "Connector_JST_GH:GH1.25-6P"))

    # Telem1 (UART4)
    lines.append(gen_text("=== Telem1 (GH1.25-4P) ===", 100, 600, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J5", "Telem1", 300, 500, 0, 1, "Connector_JST_GH:GH1.25-4P"))

    # Telem2 (UART8)
    lines.append(gen_text("=== Telem2 (GH1.25-4P) ===", 500, 600, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J6", "Telem2", 700, 500, 0, 1, "Connector_JST_GH:GH1.25-4P"))

    # PWM OUT (8-channel)
    lines.append(gen_text("=== PWM OUT (GH1.25-8P) ===", 100, 350, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_8P"], "J7", "PWM_OUT", 300, 250, 0, 1, "Connector_JST_GH:GH1.25-8P"))

    # CAN
    lines.append(gen_text("=== CAN (GH1.25-4P) ===", 500, 350, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J8", "CAN", 700, 250, 0, 1, "Connector_JST_GH:GH1.25-4P"))

    # RC IN
    lines.append(gen_text("=== RC IN (GH1.25-4P) ===", 100, 100, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J9", "RC_IN", 300, 50, 0, 1, "Connector_JST_GH:GH1.25-4P"))

    # SWD
    lines.append(gen_text("=== SWD DEBUG (GH1.25-4P) ===", 500, 100, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J10", "SWD", 700, 50, 0, 1, "Connector_JST_GH:GH1.25-4P"))

    for i in range(33, 42):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # =========================================================================
    # SHEET 7: AUXILIARY (LEDs, Buzzer, Safety, ADC)
    # =========================================================================
    lines.append(gen_sheet_start("7 - Auxiliary", 7))

    # LEDs
    lines.append(gen_text("=== LEDs ===", 100, 900, 2.5))
    colors = [("LED_PWR", "Green", "PG6"), ("LED_ACT", "Blue", "PC6"), ("LED_ERR", "Red", "PC4")]
    for i, (ref, color, pin) in enumerate(colors):
        lines.append(gen_symbol_instance(LIB["LED"], f"D{5+i}", color, 200 + i*200, 750, 0, 1, "LED_SMD:LED_0603"))
        lines.append(gen_symbol_instance(LIB["R"], f"R{11+i}", "330R", 200 + i*200, 680, 0, 1, "Resistor_SMD:R_0402"))

    # Buzzer
    lines.append(gen_text("=== Buzzer ===", 100, 600, 2.0))
    lines.append(gen_symbol_instance(LIB["Q_NMOS"], "Q2", "2N7002", 200, 500, 0, 1, "Package_TO_SOT_SMD:SOT-23"))
    lines.append(gen_symbol_instance(LIB["R"], "R14", "1K", 100, 500, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["D"], "D8", "1N4148WS", 200, 420, 0, 1, "Diode_SMD:D_SOD-323"))
    lines.append(gen_symbol_instance(LIB["CONN_2P"], "J11", "BUZZER", 300, 500, 0, 1, "Connector_JST_GH:GH1.25-2P"))

    # Safety Switch
    lines.append(gen_text("=== Safety Switch ===", 500, 600, 2.0))
    lines.append(gen_symbol_instance(LIB["SW_PUSH"], "SW2", "SAFETY", 600, 500, 0, 1, "Button_SMD:SW_SPST_EVQP7J"))
    lines.append(gen_symbol_instance(LIB["R"], "R15", "10K", 700, 500, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["LED"], "D9", "SAFETY_LED", 800, 500, 0, 1, "LED_SMD:LED_0603"))

    # ADC input
    lines.append(gen_text("=== ADC (V_SENSE / I_SENSE / RSSI) ===", 100, 300, 2.0))
    lines.append(gen_symbol_instance(LIB["CONN_4P"], "J12", "ADC_IN", 300, 200, 0, 1, "Connector_JST_GH:GH1.25-4P"))
    lines.append(gen_symbol_instance(LIB["R"], "R16", "100K", 200, 250, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["R"], "R17", "10K", 200, 200, 0, 1, "Resistor_SMD:R_0402"))
    lines.append(gen_symbol_instance(LIB["C"], "C30", "100nF", 250, 200, 0, 1, "Capacitor_SMD:C_0402"))

    # INA180 current sense
    lines.append(gen_text("=== Current Sense ===", 500, 300, 2.0))
    lines.append(gen_symbol_instance(LIB["INA180"], "U9", "INA180A2", 700, 200, 0, 1, "Amplifier_Current:SOT-23-5"))

    for i in range(42, 50):
        lines.append(gen_symbol_instance(LIB["GND"], f"GND{i}", "GND", 100 + i*50, 10, 0, 1, "", False))

    lines.append(gen_sheet_end())

    # Close root sheet
    lines.append(''')
  (sheet_instances
    (path "/" (page "1"))
  )
)''')

    return '\n'.join(lines)


# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    content = generate_full_schematic()
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write(content)
    print(f"Generated: {output_path}")
    print(f"File size: {len(content)} bytes")
    print()
    print("NOTE: This is a structural schematic. Open in KiCad 7+,")
    print("run 'Update PCB from Schematic', then complete routing.")

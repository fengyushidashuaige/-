#!/usr/bin/env python3
"""
NanoPilot H7 — KiCad PCB Generator
Generates .kicad_pcb with board outline, stackup, and component placements.
KiCad 7.0+ format.
"""

import os

output_path = os.path.join(os.path.dirname(__file__), "nanopilot_h7.kicad_pcb")

# Board dimensions
BOARD_W = 30.5  # mm
BOARD_H = 30.5  # mm
HOLE_DIA = 3.2  # M3 mounting holes
HOLE_OFFSET = 2.0  # from edge to hole center

def fmt_xy(x, y):
    """Format to KiCad's mm representation."""
    return f'(at {x:.3f} {y:.3f})'

def gen_pcb():
    lines = []
    lines.append('(kicad_pcb (version 20230121) (generator "NanoPilot_H7_Gen")')
    lines.append('')

    # =========================================================================
    # GENERAL SETTINGS
    # =========================================================================
    lines.append('  (general')
    lines.append('    (thickness 1.6)')
    lines.append('  )')
    lines.append('')

    # =========================================================================
    # 4-LAYER STACKUP
    # =========================================================================
    lines.append('  (setup')
    lines.append('    (stackup')
    lines.append('      (layer "F.Cu" (type "signal") (thickness 0.035))')
    lines.append('      (layer "In1.Cu" (type "mixed") (thickness 0.035) (material "GND"))')
    lines.append('      (layer "In2.Cu" (type "mixed") (thickness 0.035) (material "PWR"))')
    lines.append('      (layer "B.Cu" (type "signal") (thickness 0.035))')
    lines.append('      (layer "F.Mask" (type "solder mask") (thickness 0.01))')
    lines.append('      (layer "B.Mask" (type "solder mask") (thickness 0.01))')
    lines.append('      (layer "F.Paste" (type "solder paste"))')
    lines.append('      (layer "B.Paste" (type "solder paste"))')
    lines.append('      (layer "F.SilkS" (type "silk screen"))')
    lines.append('      (layer "B.SilkS" (type "silk screen"))')
    lines.append('      (layer "Edge.Cuts" (type "board edge"))')
    lines.append('      (layer "Margin" (type "board edge"))')
    lines.append('      (layer "F.CrtYd" (type "courtyard"))')
    lines.append('      (layer "B.CrtYd" (type "courtyard"))')
    lines.append('      (layer "F.Fab" (type "fabrication"))')
    lines.append('      (layer "B.Fab" (type "fabrication"))')
    lines.append('      (copper_finish "HASL")')
    lines.append('      (dielectric_constraints no)')
    lines.append('    )')
    lines.append('  )')
    lines.append('')

    # =========================================================================
    # BOARD OUTLINE
    # =========================================================================
    half_w = BOARD_W / 2
    half_h = BOARD_H / 2

    lines.append('  (gr_line (start {:>8.3f} {:>8.3f}) (end {:>8.3f} {:>8.3f}) (layer "Edge.Cuts") (width 0.1) (tstamp 00000000-0000-0000-0000-000000000001))'.format(-half_w, -half_h,  half_w, -half_h))
    lines.append('  (gr_line (start {:>8.3f} {:>8.3f}) (end {:>8.3f} {:>8.3f}) (layer "Edge.Cuts") (width 0.1) (tstamp 00000000-0000-0000-0000-000000000002))'.format( half_w, -half_h,  half_w,  half_h))
    lines.append('  (gr_line (start {:>8.3f} {:>8.3f}) (end {:>8.3f} {:>8.3f}) (layer "Edge.Cuts") (width 0.1) (tstamp 00000000-0000-0000-0000-000000000003))'.format( half_w,  half_h, -half_w,  half_h))
    lines.append('  (gr_line (start {:>8.3f} {:>8.3f}) (end {:>8.3f} {:>8.3f}) (layer "Edge.Cuts") (width 0.1) (tstamp 00000000-0000-0000-0000-000000000004))'.format(-half_w,  half_h, -half_w, -half_h))
    lines.append('')

    # =========================================================================
    # MOUNTING HOLES (M3, 4 corners)
    # =========================================================================
    hole_positions = [
        (-half_w + HOLE_OFFSET, -half_h + HOLE_OFFSET),
        ( half_w - HOLE_OFFSET, -half_h + HOLE_OFFSET),
        ( half_w - HOLE_OFFSET,  half_h - HOLE_OFFSET),
        (-half_w + HOLE_OFFSET,  half_h - HOLE_OFFSET),
    ]
    for i, (hx, hy) in enumerate(hole_positions):
        lines.append(f'  (footprint "MountingHole:MountingHole_3.2mm_M3"')
        lines.append(f'    (layer "F.Cu") (tstamp 00000000-0000-0000-0000-{100000000010+i:012d})')
        lines.append(f'    {fmt_xy(hx, hy)}')
        lines.append(f'    (property "Reference" "H{i+1}")')
        lines.append(f'    (property "Value" "M3_Hole")')
        lines.append(f'  )')
    lines.append('')

    # =========================================================================
    # COMPONENT PLACEMENTS
    # =========================================================================
    # Each component: (ref, footprint, x, y, rotation, layer, value)

    components = [
        # --- MCU ---
        ("U4", "Package_QFP:LQFP-100_14x14mm_P0.5mm", 0, 5.5, 0, "F.Cu", "STM32H743VIH6"),

        # --- IMU1 (center, flat) ---
        ("U5", "Sensor_Motion:LGA-14_3x2.5mm_P0.5mm", 0, 0, 0, "F.Cu", "ICM-42688-P #1"),

        # --- IMU2 (90° rotated, placed orthogonal to IMU1) ---
        ("U6", "Sensor_Motion:LGA-14_3x2.5mm_P0.5mm", 8, 0, 90, "F.Cu", "ICM-42688-P #2"),

        # --- Barometer (away from heat sources) ---
        ("U7", "Sensor_Pressure:LGA-10_2x2mm_P0.4mm", -8, 8, 0, "F.Cu", "BMP390"),

        # --- Magnetometer (board edge, away from high current) ---
        ("U8", "Sensor_Magnetic:LGA-16_3x3mm_P0.5mm", -10, -10, 0, "F.Cu", "IST8310"),

        # --- Power: Buck converter (near VBAT input) ---
        ("U1", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", -8, -3, 0, "F.Cu", "TPS5450DDAR"),
        ("L1", "Inductor_SMD:L_7.3x7.3mm", -10, 0, 0, "F.Cu", "22uH"),

        # --- LDOs ---
        ("U2", "Package_TO_SOT_SMD:SOT-223-3_TabPin3", -5, -6, 0, "F.Cu", "AMS1117-3.3"),
        ("U3", "Package_TO_SOT_SMD:SOT-23-5", -10, 5, 0, "F.Cu", "TPS7A2033PDBVR"),

        # --- USB-C ---
        ("J3", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", -12.25, -12.25, 0, "F.Cu", "USB-C"),

        # --- SD Card ---
        ("J2", "Connector:TF-SMD_TF-01A", 10, -10, 0, "F.Cu", "TF-01A"),

        # --- Crystal ---
        ("X1", "Crystal:Crystal_SMD_3225-4Pin", 5, 10, 0, "F.Cu", "24MHz"),

        # --- Connectors (board edges) ---
        ("J4", "Connector_JST_GH:GH1.25-6P", 13.25, 8, 90, "F.Cu", "GPS+MAG"),
        ("J5", "Connector_JST_GH:GH1.25-4P", -13.25, 5, 270, "F.Cu", "Telem1"),
        ("J6", "Connector_JST_GH:GH1.25-4P", -13.25, 0, 270, "F.Cu", "Telem2"),
        ("J7", "Connector_JST_GH:GH1.25-8P", 13.25, -5, 90, "F.Cu", "PWM_OUT"),
        ("J8", "Connector_JST_GH:GH1.25-4P", -13.25, -8, 270, "F.Cu", "CAN"),
        ("J9", "Connector_JST_GH:GH1.25-4P", -13.25, 10, 270, "F.Cu", "RC_IN"),
        ("J10", "Connector_JST_GH:GH1.25-4P", 0, -13.25, 0, "F.Cu", "SWD"),
        ("J11", "Connector_JST_GH:GH1.25-2P", 5, 13.25, 180, "F.Cu", "BUZZER"),
        ("J12", "Connector_JST_GH:GH1.25-4P", 8, 13.25, 180, "F.Cu", "ADC_IN"),
        ("J1", "Connector_JST_GH:GH1.25-2P", 10, 13.25, 180, "F.Cu", "VBAT_IN"),

        # --- Power MOSFETs ---
        ("Q1", "Package_TO_SOT_SMD:SOT-23", -6, -1, 0, "F.Cu", "SI2301 (PMOS)"),
        ("Q2", "Package_TO_SOT_SMD:SOT-23", 3, 11, 0, "F.Cu", "2N7002 (NMOS)"),

        # --- Diodes ---
        ("D1", "Diode_SMD:D_SMA", -8, -2, 0, "F.Cu", "SMAJ33A (TVS)"),
        ("D2", "Diode_SMD:D_SMA", -9, 1, 0, "F.Cu", "SS34 (Schottky)"),
        ("D3", "Diode_SMD:D_SOD-323", -7, -4.5, 0, "F.Cu", "MBR0520"),
        ("D4", "Package_TO_SOT_SMD:SOT-23-6", -11, -11, 0, "F.Cu", "USBLC6-2 (ESD)"),
        ("D8", "Diode_SMD:D_SOD-323", 2, 11, 0, "F.Cu", "1N4148WS"),

        # --- Power Inductor ---
        ("L1", "Inductor_SMD:L_7.3x7.3mm", -10, 0, 0, "F.Cu", "22uH"),

        # --- LEDs (board edges for visibility) ---
        ("D5", "LED_SMD:LED_0603", -12, 12, 0, "F.Cu", "Green (PWR)"),
        ("D6", "LED_SMD:LED_0603", -10, 12, 0, "F.Cu", "Blue (ACT)"),
        ("D7", "LED_SMD:LED_0603", -8, 12, 0, "F.Cu", "Red (ERR)"),
        ("D9", "LED_SMD:LED_0603", 8, 12, 0, "F.Cu", "Safety LED"),

        # --- Switches ---
        ("SW1", "Button_SMD:SW_SPST_EVQP7J", 8, 11, 0, "F.Cu", "RESET"),
        ("SW2", "Button_SMD:SW_SPST_EVQP7J", 10, 11, 0, "F.Cu", "SAFETY"),

        # --- Fuse ---
        ("F1", "Fuse:Fuse_0603", -10, -11, 0, "F.Cu", "500mA"),
    ]

    for ref, fp, x, y, rot, layer, value in components:
        lines.append(f'  (footprint "{fp}"')
        lines.append(f'    (layer "{layer}")')
        lines.append(f'    (tstamp 00000000-0000-0000-0000-{abs(hash(ref)) % 10**12:012d})')
        lines.append(f'    {fmt_xy(x, y)}')
        lines.append(f'    (property "Reference" "{ref}" (at 0 2 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))')
        lines.append(f'    (property "Value" "{value}" (at 0 -2 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))')
        lines.append(f'  )')

    lines.append('')
    lines.append('  (gr_text "NanoPilot H7 v1.0" (at 0 13.25 0) (layer "F.SilkS") (effects (font (size 1.5 1.5) (thickness 0.2))))')
    lines.append('  (gr_text "STM32H743 + ICM-42688x2" (at 0 -13.25 0) (layer "B.SilkS") (effects (font (size 1.2 1.2) (thickness 0.15))))')
    lines.append('')

    # =========================================================================
    # KEEPOUT ZONES (under IMU, Baro, Mag)
    # =========================================================================
    # No copper under magnetometer
    lines.append('  (zone')
    lines.append('    (net 0)')
    lines.append('    (layer "B.Cu")')
    lines.append('    (name "MAG_KEEPOUT")')
    lines.append('    (hatch edge 0.5)')
    lines.append('    (priority 1)')
    lines.append('    (connect_pads no (clearance 0.3))')
    lines.append('    (min_thickness 0.25)')
    lines.append('    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))')
    lines.append('    (polygon')
    lines.append('      (pts')
    lines.append('        (xy -12 -12)')
    lines.append('        (xy -7 -12)')
    lines.append('        (xy -7 -7)')
    lines.append('        (xy -12 -7)')
    lines.append('      )')
    lines.append('    )')
    lines.append('  )')
    lines.append('')

    # Thermal isolation slot near Barometer
    lines.append('  (gr_arc (start -6 7) (mid -8.828 5.172) (end -10 6) (layer "Edge.Cuts") (width 0.8) (tstamp 00000000-0000-0000-0000-000000000100))')
    lines.append('')

    # =========================================================================
    # DESIGN RULES
    # =========================================================================
    lines.append('  (setup')
    lines.append('    (pad_to_mask_clearance 0.05)')
    lines.append('    (solder_mask_min_width 0.1)')
    lines.append('    (allow_soldermask_bridges_in_footprints no)')
    lines.append('    (pcbplotparams')
    lines.append('      (layerselection 0x00010fc_ffffffff)')
    lines.append('      (plot_on_all_layers_selection 0x0000000_00000000)')
    lines.append('      (disableapertmacros no)')
    lines.append('      (usegerberextensions yes)')
    lines.append('      (usegerberattributes yes)')
    lines.append('      (usegerberadvancedattributes yes)')
    lines.append('      (creategerberjobfile yes)')
    lines.append('      (dashed_line_dash_ratio 12)')
    lines.append('      (dashed_line_gap_ratio 3)')
    lines.append('      (svgprecision 6)')
    lines.append('      (plotframeref no)')
    lines.append('      (viasonmask no)')
    lines.append('      (mode 1)')
    lines.append('      (useauxorigin no)')
    lines.append('      (hpglpennumber 1)')
    lines.append('      (hpglpenspeed 20)')
    lines.append('      (hpglpendiameter 15)')
    lines.append('      (pdf_front_fp_property_popups yes)')
    lines.append('      (pdf_back_fp_property_popups yes)')
    lines.append('      (dxf_polygon_mode yes)')
    lines.append('      (dxf_display_units mm)')
    lines.append('      (dxf_display_page_border no)')
    lines.append('      (dxf_use_both_text_attributes yes)')
    lines.append('      (ps_negative no)')
    lines.append('      (ps_a4_output yes)')
    lines.append('      (ps_color_theme "default")')
    lines.append('      (gerber_precision 4.6)')
    lines.append('      (exclude_edge_layer yes)')
    lines.append('      (line_width 0.1)')
    lines.append('      (subtract_mask_from_silk no)')
    lines.append('      (outputformat 1)')
    lines.append('      (mirror no)')
    lines.append('      (drillshape 1)')
    lines.append('      (scaleselection 1)')
    lines.append('      (outputdirectory "gerber/")')
    lines.append('    )')
    lines.append('  )')
    lines.append('')

    # =========================================================================
    # NET CLASSES
    # =========================================================================
    lines.append('  (net_class "Default"')
    lines.append('    (clearance 0.2)')
    lines.append('    (track_width 0.15)')
    lines.append('    (via_dia 0.6)')
    lines.append('    (via_drill 0.3)')
    lines.append('    (uvia_dia 0.3)')
    lines.append('    (uvia_drill 0.1)')
    lines.append('  )')
    lines.append('')
    lines.append('  (net_class "Power"')
    lines.append('    (clearance 0.3)')
    lines.append('    (track_width 0.5)')
    lines.append('    (via_dia 0.8)')
    lines.append('    (via_drill 0.4)')
    lines.append('    (nets "VBAT" "+5V" "+3V3_D" "+3V3_A")')
    lines.append('  )')
    lines.append('')
    lines.append('  (net_class "USB"')
    lines.append('    (clearance 0.15)')
    lines.append('    (track_width 0.25)')
    lines.append('    (via_dia 0.6)')
    lines.append('    (via_drill 0.3)')
    lines.append('    (diff_pair_width 0.25)')
    lines.append('    (diff_pair_gap 0.15)')
    lines.append('  )')
    lines.append('')

    # Close document
    lines.append(')')

    return '\n'.join(lines)


if __name__ == "__main__":
    content = gen_pcb()
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write(content)
    print(f"Generated: {output_path}")
    print(f"File size: {len(content)} bytes")
    print()
    print("Board: 30.5 x 30.5 mm, 4-layer (S-G-P-S)")
    print("Mounting: 4x M3 holes")
    print()
    print("Critical placements:")
    print("  IMU1: center (0, 0), flat")
    print("  IMU2: (8, 0), 90° rotated")
    print("  BMP390: (-8, 8), away from heat")
    print("  IST8310: (-10, -10), board edge, copper keepout")
    print()
    print("Open in KiCad, import netlist, and complete routing.")

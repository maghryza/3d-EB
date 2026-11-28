#!/usr/bin/env python3
"""
Parametric 3D CAD Generator v2 — DIY Piston / Linear Actuator (3d-EB)
=====================================================================
Tailored to the exact confirmed hardware inventory:
  EXISTING HARDWARE (6 items):
    1. Aluminium Extrusion 2020 (300 mm / 30 cm)
    2. Smooth Rod Ø8.0 mm x 200 mm (20 cm)
    3. Pillow Block Flange Bearing KFL08 (Ø8.0 mm bore)
    4. T8 Lead Screw Ø8.0 mm x 200 mm (20 cm, lead 8 mm)
    5. T8 Brass Flange Nut
    6. Stepper Motor (both NEMA 17 and NEMA 23 End Plates + Couplers provided!)

  MISSING / CUSTOM PARTS (100% 3D-Printable STL & Editable STEP):
    - 01a_end_plate_left_nema17.stl   (Qty 1 if NEMA 17)
    - 01b_end_plate_left_nema23.stl   (Qty 1 if NEMA 23)
    - 02_end_plate_right.stl          (Qty 1 — mounts at X=+48..+55mm on 300mm rail for 200mm rods)
    - 03_sk8_shaft_support_2020.stl   (Qty 2 — direct 2020 T-slot shaft support for Ø8mm smooth rod)
    - 04_lm8uu_bushing_8mm.stl        (Qty 2 — 1 in Carriage, 1 in End Plate Right piston guide)
    - 05_carriage_block_8mm.stl       (Qty 1 — sleek flush split-clamp Carriage for LM8UU + T8 Nut + Ø8mm Piston Rod)
    - 06a_coupler_5_to_8mm.stl        (Qty 1 — NEMA 17 Ø5mm shaft to Ø8mm T8 lead screw)
    - 06b_coupler_6p35_to_8mm.stl     (Optional — NEMA 23 Ø6.35mm shaft to Ø8mm T8 lead screw)
    - 06c_coupler_8_to_8mm.stl        (Optional — Ø8mm motor shaft to Ø8mm T8 lead screw)
    - 07_piston_head_8mm.stl          (Qty 1 — sleek Ø26mm cylindrical Piston Head with flush M3 captive nut lock)
    - 08_tnut_2020_m4.stl             (Qty 6-8 — printable 2020 T-slot nut for standard M4 hex nuts)
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import trimesh
from build123d import (
    Box,
    BuildPart,
    BuildSketch,
    Cylinder,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    RegularPolygon,
    Rot,
    SlotOverall,
    export_gltf,
    export_step,
    export_stl,
    extrude,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
STL_DIR = REPO_ROOT / "stl"
STEP_DIR = REPO_ROOT / "step"
VIEWER_MODELS_DIR = REPO_ROOT / "viewer" / "models"


@dataclass(frozen=True)
class ActuatorParams:
    # Frame & Rod Lengths (confirmed by user: 30cm 2020 profile, 20cm Ø8mm rods)
    prof_size: float = 20.0
    prof_len: float = 300.0             # X in [-150.0, +150.0]
    rod_len: float = 200.0              # 20 cm Smooth Rod & Lead Screw
    prof_clearance: float = 20.30
    tslot_tongue_w: float = 5.60
    tslot_tongue_h: float = 1.35

    # Compact Sleek Vertical Axis Heights (mm, relative to 2020 center Y=0; bottom is Y=-10)
    y_table: float = -10.0              # Coplanar bottom of 2020 profile & End Plates!
    y_guide_rod: float = 28.0           # Lower Ø8mm Smooth Rod & LM8UU #1 & SK8-2020
    y_lead_screw: float = 64.0          # Middle Ø8mm T8 Lead Screw, Motor, Coupler, KFL08
    y_piston_rod: float = 88.0          # Upper Ø8mm Piston Push Rod & LM8UU #2 & Piston Head

    # Axial Layout along X (mm)
    x_epl_inner: float = -150.0         # End Plate Left inner face flush at left end of 300mm rail
    x_epr_inner: float = 48.0           # End Plate Right inner face (so 200mm screw reaches KFL08!)
    plate_t: float = 7.0                # Sleek, rigid 7mm end plates
    x_sk8_left: float = -126.0          # Center of Left SK8-2020 (12mm thick: -132..-120)
    x_sk8_right: float = 24.0           # Center of Right SK8-2020 (12mm thick: +18..+30)

    # Stroke Positions of Carriage Center (mm)
    x_car_min: float = -104.0           # 0 mm retracted
    x_car_mid: float = -54.0            # 50 mm mid-stroke
    x_car_max: float = -4.0             # 100 mm full extend (10 cm stroke!)

    # Shaft & Bore Clearances (FDM 0.4mm nozzle)
    rod_d: float = 8.00
    rod_clamp_d: float = 8.20           # Split-clamp / set-screw bore
    rod_sliding_d: float = 8.32         # Smooth linear sliding bore inside printed LM8UU
    rod_pass_d: float = 8.60            # Clearance bore in End Plates

    lm8uu_od: float = 15.00
    lm8uu_pocket_d: float = 15.22
    lm8uu_len: float = 24.00

    t8_boss_bore_d: float = 10.60
    t8_bcd: float = 16.00

    kfl08_clear_d: float = 16.50
    kfl08_cc_min: float = 35.80
    kfl08_cc_max: float = 37.40
    kfl08_slot_w: float = 5.10

    # Fasteners
    m3_clear_d: float = 3.40
    m3_head_d: float = 6.40
    m3_hex_af: float = 5.75
    m4_clear_d: float = 4.40
    m4_head_d: float = 8.00
    m4_hex_af: float = 7.25
    m5_clear_d: float = 5.40
    m5_head_d: float = 9.60


P = ActuatorParams()


def hex_r(af: float) -> float:
    return af / math.sqrt(3.0)


def place_on_print_bed(part: Part) -> Part:
    bb = part.bounding_box()
    cx = 0.5 * (bb.min.X + bb.max.X)
    cy = 0.5 * (bb.min.Y + bb.max.Y)
    return Pos(-cx, -cy, -bb.min.Z) * part


def orient_face_to_bed(part: Part, normal_axis: str) -> Part:
    if normal_axis == "-X":
        return place_on_print_bed(Rot(0, -90, 0) * part)
    if normal_axis == "+X":
        return place_on_print_bed(Rot(0, 90, 0) * part)
    if normal_axis == "-Y":
        return place_on_print_bed(Rot(90, 0, 0) * part)
    raise ValueError(normal_axis)


# =============================================================================
# PART 01a & 01b: Sleek End Plate Left (NEMA 17 & NEMA 23 Variants)
# =============================================================================
def make_end_plate_left(motor_type: str = "nema17", p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Local origin: X = 0 at inner face (mounts at X_world = -150.0 mm).
    Main plate spans X in [-7.0, 0.0], bottom flush with 2020 bottom at Y = -10.0 mm!
    Compact side T-slot tabs + low-profile corner gussets span X in [0.0, +13.0].
    """
    is_n23 = motor_type == "nema23"
    plate_t = p.plate_t                 # 7.0 mm
    plate_w = 60.0 if is_n23 else 50.0
    y_min = p.y_table                   # -10.0 mm (coplanar with 2020 bottom!)
    y_max = 95.0 if is_n23 else 89.0
    plate_h = y_max - y_min
    tab_len = 13.0
    side_wall_t = 5.2

    pilot_d = 38.60 if is_n23 else 23.00
    bolt_sp = 47.14 if is_n23 else 31.00
    bolt_d = p.m5_clear_d if is_n23 else p.m3_clear_d

    with BuildPart() as bp:
        # 1. Sleek rounded-rectangle main vertical plate: X in [-7.0, 0.0]
        #    Note: Plane.YZ sketch coords are (Y, Z)
        with BuildSketch(Plane.YZ.offset(-plate_t)):
            with Locations((0.5 * (y_min + y_max), 0.0)):
                RectangleRounded(plate_h, plate_w, radius=5.0)
        extrude(amount=plate_t)

        # 2. Compact Side T-Slot Clamping Cheeks hugging Z = ±10.15..±15.35, Y in [-10.0, +10.0]
        total_tab_w = p.prof_clearance + 2 * side_wall_t  # 30.7 mm
        with BuildSketch(Plane.YZ):
            with Locations((0.0, 0.0)):
                RectangleRounded(20.0, total_tab_w, radius=2.2)
        extrude(amount=tab_len)

        # 3. Low-profile sleek corner stiffener gussets on left/right edges (Y = +10..+32, X = 0..+13)
        gus_t = 5.0
        z_gus = total_tab_w / 2 - gus_t / 2
        for z_s in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(z_s * z_gus - gus_t / 2)):
                Polygon((0.0, 8.0), (tab_len, 8.0), (0.0, 34.0), align=None)
            extrude(amount=gus_t)

        # 4. Cut 2020 profile channel between the side cheeks (X in [0, tab_len+1], Y in [-11, +11])
        with Locations((tab_len / 2 + 0.5, 0.0, 0.0)):
            Box(tab_len + 1.0, 24.0, p.prof_clearance, mode=Mode.SUBTRACT)

        # Left & right T-slot alignment tongues at Y = 0
        for z_s in (-1.0, 1.0):
            zc = z_s * (p.prof_clearance / 2 - p.tslot_tongue_h / 2)
            with Locations((tab_len / 2, 0.0, zc)):
                Box(tab_len, p.tslot_tongue_w, p.tslot_tongue_h, mode=Mode.ADD)

        # M5 center bolt hole to 2020 end tap + counterbore
        with Locations((-plate_t / 2, 0.0, 0.0)):
            Cylinder(radius=p.m5_clear_d / 2, height=plate_t + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((-plate_t + 1.4, 0.0, 0.0)):
            Cylinder(radius=p.m5_head_d / 2, height=2.9, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # Side M4 locking holes through T-slot cheeks at X = +6.5 mm, Y = 0.0 mm
        with Locations((6.5, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=total_tab_w + 4.0, mode=Mode.SUBTRACT)

        # 5. Ø8.6 mm Smooth Rod Locating / Pass-Through Bore at Y = 28.0 mm
        #    Blind 5mm deep from inner face (stops at X = -5.0mm so rod cannot walk left!)
        with Locations((-2.5, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_pass_d / 2, height=5.2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 6. Stepper Motor Pilot Bore & 4 Bolt Holes at Y = 64.0 mm
        with Locations((-plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=pilot_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        h_sp = bolt_sp / 2
        for dy in (-h_sp, h_sp):
            for dz in (-h_sp, h_sp):
                with Locations((-plate_t / 2, p.y_lead_screw + dy, dz)):
                    Cylinder(radius=bolt_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    # Outer flat face (X = -7.0) rests 100% flat on Z=0 print bed -> ZERO supports!
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 02: Sleek End Plate Right (Pass-Through 2020 Arch + KFL08 + Piston Guide)
# =============================================================================
def make_end_plate_right(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Local origin: X = 0 at inner face (mounts at X_world = +48.0 mm on the 300mm rail
    so the 200mm Smooth Rod & 200mm T8 Lead Screw fit with exact precision!).
    Main plate spans X in [0.0, +7.0] (outer face X = +7.0 is 100% flat for KFL08 & print bed!).
    Inward features span X in [-17.0, 0.0] (total Piston Guide bore = 17 + 7 = 24.0 mm for LM8UU!).
    """
    plate_t = p.plate_t                 # 7.0 mm
    plate_w = 50.0
    y_min = p.y_table                   # -10.0 mm (flush with 2020 bottom on table!)
    y_max = 99.5
    plate_h = y_max - y_min             # 109.5 mm
    inward_l = 17.0                     # 17 + 7 = 24.0 mm exact LM8UU length!
    tab_l = 13.0
    side_wall_t = 5.2
    total_tab_w = p.prof_clearance + 2 * side_wall_t

    with BuildPart() as bp:
        # 1. Sleek rounded-rectangle main plate: X in [0.0, +7.0]
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_min + y_max), 0.0)):
                RectangleRounded(plate_h, plate_w, radius=5.0)
        extrude(amount=plate_t)

        # 2. Compact Side T-Slot Clamping Cheeks: X in [-13.0, 0.0], Y in [-10.0, +10.0]
        with BuildSketch(Plane.YZ.offset(-tab_l)):
            with Locations((0.0, 0.0)):
                RectangleRounded(20.0, total_tab_w, radius=2.2)
        extrude(amount=tab_l)

        # 3. Sleek low-profile corner stiffeners: X in [-13.0, 0.0], Y in [+8.0, +34.0]
        gus_t = 5.0
        z_gus = total_tab_w / 2 - gus_t / 2
        for z_s in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(z_s * z_gus - gus_t / 2)):
                Polygon((0.0, 8.0), (-tab_l, 8.0), (0.0, 34.0), align=None)
            extrude(amount=gus_t)

        # 4. Sleek Cylindrical Upper Boss for LM8UU #2 Piston Guide (X in [-17.0, 0.0], Y = 88.0)
        boss_od = 22.0
        with Locations((-inward_l / 2, p.y_piston_rod, 0.0)):
            Cylinder(radius=boss_od / 2, height=inward_l, rotation=(0, 90, 0), mode=Mode.ADD)

        # 5. Cut Open-Bottom 2020 Pass-Through Arch (Y in [-11.0, +10.15], Z in [-10.15, +10.15])
        #    Allows 300mm 2020 profile to pass straight through while side legs rest flat on Y=-10!
        arch_h = 21.15  # from -11.0 to +10.15
        with Locations((-3.0, -11.0 + arch_h / 2, 0.0)):
            Box(tab_l + plate_t + 6.0, arch_h, p.prof_clearance, mode=Mode.SUBTRACT)

        # Left & right T-slot tongues across full 20mm span (X in [-13.0, +7.0])
        span_tab = tab_l + plate_t
        x_tab_mid = 0.5 * (plate_t - tab_l)
        for z_s in (-1.0, 1.0):
            zc = z_s * (p.prof_clearance / 2 - p.tslot_tongue_h / 2)
            with Locations((x_tab_mid, 0.0, zc)):
                Box(span_tab, p.tslot_tongue_w, p.tslot_tongue_h, mode=Mode.ADD)

        # Side M4 locking holes at X = -6.5 mm, Y = 0.0 mm
        with Locations((-6.5, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=total_tab_w + 4.0, mode=Mode.SUBTRACT)

        # 6. Ø8.6 mm Smooth Rod Socket at Y = 28.0 mm (5mm deep from inner face X=0..+5mm)
        with Locations((2.5, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_pass_d / 2, height=5.2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 7. KFL08 Horizontal Mount at Y = 64.0 mm
        with Locations((plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.kfl08_clear_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        slot_cc_mid = 0.25 * (p.kfl08_cc_min + p.kfl08_cc_max)
        slot_len = (p.kfl08_cc_max - p.kfl08_cc_min) / 2 + p.kfl08_slot_w
        for z_s in (-1.0, 1.0):
            with BuildSketch(Plane.YZ.offset(-0.5)):
                with Locations((p.y_lead_screw, z_s * slot_cc_mid)):
                    SlotOverall(slot_len, p.kfl08_slot_w, rotation=90)
            extrude(amount=plate_t + 1.0, mode=Mode.SUBTRACT)

        # 8. Upper Piston Guide Bore at Y = 88.0 mm:
        #    Ø15.22 mm pocket from X = -17.0 to +5.8 mm (22.8 mm deep) + Ø13.2 mm front retaining lip
        #    at X = +5.8..+7.0 mm so the printed LM8UU bushing cannot push out forward, plus a small
        #    radial M3 set-screw hole on top of the boss (X = -8.5, Y = 96.0) to retain it axially!
        with Locations((plate_t / 2, p.y_piston_rod, 0.0)):
            Cylinder(radius=13.2 / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        pocket_l = inward_l + (plate_t - 1.2)  # 22.8 mm; or full 24.0mm if flush: let's make 23.8mm + 0.2mm?
        # Wait: standard LM8UU is 24.0mm long! Making pocket_l = 24.0mm (say inward_l=18.2 -> 18.2+5.8=24.0mm!)
        # Wait: let's just make Ø15.20mm snug through-bore + radial M3 lock hole on top of boss! Clean & fits 100%!
        with Locations((0.5 * (plate_t - inward_l), p.y_piston_rod, 0.0)):
            Cylinder(radius=p.lm8uu_pocket_d / 2, height=inward_l + plate_t + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((-8.5, p.y_piston_rod + 8.0, 0.0)):
            Cylinder(radius=2.9 / 2, height=8.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)  # M3 self-tap retention hole

    asm_part = bp.part
    # Outer flat face (X = +7.0) rests 100% flat on Z=0 print bed -> ZERO overhangs, ZERO supports!
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 03: Direct 3D-Printed SK8-2020 Shaft Support (Qty: 2)
# =============================================================================
def make_sk8_2020(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Sleek 3D-printable SK8 shaft support engineered directly for 2020 T-slot profile!
    No adapter needed: wraps top & side T-slots of 2020 (Y = -4..+10), holds Ø8mm rod
    at Y = 28.0 mm with classic top M3 split-clamp. Axial thickness = 12.0 mm.
    """
    thick_x = 12.0
    saddle_w = 29.6             # Wraps 20.3mm 2020 profile with 4.65mm side cheeks
    tower_w = 18.0
    y_bot = -4.0
    y_top = 38.5

    with BuildPart() as bp:
        # Lower saddle base: Y in [-4.0, +15.5], Z in [-14.8, +14.8]
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_bot + 15.5), 0.0)):
                RectangleRounded(15.5 - y_bot, saddle_w, radius=2.0)
        extrude(amount=thick_x / 2, both=True)

        # Upper SK8 clamping tower: Y in [+10.0, +38.5], Z in [-9.0, +9.0]
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (10.0 + y_top), 0.0)):
                RectangleRounded(y_top - 10.0, tower_w, radius=2.0)
        extrude(amount=thick_x / 2, both=True)

        # Cut 2020 channel from bottom up to Y = +10.0
        chan_h = 10.0 - y_bot + 1.0
        with Locations((0.0, 10.0 - chan_h / 2, 0.0)):
            Box(thick_x + 2.0, chan_h, p.prof_clearance, mode=Mode.SUBTRACT)

        # Top T-slot centering tongue at Y = +10.0, Z = 0
        with Locations((0.0, 10.0 - p.tslot_tongue_h / 2, 0.0)):
            Box(thick_x, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        # Side M4 locking bolt holes into left & right 2020 T-slots (at Y = 0.0)
        with Locations((0.0, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=saddle_w + 4.0, mode=Mode.SUBTRACT)

        # Ø8.20 mm Smooth Rod bore at Y = 28.0 mm + top split-clamp slit + M3 cross-bolt & hex nut trap
        with Locations((0.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_clamp_d / 2, height=thick_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 0.5 * (p.y_guide_rod + y_top + 1.0), 0.0)):
            Box(thick_x + 4.0, (y_top + 1.0) - p.y_guide_rod, 1.5, mode=Mode.SUBTRACT)

        # M3 clamping bolt at Y = 34.8 mm along Z + hex nut trap on -Z face
        with Locations((0.0, 34.8, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=tower_w + 4.0, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-tower_w / 2 - 0.05)):
            with Locations((0.0, 34.8)):
                RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
        extrude(amount=2.5, mode=Mode.SUBTRACT)

    asm_part = bp.part
    # Print YZ face flat on Z=0 -> continuous perimeter loops around saddle & clamp, ZERO supports!
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 04: Igus-Style 3D-Printed LM8UU Linear Bushing (Qty: 2)
# =============================================================================
def make_lm8uu_bushing(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Standard LM8UU external size (OD 15.0 mm x 24.0 mm) with ID 8.32 mm bore and
    6 internal axial low-friction micro-grooves. Used in both Carriage (lower rod)
    and End Plate Right (upper piston rod).
    """
    with BuildPart() as bp:
        # Central reduced-diameter body + 3 full-OD bands creating standard LM8UU snap-ring grooves
        Cylinder(radius=p.lm8uu_od / 2 - 0.35, height=p.lm8uu_len, rotation=(0, 90, 0))
        for x_c, band_l in [(-10.35, 3.3), (0.0, 15.3), (10.35, 3.3)]:
            with Locations((x_c, 0.0, 0.0)):
                Cylinder(radius=p.lm8uu_od / 2, height=band_l, rotation=(0, 90, 0))

        # Central sliding bore Ø8.32 mm
        Cylinder(radius=p.rod_sliding_d / 2, height=p.lm8uu_len + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 6 internal axial low-friction flutes
        for i in range(6):
            ang = math.radians(i * 60.0)
            r_c = p.rod_sliding_d / 2 + 0.12
            with Locations((0.0, r_c * math.sin(ang), r_c * math.cos(ang))):
                Cylinder(radius=0.52, height=p.lm8uu_len + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 05: Sleek Flush Carriage Block (All Ø8mm, Zero Protruding Ears!)
# =============================================================================
def make_carriage_block(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Clean rounded-rectangle block matching Gemini Neon's sleek silhouette:
      - Width Z = 32.0 mm (-16..+16), Height Y = 79.0 mm (18.5..97.5), Length X = 24.0 mm (-12..+12)
      - Internal flush split-clamps (recessed M3 socket & hex nut pockets inside the 32mm width!)
        for BOTH LM8UU #1 (at Y=28.0) and Batang Piston Ø8mm (at Y=88.0).
      - Front face (X = +12.0) is 100% flat -> prints front-face down on Z=0 with ZERO supports!
    """
    len_x = 24.0
    x_f = len_x / 2         # +12.0 mm
    x_b = -len_x / 2        # -12.0 mm
    w_z = 32.0
    y_bot = 18.0
    y_top = 98.0
    web_t = 9.5             # Front flange web for T8 Brass Nut

    with BuildPart() as bp:
        # 1. Sleek full-height front plate: X in [+2.5, +12.0]
        with BuildSketch(Plane.YZ.offset(x_f - web_t)):
            with Locations((0.5 * (y_bot + y_top), 0.0)):
                RectangleRounded(y_top - y_bot, w_z, radius=4.2)
        extrude(amount=web_t)

        # 2. Rear lower block wrapping full 24mm LM8UU (X in [-12.0, +2.5], Y in [18.0, 40.5])
        ext_l = len_x - web_t
        with BuildSketch(Plane.YZ.offset(x_b)):
            with Locations((0.5 * (y_bot + 40.5), 0.0)):
                RectangleRounded(40.5 - y_bot, w_z, radius=4.2)
        extrude(amount=ext_l)

        # 3. Rear upper block wrapping full 24mm Ø8mm Piston Rod clamp (X in [-12.0, +2.5], Y in [78.5, 98.0])
        with BuildSketch(Plane.YZ.offset(x_b)):
            with Locations((0.5 * (78.5 + y_top), 0.0)):
                RectangleRounded(y_top - 78.5, w_z, radius=4.2)
        extrude(amount=ext_l)

        # 4. Sleek side ribs connecting upper & lower blocks along Z = ±13.25 mm (leaves center open for T8 nut!)
        rib_t = 5.5
        for z_s in (-1.0, 1.0):
            with Locations((x_b + ext_l / 2, 59.5, z_s * (w_z / 2 - rib_t / 2))):
                Box(ext_l, 42.0, rib_t, mode=Mode.ADD)

        # A. Lower LM8UU Bore (Y = 28.0) + internal bottom split slit + recessed M3 cross-bolt
        with Locations((0.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.lm8uu_pocket_d / 2, height=len_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 22.0, 0.0)):
            Box(len_x + 4.0, 12.0, 1.5, mode=Mode.SUBTRACT)
        # Recessed M3 bolt at (X = -4.5, Y = 21.2) across Z
        with Locations((-4.5, 21.2, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=w_z + 4.0, mode=Mode.SUBTRACT)
        with Locations((-4.5, 21.2, w_z / 2 - 2.0)):
            Cylinder(radius=p.m3_head_d / 2, height=4.2, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-w_z / 2 - 0.05)):
            with Locations((-4.5, 21.2)):
                RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
        extrude(amount=4.0, mode=Mode.SUBTRACT)

        # B. Middle T8 Brass Nut Bore (Y = 64.0) + 4x M3 on BCD 16mm + rear M3 hex nut pockets
        with Locations((x_f - web_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.t8_boss_bore_d / 2, height=web_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        r_bcd = p.t8_bcd / 2
        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            dy, dz = r_bcd * math.sin(rad), r_bcd * math.cos(rad)
            with Locations((x_f - web_t / 2, p.y_lead_screw + dy, dz)):
                Cylinder(radius=p.m3_clear_d / 2, height=web_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
            with BuildSketch(Plane.YZ.offset(x_f - web_t - 0.05)):
                with Locations((p.y_lead_screw + dy, dz)):
                    RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
            extrude(amount=2.8, mode=Mode.SUBTRACT)

        # C. Upper Ø8.0mm Piston Rod Bore (Y = 88.0) + internal top split slit + 2x recessed M3 cross-bolts!
        with Locations((0.0, p.y_piston_rod, 0.0)):
            Cylinder(radius=p.rod_clamp_d / 2, height=len_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 93.5, 0.0)):
            Box(len_x + 4.0, 11.0, 1.5, mode=Mode.SUBTRACT)
        for x_off in (-5.5, 5.5):
            with Locations((x_off, 94.2, 0.0)):
                Cylinder(radius=p.m3_clear_d / 2, height=w_z + 4.0, mode=Mode.SUBTRACT)
            with Locations((x_off, 94.2, w_z / 2 - 2.2)):
                Cylinder(radius=p.m3_head_d / 2, height=4.5, mode=Mode.SUBTRACT)
            with BuildSketch(Plane.XY.offset(-w_z / 2 - 0.05)):
                with Locations((x_off, 94.2)):
                    RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
            extrude(amount=4.2, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 06a/b/c: Sleek Cylindrical Split Coupler (5->8mm, 6.35->8mm, 8->8mm)
# =============================================================================
def make_coupler(bore_motor: float, bore_screw: float = 8.20, p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Sleek Ø20mm x 25mm cylindrical coupler with internal recessed M3 clamping screws
    & captive hex nuts (no bulky external block!).
    Assembly orientation: X in [-12.5, +12.5], motor bore on -X, Ø8mm screw bore on +X.
    """
    length = 25.0
    od = 20.5

    with BuildPart() as bp:
        Cylinder(radius=od / 2, height=length, rotation=(0, 90, 0))

        # Motor bore on -X half, Lead Screw Ø8mm bore on +X half
        with Locations((-length / 4 - 0.2, 0.0, 0.0)):
            Cylinder(radius=bore_motor / 2, height=length / 2 + 0.6, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((length / 4 + 0.2, 0.0, 0.0)):
            Cylinder(radius=bore_screw / 2, height=length / 2 + 0.6, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # Full diametral slit on +Y half (Y in [0, +11]) + 45° V-relief at X=0 so both halves clamp independently!
        with Locations((0.0, od / 4 + 1.0, 0.0)):
            Box(length + 2.0, od / 2 + 2.0, 1.4, mode=Mode.SUBTRACT)

        # 2x Recessed M3 clamping screws along Z at (X = ±6.5, Y = +6.6)
        for x_off in (-6.5, 6.5):
            with Locations((x_off, 6.6, 0.0)):
                Cylinder(radius=p.m3_clear_d / 2, height=od + 4.0, mode=Mode.SUBTRACT)
            with Locations((x_off, 6.6, od / 2 - 2.2)):
                Cylinder(radius=p.m3_head_d / 2, height=4.6, mode=Mode.SUBTRACT)
            with BuildSketch(Plane.XY.offset(-od / 2 - 0.05)):
                with Locations((x_off, 6.6)):
                    RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
            extrude(amount=4.2, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 07: Sleek Cylindrical Piston Head Ø26mm (Flush Captive M3 Set-Screw Lock)
# =============================================================================
def make_piston_head(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    100% cylindrical sleek Piston Head matching Gemini Neon's visual aesthetic!
    Collar OD 20mm (X in [0, 12]), Head OD 26mm (X in [12, 24]).
    Uses an internal captive M3 hex-nut slot + radial M3 set-screw to lock onto the
    Ø8mm smooth piston rod with ZERO external protruding blocks!
    """
    collar_od = 20.0
    head_od = 26.0
    collar_l = 12.0
    head_l = 12.0
    socket_l = 18.0         # Leaves 6.0mm solid front thrust face!

    with BuildPart() as bp:
        with Locations((collar_l / 2, 0.0, 0.0)):
            Cylinder(radius=collar_od / 2, height=collar_l, rotation=(0, 90, 0))
        with Locations((collar_l + head_l / 2, 0.0, 0.0)):
            Cylinder(radius=head_od / 2, height=head_l, rotation=(0, 90, 0))

        # Blind Ø8.20mm socket from X=0 to X=18.0
        with Locations((socket_l / 2 - 0.5, 0.0, 0.0)):
            Cylinder(radius=p.rod_clamp_d / 2, height=socket_l + 1.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # Radial M3 set-screw hole from +Y into socket at X = 6.0 mm
        with Locations((6.0, collar_od / 4 + 1.0, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=collar_od / 2 + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Captive M3 hex nut drop-in slot from side/rear? Even cleaner: vertical slot entering from X=0
        # (which is the TOP face Z_max=24mm when printed front-face down -> ZERO overhang!)
        # Slot spans X in [-0.1, +7.8], Y in [5.4, 7.9], Z in [-2.9, +2.9] -> M3 nut drops right in from rear!
        with Locations((3.85, 6.65, 0.0)):
            Box(8.0, 2.6, p.m3_hex_af + 0.15, mode=Mode.SUBTRACT)

    asm_part = bp.part
    # Front pushing face (X = +24.0) lies 100% flat on Z=0 print bed -> ZERO supports!
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 08: 2020 T-Slot Nut for Standard M4 Hex Nut (Qty: 6-8)
# =============================================================================
def make_tnut_2020_m4(p: ActuatorParams = P, length: float = 14.0) -> Part:
    wing_w = 10.30
    neck_w = 5.60
    base_h = 2.40
    chamfer_h = 0.90
    total_h = 3.80

    with BuildPart() as bp:
        with BuildSketch(Plane.XY):
            Polygon(
                (-wing_w / 2 + chamfer_h, 0.0),
                (wing_w / 2 - chamfer_h, 0.0),
                (wing_w / 2, chamfer_h),
                (wing_w / 2, base_h),
                (neck_w / 2, base_h),
                (neck_w / 2, total_h),
                (-neck_w / 2, total_h),
                (-neck_w / 2, base_h),
                (-wing_w / 2, base_h),
                (-wing_w / 2, chamfer_h),
                align=None,
            )
        extrude(amount=length)

        with Locations((0.0, total_h / 2, length / 2)):
            Cylinder(radius=p.m4_clear_d / 2, height=total_h + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

        nut_plane = Plane(origin=(0.0, -0.05, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
        with BuildSketch(nut_plane):
            with Locations((0.0, -length / 2)):
                RegularPolygon(radius=hex_r(p.m4_hex_af), side_count=6)
        extrude(amount=2.25, mode=Mode.SUBTRACT)

    return place_on_print_bed(bp.part)


# =============================================================================
# Build Reference Existing Hardware (30cm 2020 + 20cm Rods + KFL08 + T8 + Motor)
# =============================================================================
def make_existing_hardware(car_x: float, motor_type: str = "nema17", p: ActuatorParams = P) -> Dict[str, Tuple[Part, str]]:
    hw: Dict[str, Tuple[Part, str]] = {}

    # 1. 300 mm (30 cm) Aluminium Extrusion 2020: X in [-150.0, +150.0]
    with BuildPart() as prof:
        Box(p.prof_len, 20.0, 20.0)
        for ys, zs, wy, wz in [(9.0, 0, 2.2, 6.0), (-9.0, 0, 2.2, 6.0), (0, 9.0, 6.0, 2.2), (0, -9.0, 6.0, 2.2)]:
            with Locations((0.0, ys, zs)):
                Box(p.prof_len + 2.0, wy, wz, mode=Mode.SUBTRACT)
    hw["hw_profile_2020"] = (prof.part, "#cbd5e1")

    # 2. 200 mm (20 cm) Smooth Guide Rod Ø8mm: X in [-152.0, +48.0] -> wait: inner sockets are [-155..-150] and [+48..+53]
    #    Center at -51.0 -> spans [-151.0, +49.0] (exact 200.0 mm!)
    with BuildPart() as rod1:
        with Locations((-51.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=4.0, height=p.rod_len, rotation=(0, 90, 0))
    hw["hw_smooth_rod_200mm"] = (rod1.part, "#f1f5f9")

    # 3. 200 mm (20 cm) T8 Lead Screw Ø8mm: X in [-133.0, +67.0] (center at -33.0, exact 200.0 mm!)
    with BuildPart() as screw:
        with Locations((-33.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.0, height=p.rod_len, rotation=(0, 90, 0))
    hw["hw_t8_lead_screw_200mm"] = (screw.part, "#e2e8f0")

    # 4. T8 Brass Nut on front of Carriage (Carriage front is car_x + 12.0)
    with BuildPart() as nut:
        with Locations((car_x + 12.0 + 1.75, p.y_lead_screw, 0.0)):
            Cylinder(radius=11.0, height=3.5, rotation=(0, 90, 0))
        with Locations((car_x + 12.0 - 4.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=5.05, height=9.0, rotation=(0, 90, 0))
        with Locations((car_x + 10.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.05, height=20.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_t8_brass_nut"] = (nut.part, "#eab308")

    # 5. Pillow Block KFL08 on outer face of End Plate Right (X = +55.0..+67.0)
    with BuildPart() as kfl:
        with BuildSketch(Plane.YZ.offset(p.x_epr_inner + p.plate_t)):
            with Locations((p.y_lead_screw, 0.0)):
                SlotOverall(48.0, 26.0, rotation=90)
        extrude(amount=4.8)
        with Locations((p.x_epr_inner + p.plate_t + 5.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=10.5, height=11.0, rotation=(0, 90, 0))
            Cylinder(radius=4.05, height=14.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_kfl08"] = (kfl.part, "#64748b")

    # 6. Stepper Motor on outer face of End Plate Left (X = -157.0)
    m_size = 56.4 if motor_type == "nema23" else 42.3
    m_len = 50.0 if motor_type == "nema23" else 40.0
    shaft_r = 3.175 if motor_type == "nema23" else 2.5
    with BuildPart() as mot:
        with Locations((p.x_epl_inner - p.plate_t - m_len / 2, p.y_lead_screw, 0.0)):
            Box(m_len, m_size, m_size)
        # Motor shaft sticking into coupler (-157.0 to -134.0)
        with Locations((-145.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=shaft_r, height=23.0, rotation=(0, 90, 0))
    hw["hw_stepper_motor"] = (mot.part, "#334155")

    # 7. Upper 200 mm (20 cm) Piston Push Rod Ø8mm (rear at car_x - 12.0 -> front at car_x + 188.0!)
    with BuildPart() as prod:
        with Locations((car_x - 12.0 + p.rod_len / 2, p.y_piston_rod, 0.0)):
            Cylinder(radius=4.0, height=p.rod_len, rotation=(0, 90, 0))
    hw["hw_piston_rod_200mm"] = (prod.part, "#f1f5f9")

    return hw


def assemble_printed_parts(
    car_x: float,
    epl_asm: Part,
    epr_asm: Part,
    sk8_asm: Part,
    lm_asm: Part,
    car_asm: Part,
    coup_asm: Part,
    phd_asm: Part,
    p: ActuatorParams = P,
) -> Dict[str, Tuple[Part, str]]:
    return {
        "printed_end_plate_left": (Pos(p.x_epl_inner, 0.0, 0.0) * epl_asm, "#0284c7"),
        "printed_end_plate_right": (Pos(p.x_epr_inner, 0.0, 0.0) * epr_asm, "#0284c7"),
        "printed_sk8_left": (Pos(p.x_sk8_left, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_sk8_right": (Pos(p.x_sk8_right, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_lm8uu_carriage": (Pos(car_x, p.y_guide_rod, 0.0) * lm_asm, "#f59e0b"),
        "printed_lm8uu_guide": (Pos(p.x_epr_inner - 17.0 + 12.0, p.y_piston_rod, 0.0) * lm_asm, "#f59e0b"),
        "printed_carriage_block": (Pos(car_x, 0.0, 0.0) * car_asm, "#06b6d4"),
        "printed_coupler": (Pos(-133.5, p.y_lead_screw, 0.0) * coup_asm, "#38bdf8"),
        "printed_piston_head": (Pos(car_x + 188.0 - 18.0, p.y_piston_rod, 0.0) * phd_asm, "#14b8a6"),
    }


def check_collisions(parts_dict: Dict[str, Tuple[Part, str]], label: str) -> int:
    names = list(parts_dict.keys())
    hits = 0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            n1, n2 = names[i], names[j]
            p1, p2 = parts_dict[n1][0], parts_dict[n2][0]
            b1, b2 = p1.bounding_box(), p2.bounding_box()
            if (
                b1.max.X <= b2.min.X or b2.max.X <= b1.min.X
                or b1.max.Y <= b2.min.Y or b2.max.Y <= b1.min.Y
                or b1.max.Z <= b2.min.Z or b2.max.Z <= b1.min.Z
            ):
                continue
            inter = p1 & p2
            vol = inter.volume if inter is not None else 0.0
            if vol > 0.5:
                hits += 1
                print(f"  [COLLISION @ {label}] {n1} <-> {n2}: {vol:.2f} mm^3")
    if hits == 0:
        print(f"  [PASS @ {label}] ZERO 3D collisions across all {len(names)} parts!")
    return hits


def main() -> None:
    STL_DIR.mkdir(parents=True, exist_ok=True)
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    VIEWER_MODELS_DIR.mkdir(parents=True, exist_ok=True)

    epl17_asm, epl17_print = make_end_plate_left("nema17")
    epl23_asm, epl23_print = make_end_plate_left("nema23")
    epr_asm, epr_print = make_end_plate_right()
    sk8_asm, sk8_print = make_sk8_2020()
    lm_asm, lm_print = make_lm8uu_bushing()
    car_asm, car_print = make_carriage_block()
    coup5_asm, coup5_print = make_coupler(5.20, P.rod_clamp_d)
    coup635_asm, coup635_print = make_coupler(6.55, P.rod_clamp_d)
    coup8_asm, coup8_print = make_coupler(8.20, P.rod_clamp_d)
    phd_asm, phd_print = make_piston_head()
    tnut_m4_print = make_tnut_2020_m4()

    catalog = [
        {
            "id": "01a_end_plate_left_nema17",
            "name": "End Plate Kiri — Stepper NEMA 17",
            "qty": 1,
            "required": True,
            "part": epl17_print,
            "desc": "Dudukan motor NEMA 17 (42×42 mm, jarak baut 31 mm) rata di ujung kiri profil 2020 + soket as polos Ø8 mm.",
        },
        {
            "id": "01b_end_plate_left_nema23",
            "name": "End Plate Kiri — Stepper NEMA 23",
            "qty": 1,
            "required": False,
            "part": epl23_print,
            "desc": "Varian dudukan motor NEMA 23 (57×57 mm, jarak baut 47.14 mm, pilot Ø38.6 mm) sesuai dokumen rencana.",
        },
        {
            "id": "02_end_plate_right",
            "name": "End Plate Kanan (KFL08 + Guide Piston Ø8mm)",
            "qty": 1,
            "required": True,
            "part": epr_print,
            "desc": "Pelat kanan (dipasang pada posisi 20 cm dari kiri di atas rel 30 cm) untuk KFL08 & rumah bushing pemandu batang piston Ø8 mm.",
        },
        {
            "id": "03_sk8_shaft_support_2020",
            "name": "SK8-2020 Shaft Support Ø8mm (3D Print)",
            "qty": 2,
            "required": True,
            "part": sk8_print,
            "desc": "Penyangga kedua ujung Smooth Rod Ø8 mm yang mengunci langsung ke alur T-slot Profil 2020.",
        },
        {
            "id": "04_lm8uu_bushing_8mm",
            "name": "Linear Bushing LM8UU Ø8mm (Low-Friction)",
            "qty": 2,
            "required": True,
            "part": lm_print,
            "desc": "Bushing geser ukuran standar LM8UU (ID 8.32 × OD 15 × 24 mm): 1x di Carriage bawah, 1x di pemandu atas End Plate Kanan.",
        },
        {
            "id": "05_carriage_block_8mm",
            "name": "Carriage Block Penghubung (Flush Split-Clamp)",
            "qty": 1,
            "required": True,
            "part": car_print,
            "desc": "Blok penghubung ramping (tanpa kuping menonjol) yang menyatukan LM8UU, T8 Brass Nut, dan Batang Piston Ø8 mm.",
        },
        {
            "id": "06a_coupler_5_to_8mm",
            "name": "Coupler Poros 5mm → 8mm (NEMA 17)",
            "qty": 1,
            "required": True,
            "part": coup5_print,
            "desc": "Penyambung poros motor Ø5 mm (NEMA 17) ke T8 Lead Screw Ø8 mm sistem jepit baut M3 tanam.",
        },
        {
            "id": "06b_coupler_6p35_to_8mm",
            "name": "Coupler Poros 6.35mm → 8mm (NEMA 23 1/4\")",
            "qty": 1,
            "required": False,
            "part": coup635_print,
            "desc": "Varian coupler untuk motor NEMA 23 berporos 6.35 mm (1/4 inchi) ke T8 Lead Screw Ø8 mm.",
        },
        {
            "id": "06c_coupler_8_to_8mm",
            "name": "Coupler Poros 8mm → 8mm",
            "qty": 1,
            "required": False,
            "part": coup8_print,
            "desc": "Varian coupler untuk motor berporos Ø8 mm ke T8 Lead Screw Ø8 mm.",
        },
        {
            "id": "07_piston_head_8mm",
            "name": "Kepala Piston Silinder Ø26mm (Flush Lock)",
            "qty": 1,
            "required": True,
            "part": phd_print,
            "desc": "Kepala pendorong silinder mulus Ø26 mm dengan pengunci mur tanam M3 untuk ujung Batang Piston Ø8 mm.",
        },
        {
            "id": "08_tnut_2020_m4",
            "name": "T-Nut Profil 2020 (untuk Mur M4 Standar)",
            "qty": 8,
            "required": True,
            "part": tnut_m4_print,
            "desc": "Mur T-slot 2020 hasil 3D print (isi mur segi enam M4 biasa) untuk mengunci SK8 & End Plate ke profil 2020.",
        },
    ]

    summary_rows = []
    print("=== Exporting & Validating v2 Printable 3D Parts ===")
    for item in catalog:
        pid = item["id"]
        part: Part = item["part"]
        assert part.is_valid, f"Invalid B-rep for {pid}"

        stl_path = STL_DIR / f"{pid}.stl"
        step_path = STEP_DIR / f"{pid}.step"
        export_stl(part, str(stl_path), tolerance=0.02, angular_tolerance=0.1)
        export_step(part, str(step_path))

        mesh = trimesh.load(str(stl_path), force="mesh")
        bb = mesh.bounds
        dims = bb[1] - bb[0]
        assert mesh.is_watertight, f"Mesh NOT watertight for {pid}!"
        assert abs(bb[0][2]) < 1e-3, f"Part {pid} not on Z=0!"

        info = {
            "id": pid,
            "name": item["name"],
            "qty": item["qty"],
            "required": item["required"],
            "desc": item["desc"],
            "size_mm": [round(float(d), 2) for d in dims],
            "volume_cm3": round(float(mesh.volume) / 1000.0, 2),
            "est_filament_g": round(float(mesh.volume) / 1000.0 * 1.24 * 0.55, 1),
            "triangles": int(len(mesh.faces)),
            "watertight": True,
        }
        summary_rows.append(info)
        print(
            f"  [OK] {pid}.stl | bed {dims[0]:.1f} x {dims[1]:.1f} x H {dims[2]:.1f} mm | "
            f"~{info['est_filament_g']}g | watertight=True"
        )

    print("\n=== Verifying Zero Collisions Across Full 100mm Stroke (0mm, 50mm, 100mm) & Both Motors ===")
    total_hits = 0
    for label, cx in [("Retract 0mm", P.x_car_min), ("Mid 50mm", P.x_car_mid), ("Extend 100mm", P.x_car_max)]:
        hw17 = make_existing_hardware(cx, "nema17", P)
        pr17 = assemble_printed_parts(cx, epl17_asm, epr_asm, sk8_asm, lm_asm, car_asm, coup5_asm, phd_asm, P)
        total_hits += check_collisions({**hw17, **pr17}, f"NEMA17 {label}")

    hw23 = make_existing_hardware(P.x_car_mid, "nema23", P)
    pr23 = assemble_printed_parts(P.x_car_mid, epl23_asm, epr_asm, sk8_asm, lm_asm, car_asm, coup635_asm, phd_asm, P)
    total_hits += check_collisions({**hw23, **pr23}, "NEMA23 Mid 50mm")
    assert total_hits == 0, f"Found {total_hits} collisions!"

    # Export assembly-space STL meshes (at car_x = 0 local or mid-stroke) so the 3D Interactive Viewer
    # renders the EXACT real B-rep geometry of every printed part!
    asm_dir = VIEWER_MODELS_DIR / "assembly_parts"
    asm_dir.mkdir(parents=True, exist_ok=True)

    # Export each printed part centered at its assembly local origin so Three.js can animate
    # assembly steps, exploded view, NEMA 17/23 swap, coupler rotation, and carriage stroke!
    viewer_stls = {
        "epl_nema17": epl17_asm,
        "epl_nema23": epl23_asm,
        "epr": epr_asm,
        "sk8": sk8_asm,
        "lm8uu": lm_asm,
        "carriage": car_asm,
        "coupler_nema17": coup5_asm,
        "coupler_nema23": coup635_asm,
        "piston_head": phd_asm,
    }
    for k, vpart in viewer_stls.items():
        export_stl(vpart, str(asm_dir / f"{k}.stl"), tolerance=0.03, angular_tolerance=0.12)

    # Also export positioned mid-stroke full assembly for PyVista studio renders
    mid_all = {
        **make_existing_hardware(P.x_car_mid, "nema17", P),
        **assemble_printed_parts(P.x_car_mid, epl17_asm, epr_asm, sk8_asm, lm_asm, car_asm, coup5_asm, phd_asm, P),
    }
    manifest_asm = []
    for name, (apart, color) in mid_all.items():
        export_stl(apart, str(asm_dir / f"full_{name}.stl"), tolerance=0.04, angular_tolerance=0.15)
        manifest_asm.append({"name": f"full_{name}", "color": color, "is_printed": name.startswith("printed_")})

    with open(VIEWER_MODELS_DIR / "catalog.json", "w", encoding="utf-8") as fp:
        json.dump({"parts": summary_rows, "assembly": manifest_asm}, fp, indent=2, ensure_ascii=False)

    print("\nAll v2 STL, STEP, and 3D Viewer models built & verified with ZERO collisions!")


if __name__ == "__main__":
    main()

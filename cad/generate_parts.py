#!/usr/bin/env python3
"""
Parametric 3D CAD Generator v2.2 (NEMA 23 + Syringe 50 mL Direct-Drive Edition) — 3d-EB
=======================================================================================
Engineered for NEMA 23 Stepper Motor + 30 cm 2020 Extrusion + 20 cm Ø8.0 mm Lower Smooth Rod
& T8 Lead Screw + OneHealth / OneMed 50 mL Catheter-Tip Syringe directly replacing the upper
steel piston rod.

  EXISTING HARDWARE (6 items):
    1. Aluminium Extrusion 2020 (300 mm / 30 cm)
    2. Smooth Rod Ø8.0 mm x 200 mm (20 cm, 1x lower guide rod)
    3. Pillow Block Flange Bearing KFL08 (Ø8.0 mm bore)
    4. T8 Lead Screw Ø8.0 mm x 200 mm (20 cm, lead 8 mm)
    5. T8 Brass Flange Nut
    6. NEMA 23 Stepper Motor (57 x 57 mm face, Ø38.1 mm pilot, 4x M5 on 47.14 mm)
    7. Syringe 50 mL Catheter Tip (OneHealth / OneMed: barrel OD ~31.2 mm, L_50ml ~79.4 mm)

  3D-PRINTABLE CUSTOM PARTS (All flat on Z=0, zero supports, editable STEP):
    [UNCHANGED — ALREADY PRINTED]
    - 01_end_plate_left_nema23.stl        (Qty 1 — reinforced 9mm NEMA 23 mount)
    - 03_sk8_shaft_support_2020.stl       (Qty 2 — direct 2020 T-slot Ø8mm shaft support)
    - 04_lm8uu_bushing_8mm.stl            (Qty 1 — linear bushing inside Carriage lower bore)
    - 06a_coupler_6p35_to_8mm_nema23.stl  (Qty 1 — heavy-duty Ø24mm for 6.35mm / 1/4" NEMA 23 shaft)
    - 06b_coupler_8_to_8mm_nema23.stl     (Optional — heavy-duty Ø24mm if NEMA 23 shaft is Ø8.0mm)
    - 08_tnut_2020_m4.stl                 (Qty 6-8 — printable 2020 T-slot nut for M4 hex nuts)

    [NEW / REPRINT FOR SYRINGE 50 mL DIRECT-DRIVE]
    - 02a_end_plate_right_syringe50.stl   (Qty 1 — KFL08 + embedded 50 mL syringe housing & flange slot)
    - 02b_syringe_barrel_clamp.stl        (Qty 1 — top clamping cap for 50 mL syringe barrel, 2x M3)
    - 05a_carriage_block_syringe50.stl    (Qty 1 — Carriage with integrated 50 mL plunger push/pull slot)
    - 05b_syringe_plunger_cap.stl         (Qty 1 — top retaining cap locking plunger thumb disc, 2x M3)
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Tuple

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
    # Frame & Rod Lengths (30 cm 2020 profile, 20 cm Ø8mm lower rod & T8 screw)
    prof_size: float = 20.0
    prof_len: float = 300.0             # X in [-150.0, +150.0]
    rod_len: float = 200.0              # 20 cm Lower Smooth Rod & T8 Lead Screw
    prof_clearance: float = 20.30
    tslot_tongue_w: float = 5.60
    tslot_tongue_h: float = 1.35

    # Vertical Axis Heights (mm, relative to 2020 center Y=0; bottom is Y=-10)
    y_table: float = -10.0              # Coplanar bottom of 2020 profile & End Plates
    y_guide_rod: float = 28.0           # Lower Ø8mm Smooth Rod & LM8UU & SK8-2020
    y_lead_screw: float = 64.0          # Middle Ø8mm T8 Lead Screw, NEMA 23 shaft, Coupler, KFL08
    y_syringe: float = 100.0            # Upper 50 mL Syringe centerline (clears KFL08 top Y=77!)

    # Axial Layout along X (mm) tuned for 9mm NEMA 23 plate & 21mm NEMA 23 shaft + 200mm rods
    x_epl_inner: float = -150.0         # End Plate Left inner face flush at left end of 300mm rail
    plate_t_left: float = 9.0           # Reinforced 9.0mm thick NEMA 23 plate (X in [-159..-150])
    x_epr_inner: float = 46.0           # End Plate Right KFL08 plate inner face (outer +53 -> KFL08 locks T8!)
    plate_t_right: float = 7.0          # 7.0mm KFL08 mounting wall (X in [+46..+53])
    x_sk8_left: float = -124.0          # Center of Left SK8-2020 (X in [-130..-118])
    x_sk8_right: float = 22.0           # Center of Right SK8-2020 (X in [+16..+28])
    x_coupler: float = -136.0           # Center of 25mm coupler (X in [-148.5..-123.5])

    # Stroke Positions of Carriage Center (mm)
    # 0 mL (full push): car_x = -4.0 -> plunger thumb back at +20.5, barrel flange back at +40.0 (gap = 19.5 mm)
    # 50 mL (full pull): car_x = -83.4 -> 79.4 mm stroke (20.6 mm extra reserve down to x_car_min = -104.0!)
    x_car_min: float = -104.0           # Mechanical back limit
    x_car_50ml: float = -83.4           # 50 mL full syringe draw
    x_car_25ml: float = -43.7           # 25 mL mid-volume
    x_car_0ml: float = -4.0             # 0 mL full push (mechanical front limit)

    # OneHealth / OneMed 50 mL Catheter-Tip Syringe Geometry (measured from physical photos + 50 mL volume physics)
    syr_barrel_od: float = 31.20        # Nominal PP barrel OD (~31.0-31.4 mm)
    syr_barrel_cradle_d: float = 32.20  # +1.0 mm universal tolerance (fits 30.0-32.0 mm barrels w/ top clamp)
    syr_barrel_len: float = 118.0       # Barrel flange front to conical shoulder
    syr_l50: float = 79.4               # 0 mL -> 50 mL plunger stroke (ID = 28.31 mm)
    syr_flange_t: float = 2.60          # Nominal barrel & thumb flange thickness
    syr_flange_slot_w: float = 3.80     # Axial slot width (fits 2.0-3.4 mm flanges smoothly)
    syr_barrel_flange_span: float = 54.0
    syr_thumb_d: float = 31.20          # Nominal plunger thumb disc diameter
    syr_thumb_pocket_w: float = 34.00   # Fits Ø30-33.5 mm thumb discs cleanly
    syr_stem_cutout_w: float = 22.00    # Clears 12-18 mm cross stem neck while overlapping Ø31.2 mm thumb disc by 4.6 mm/side
    syr_barrel_pass_w: float = 27.60    # Rear lip of barrel slot clears plunger wide cross-rib (~25 mm) & stops Ø31.2 mm barrel!

    # Shaft & Bore Clearances (FDM 0.4mm nozzle)
    rod_d: float = 8.00
    rod_clamp_d: float = 8.20
    rod_sliding_d: float = 8.32
    rod_pass_d: float = 8.60

    # NEMA 23 Mounting Standard (57.2 x 57.2 mm)
    nema23_pilot_d: float = 38.60
    nema23_bolt_sp: float = 47.14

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
    if normal_axis == "+Y":
        return place_on_print_bed(Rot(-90, 0, 0) * part)
    raise ValueError(normal_axis)


# =============================================================================
# PART 01: Reinforced End Plate Left — Dedicated NEMA 23 Mount (UNCHANGED)
# =============================================================================
def make_end_plate_left_nema23(p: ActuatorParams = P) -> Tuple[Part, Part]:
    plate_t = p.plate_t_left            # 9.0 mm
    plate_w = 62.0
    y_min = p.y_table                   # -10.0 mm
    y_max = 98.0
    plate_h = y_max - y_min             # 108.0 mm
    tab_len = 16.0
    side_wall_t = 6.0
    total_tab_w = p.prof_clearance + 2 * side_wall_t  # 32.3 mm

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ.offset(-plate_t)):
            with Locations((0.5 * (y_min + y_max), 0.0)):
                RectangleRounded(plate_h, plate_w, radius=5.0)
        extrude(amount=plate_t)

        with BuildSketch(Plane.YZ):
            with Locations((0.0, 0.0)):
                RectangleRounded(20.0, total_tab_w, radius=2.2)
        extrude(amount=tab_len)

        gus_t = 5.5
        z_gus = total_tab_w / 2 - gus_t / 2
        for z_s in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(z_s * z_gus - gus_t / 2)):
                Polygon((0.0, 8.0), (tab_len, 8.0), (0.0, 42.0), align=None)
            extrude(amount=gus_t)

        with Locations((tab_len / 2 + 0.5, 0.0, 0.0)):
            Box(tab_len + 1.0, 24.0, p.prof_clearance, mode=Mode.SUBTRACT)

        for z_s in (-1.0, 1.0):
            zc = z_s * (p.prof_clearance / 2 - p.tslot_tongue_h / 2)
            with Locations((tab_len / 2, 0.0, zc)):
                Box(tab_len, p.tslot_tongue_w, p.tslot_tongue_h, mode=Mode.ADD)

        with Locations((-plate_t / 2, 0.0, 0.0)):
            Cylinder(radius=p.m5_clear_d / 2, height=plate_t + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((-plate_t + 1.6, 0.0, 0.0)):
            Cylinder(radius=p.m5_head_d / 2, height=3.3, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        with Locations((8.0, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=total_tab_w + 4.0, mode=Mode.SUBTRACT)

        with Locations((-2.5, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_pass_d / 2, height=5.2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        with Locations((-plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.nema23_pilot_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        h_sp = p.nema23_bolt_sp / 2
        for dy in (-h_sp, h_sp):
            for dz in (-h_sp, h_sp):
                with Locations((-plate_t / 2, p.y_lead_screw + dy, dz)):
                    Cylinder(radius=p.m5_clear_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 02a: End Plate Right — Embedded 50 mL Syringe Housing & KFL08 (NEW!)
# =============================================================================
def make_end_plate_right_syringe50(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Monoblock bridge End Plate Right with integrated embedded 50 mL Syringe housing:
      - Local origin X = 0 mounts at X_world = +46.0 mm (KFL08 outer face at X_world = +53.0 mm).
      - Prints STANDING UPRIGHT on Y = -10.0 mm (zero supports, maximum XY layer strength along X!).
      - Rear vertical plate (X = 0..7 mm) holds KFL08 at Y=64 mm & lower smooth rod blind socket at Y=28 mm.
      - Front support pillar (X = 36..48 mm, width Z = 30.8 mm) rests directly on the 2020 extrusion,
        eliminating cantilever flex while keeping KFL08 M4 bolts (Z=±18.25 mm) 100% unobstructed!
      - Embedded 50 mL Syringe housing (Y_center = 100.0 mm):
          * Rear flange stop wall: X = -10.0..-6.0 mm (4.0 mm thick, U-cutout W = 27.6 mm)
          * Barrel flange locking slot: X = -6.0..-2.2 mm (3.8 mm wide, open ±Z & +Y for horizontal wings)
          * Deep embedded barrel cradle: X = -2.2..+48.0 mm (50.2 mm long, Ø32.2 mm U-trough up to Y=112 mm)
          * 2x M3 captive nut mounting bosses on top of cradle walls for 02b_syringe_barrel_clamp.stl!
    """
    plate_t = p.plate_t_right           # 7.0 mm (X in [0..7])
    plate_w = 50.0                      # Z in [-25..+25]
    y_min = p.y_table                   # -10.0 mm
    y_cradle_top = p.y_syringe + 12.0   # 112.0 mm (12 mm above barrel center!)
    cradle_w = 48.0                     # Z in [-24..+24] -> generous 7.9 mm side walls & 1.0 mm rim outside M3 counterbore!
    x_rear_lip = -10.0
    x_slot_back = -6.0                  # X_world = +40.0 mm
    x_slot_front = -6.0 + p.syr_flange_slot_w  # -2.2 mm (X_world = +43.8 mm)
    x_front = 48.0                      # X_world = +94.0 mm (50.2 mm long barrel cradle!)

    side_wall_t = 5.25
    saddle_w = p.prof_clearance + 2 * side_wall_t  # 30.8 mm (Z in [-15.4..+15.4])
    x_pillar_back = 36.0                # 12 mm thick front pillar, clears KFL08 (X=7..19) by 17 mm!

    with BuildPart() as bp:
        # 1. Rear KFL08 Vertical Plate (X in [0..7], Y in [-10..112], Z in [-25..+25])
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_min + y_cradle_top), 0.0)):
                RectangleRounded(y_cradle_top - y_min, plate_w, radius=3.5)
        extrude(amount=plate_t)

        # 2. Continuous 2020 Pass-Through Saddle (X in [0..48], Y in [-10..+15], Z in [-15.4..+15.4])
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_min + 15.0), 0.0)):
                RectangleRounded(25.0, saddle_w, radius=2.0)
        extrude(amount=x_front)

        # 3. Front Support Pillar (X in [36..48], Y in [10..81], Z in [-15.4..+15.4])
        #    Plus 45° rear arch from (X=36, Y=64) to (X=20.5, Y=79.5) -> zero hanging tabs!
        with BuildSketch(Plane.XY.offset(-saddle_w / 2)):
            Polygon(
                (x_pillar_back, 10.0),
                (x_front, 10.0),
                (x_front, 81.0),
                (20.5, 81.0),
                (20.5, 79.5),
                (x_pillar_back, 64.0),
                align=None,
            )
        extrude(amount=saddle_w)

        # 4. 45° Side Width Flare strictly ON the solid Front Pillar (X in [36..48], Y in [70.5..80], Z: ±15.4 -> ±24.0)
        with BuildSketch(Plane.YZ.offset(x_pillar_back)):
            Polygon(
                (70.5, -saddle_w / 2),
                (70.5, saddle_w / 2),
                (79.5, cradle_w / 2),
                (83.0, cradle_w / 2),
                (83.0, -cradle_w / 2),
                (79.5, -cradle_w / 2),
                align=None,
            )
        extrude(amount=x_front - x_pillar_back)

        # 5. Upper Embedded Syringe Housing Block (X in [-10..48], Y in [79.5..112], Z in [-24..+24])
        #    Inward section X in [-10..0] has 45° support-free underside taper from (0, 71.0) to (-10, 81.0)!
        with BuildSketch(Plane.XY.offset(-cradle_w / 2)):
            Polygon(
                (0.0, 71.0),
                (x_front, 79.5),
                (x_front, y_cradle_top),
                (x_rear_lip, y_cradle_top),
                (x_rear_lip, 81.0),
                align=None,
            )
        extrude(amount=cradle_w)
        # Clean horizontal underside at Y=79.5 across X in [0..48] (bridges cleanly between rear plate & flared front pillar!)
        with Locations((0.5 * x_front, 0.5 * (79.5 + y_cradle_top), 0.0)):
            Box(x_front, y_cradle_top - 79.5, cradle_w, mode=Mode.ADD)
        # Trim below Y=79.5 for X in [7..36] outside the inner 30.8mm pillar arch so KFL08 (top Y=77) has 2.5mm air gap!
        with Locations((0.5 * (plate_t + 20.5), 74.5, 0.0)):
            Box(20.5 - plate_t, 10.0, cradle_w + 4.0, mode=Mode.SUBTRACT)
        for z_s in (-1.0, 1.0):
            with Locations((0.5 * (20.5 + x_pillar_back), 74.5, z_s * (0.5 * (saddle_w / 2 + cradle_w / 2 + 2.0)))):
                Box(x_pillar_back - 20.5, 10.0, (cradle_w / 2 - saddle_w / 2) + 2.0, mode=Mode.SUBTRACT)

        # 6. Cut 2020 Pass-Through Arch (X in [-1..49], Y in [-11..+10.3], Z in [-10.15..+10.15])
        arch_h = 21.30
        with Locations((0.5 * x_front, -11.0 + arch_h / 2, 0.0)):
            Box(x_front + 4.0, arch_h, p.prof_clearance, mode=Mode.SUBTRACT)

        # 7. Support-Free 45°-Chamfered T-Slot Alignment Tongues along 2020 arch (fits cleanly inside 6.0 mm T-slot mouth!)
        th = p.tslot_tongue_h           # 1.35 mm inward
        half_base = p.tslot_tongue_w / 2  # 2.80 mm -> total 5.60 mm base inside 6.0 mm 2020 slot mouth!
        half_tip = half_base - th         # 1.45 mm -> exact 45° chamfers, zero overhang & zero collision!
        for z_s in (-1.0, 1.0):
            z_wall = z_s * (p.prof_clearance / 2)
            z_tip = z_s * (p.prof_clearance / 2 - th)
            with BuildSketch(Plane.YZ):
                Polygon(
                    (-half_base, z_wall),
                    (-half_tip, z_tip),
                    (half_tip, z_tip),
                    (half_base, z_wall),
                    align=None,
                )
            extrude(amount=x_front)

        # 8. Side M4 T-Slot Locking Holes (2 pairs: X=14 mm and X=41 mm -> reuse 2x T-nuts or use 4x!)
        for x_hole in (14.0, 41.0):
            with Locations((x_hole, 0.0, 0.0)):
                Cylinder(radius=p.m4_clear_d / 2, height=saddle_w + 4.0, mode=Mode.SUBTRACT)

        # 9. Lower Smooth Rod Ø8.6 mm Blind Locating Socket at Y = 28.0 mm (5 mm deep from X = 0)
        with Locations((2.5, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_pass_d / 2, height=5.2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 10. KFL08 Bearing Clearance Bore & Horizontal M4/M5 Slots at Y = 64.0 mm (X in [0..7])
        with Locations((plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.kfl08_clear_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        slot_cc_mid = 0.25 * (p.kfl08_cc_min + p.kfl08_cc_max)
        slot_len = (p.kfl08_cc_max - p.kfl08_cc_min) / 2 + p.kfl08_slot_w
        for z_s in (-1.0, 1.0):
            with BuildSketch(Plane.YZ.offset(-0.5)):
                with Locations((p.y_lead_screw, z_s * slot_cc_mid)):
                    SlotOverall(slot_len, p.kfl08_slot_w, rotation=90)
            extrude(amount=plate_t + 1.0, mode=Mode.SUBTRACT)

        # 11. SYRINGE 50 mL CUTOUTS (All open at top +Y -> 100% zero-support when printed on -Y!)
        r_pass = p.syr_barrel_pass_w / 2  # 13.8 mm
        with Locations((0.5 * (x_rear_lip - 1.0 + x_slot_back), p.y_syringe, 0.0)):
            Cylinder(radius=r_pass, height=(x_slot_back - x_rear_lip) + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.5 * (x_rear_lip - 1.0 + x_slot_back), 0.5 * (p.y_syringe + y_cradle_top + 2.0), 0.0)):
            Box((x_slot_back - x_rear_lip) + 2.0, (y_cradle_top + 2.0) - p.y_syringe, p.syr_barrel_pass_w, mode=Mode.SUBTRACT)

        r_flange_bot = 17.8
        with Locations((0.5 * (x_slot_back + x_slot_front), p.y_syringe, 0.0)):
            Cylinder(radius=r_flange_bot, height=p.syr_flange_slot_w, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.5 * (x_slot_back + x_slot_front), 0.5 * (87.0 + y_cradle_top + 2.0), 0.0)):
            Box(p.syr_flange_slot_w, (y_cradle_top + 2.0) - 87.0, plate_w + 6.0, mode=Mode.SUBTRACT)
        with Locations((0.5 * (x_slot_back + x_slot_front), 0.5 * (p.y_syringe + y_cradle_top + 2.0), 0.0)):
            Box(p.syr_flange_slot_w, (y_cradle_top + 2.0) - p.y_syringe, 2 * r_flange_bot, mode=Mode.SUBTRACT)

        r_bar = p.syr_barrel_cradle_d / 2  # 16.1 mm
        cradle_len = (x_front + 2.0) - x_slot_front
        with Locations((x_slot_front + cradle_len / 2, p.y_syringe, 0.0)):
            Cylinder(radius=r_bar, height=cradle_len, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((x_slot_front + cradle_len / 2, 0.5 * (p.y_syringe + y_cradle_top + 2.0), 0.0)):
            Box(cradle_len, (y_cradle_top + 2.0) - p.y_syringe, p.syr_barrel_cradle_d, mode=Mode.SUBTRACT)

        # 12. Clamp Cap Mounting Holes (2x vertical M3 @ X=+24 mm, Z=±19.8 mm + side-entry M3 nut slots @ Y=103 mm)
        x_clamp = 24.0
        z_clamp = 19.8
        for z_s in (-1.0, 1.0):
            with Locations((x_clamp, 105.5, z_s * z_clamp)):
                Cylinder(radius=p.m3_clear_d / 2, height=15.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
            with Locations((x_clamp, 103.0, z_s * (z_clamp + 2.2))):
                Box(p.m3_hex_af + 0.25, 2.75, 8.6, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-Y")
    return asm_part, print_part


# =============================================================================
# PART 02b: Top Barrel Clamp Cap for 50 mL Syringe (Qty: 1 — NEW!)
# =============================================================================
def make_syringe_barrel_clamp(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Matching top arch clamp cap that bolts onto 02a_end_plate_right_syringe50 with 2x M3x16 bolts.
    Starts 1.0 mm above the cradle top (Y=113 mm) so tightening clamps any Ø30.0-32.0 mm barrel with zero wobble!
    Local origin matches 02a_end_plate_right_syringe50 (centered at X=+24.0 mm).
    """
    cap_len = 22.0
    cap_w = 48.0
    x_c = 24.0
    y_bot = p.y_syringe + 13.0          # 113.0 mm (1.0 mm clamping gap above cradle Y=112.0!)
    y_top = p.y_syringe + 21.0          # 121.0 mm (5.4 mm solid arch above Ø31.2 mm barrel!)
    z_bolt = 19.8

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ.offset(x_c - cap_len / 2)):
            with Locations((0.5 * (y_bot + y_top), 0.0)):
                RectangleRounded(y_top - y_bot, cap_w, radius=2.5)
        extrude(amount=cap_len)

        # Cylindrical arch hugging Ø31.2 mm barrel (R = 15.8 mm centered at Y=100.0 -> clears Y up to 115.8 mm)
        with Locations((x_c, p.y_syringe, 0.0)):
            Cylinder(radius=15.8, height=cap_len + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 2x M3 mounting bolt holes + counterbores
        for z_s in (-1.0, 1.0):
            with Locations((x_c, 0.5 * (y_bot + y_top), z_s * z_bolt)):
                Cylinder(radius=p.m3_clear_d / 2, height=(y_top - y_bot) + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
            with Locations((x_c, y_top - 1.5, z_s * z_bolt)):
                Cylinder(radius=p.m3_head_d / 2, height=3.2, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 03: Direct 3D-Printed SK8-2020 Shaft Support (UNCHANGED)
# =============================================================================
def make_sk8_2020(p: ActuatorParams = P) -> Tuple[Part, Part]:
    thick_x = 12.0
    saddle_w = 29.6
    tower_w = 18.0
    y_bot = -4.0
    y_top = 38.5

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_bot + 15.5), 0.0)):
                RectangleRounded(15.5 - y_bot, saddle_w, radius=2.0)
        extrude(amount=thick_x / 2, both=True)

        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (10.0 + y_top), 0.0)):
                RectangleRounded(y_top - 10.0, tower_w, radius=2.0)
        extrude(amount=thick_x / 2, both=True)

        chan_h = 10.0 - y_bot + 1.0
        with Locations((0.0, 10.0 - chan_h / 2, 0.0)):
            Box(thick_x + 2.0, chan_h, p.prof_clearance, mode=Mode.SUBTRACT)

        with Locations((0.0, 10.0 - p.tslot_tongue_h / 2, 0.0)):
            Box(thick_x, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        with Locations((0.0, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=saddle_w + 4.0, mode=Mode.SUBTRACT)

        with Locations((0.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_clamp_d / 2, height=thick_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 0.5 * (p.y_guide_rod + y_top + 1.0), 0.0)):
            Box(thick_x + 4.0, (y_top + 1.0) - p.y_guide_rod, 1.5, mode=Mode.SUBTRACT)

        with Locations((0.0, 34.8, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=tower_w + 4.0, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-tower_w / 2 - 0.05)):
            with Locations((0.0, 34.8)):
                RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
        extrude(amount=2.5, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 04: Igus-Style 3D-Printed LM8UU Linear Bushing (UNCHANGED)
# =============================================================================
def make_lm8uu_bushing(p: ActuatorParams = P) -> Tuple[Part, Part]:
    with BuildPart() as bp:
        Cylinder(radius=p.lm8uu_od / 2 - 0.35, height=p.lm8uu_len, rotation=(0, 90, 0))
        for x_c, band_l in [(-10.35, 3.3), (0.0, 15.3), (10.35, 3.3)]:
            with Locations((x_c, 0.0, 0.0)):
                Cylinder(radius=p.lm8uu_od / 2, height=band_l, rotation=(0, 90, 0))

        Cylinder(radius=p.rod_sliding_d / 2, height=p.lm8uu_len + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        for i in range(6):
            ang = math.radians(i * 60.0)
            r_c = p.rod_sliding_d / 2 + 0.12
            with Locations((0.0, r_c * math.sin(ang), r_c * math.cos(ang))):
                Cylinder(radius=0.52, height=p.lm8uu_len + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 05a: Carriage Block — Integrated 50 mL Syringe Plunger Driver (NEW!)
# =============================================================================
def make_carriage_block_syringe50(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Drop-in replacement Carriage Block for OneHealth/OneMed 50 mL Syringe:
      - Reuses the exact same lower LM8UU (Y=28 mm) + M3 clamp & middle T8 Brass Nut (Y=64 mm, 4x M3).
      - Upper head (Y_center = 100.0 mm) holds the 50 mL plunger thumb disc inside a captured slot
        (X_local = +24.5..+28.3 mm) so NEMA 23 both PUSHES (0 mL) and PULLS (50 mL+) directly!
      - Forward cantilevered plunger housing is supported by twin 45° side gusset walls (Z=±12.8..±17.5 mm)
        completely clearing the Ø22 mm T8 brass flange & its 4x M3 bolts!
      - Prints STANDING UPRIGHT on Y = 18.0 mm with ZERO supports & maximum axial XY layer strength!
    """
    len_x = 24.0
    x_f = len_x / 2                     # +12.0 mm (T8 Brass Nut flange face)
    x_b = -len_x / 2                    # -12.0 mm
    w_z = 32.0                          # Lower/middle width Z in [-16..+16]
    top_w_z = 48.0                      # Upper plunger housing width Z in [-24..+24] -> generous 1.0 mm rim outside M3 head!
    y_bot = 14.5                        # 4.5 mm clear above 2020 top (Y=10), clears M3 counterbore cleanly!
    y_top = p.y_syringe + 12.0          # 112.0 mm (12 mm above plunger centerline!)
    web_t = 9.5

    # Plunger Housing X coordinates (tuned so car_x=-4.0 -> gap 19.5 mm = TRUE 0 mL; clears End Plate Right by 7.7 mm!)
    x_push_back = 18.0                  # 6.5 mm thick back pushing wall (X = 18.0..24.5)
    x_slot_back = 24.5                  # Plunger thumb back face rests here
    x_slot_front = 24.5 + p.syr_flange_slot_w  # 28.3 mm (3.8 mm wide slot)
    x_pull_front = 32.3                 # 4.0 mm thick front pulling lip (X = 28.3..32.3)

    with BuildPart() as bp:
        # 1. Lower + Middle Carriage Body (X in [-12..+12], Y in [14.5..83], Z in [-16..+16])
        with BuildSketch(Plane.YZ.offset(x_f - web_t)):
            with Locations((0.5 * (y_bot + 83.0), 0.0)):
                RectangleRounded(83.0 - y_bot, w_z, radius=3.5)
        extrude(amount=web_t)

        ext_l = len_x - web_t           # 14.5 mm
        with BuildSketch(Plane.YZ.offset(x_b)):
            with Locations((0.5 * (y_bot + 40.5), 0.0)):
                RectangleRounded(40.5 - y_bot, w_z, radius=3.5)
        extrude(amount=ext_l)

        rib_t = 5.5
        for z_s in (-1.0, 1.0):
            with Locations((x_b + ext_l / 2, 0.5 * (38.0 + 83.0), z_s * (w_z / 2 - rib_t / 2))):
                Box(ext_l, 83.0 - 38.0, rib_t, mode=Mode.ADD)

        with Locations((0.0, 80.0, 0.0)):
            Box(len_x, 6.0, w_z, mode=Mode.ADD)

        # 2. Twin 45° Support-Free Side Gussets (|Z| in [12.5..15.8 mm], growing forward X=12..32.3 from Y=58..81.5)
        #    100% clears Ø22 mm T8 brass flange (|Z|<=11.0 mm) & its 4x M3 bolts!
        gus_in = 12.5
        gus_t = 3.3
        for z_s in (-1.0, 1.0):
            z_off = gus_in if z_s > 0 else -(gus_in + gus_t)
            with BuildSketch(Plane.XY.offset(z_off)):
                Polygon(
                    (x_f - 3.0, 58.0),
                    (x_f, 58.0),
                    (x_pull_front, 81.5),
                    (x_pull_front, 85.0),
                    (x_f - 3.0, 85.0),
                    align=None,
                )
            extrude(amount=gus_t)

        # 3. Upper Plunger Housing starting cleanly at Y=81.5 (Z=±15.8 -> 45° flare to Z=±24.0 at Y=89.7 -> vertical to 112!)
        #    ZERO hanging tabs, 100% self-supporting!
        with BuildSketch(Plane.YZ.offset(x_push_back)):
            Polygon(
                (81.5, -(gus_in + gus_t)),
                (81.5, +(gus_in + gus_t)),
                (89.7, top_w_z / 2),
                (y_top, top_w_z / 2),
                (y_top, -top_w_z / 2),
                (89.7, -top_w_z / 2),
                align=None,
            )
        extrude(amount=x_pull_front - x_push_back)

        # 4. Rear Stiffener Buttress connecting Carriage Body (X=0..19) smoothly into Pushing Wall (Y=80..98)
        with BuildSketch(Plane.XY.offset(-(gus_in + gus_t))):
            Polygon(
                (0.0, 80.0),
                (x_push_back + 1.5, 80.0),
                (x_push_back + 1.5, 98.0),
                (6.0, 83.0),
                (0.0, 83.0),
                align=None,
            )
        extrude(amount=2 * (gus_in + gus_t))

        # 5. Lower LM8UU Bore & Split Clamp (M3 bolt at Y=18.4 mm clears LM8UU OD cleanly!)
        with Locations((0.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.lm8uu_pocket_d / 2, height=len_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 21.0, 0.0)):
            Box(len_x + 4.0, 15.0, 1.5, mode=Mode.SUBTRACT)
        with Locations((-4.5, 18.4, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=w_z + 4.0, mode=Mode.SUBTRACT)
        with Locations((-4.5, 18.4, w_z / 2 - 2.0)):
            Cylinder(radius=p.m3_head_d / 2, height=4.2, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-w_z / 2 - 0.05)):
            with Locations((-4.5, 18.4)):
                RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
        extrude(amount=4.0, mode=Mode.SUBTRACT)

        # 6. Middle T8 Brass Nut Bore + 4x M3 on BCD 16 mm (IDENTICAL to v1.1)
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

        # 7. PLUNGER THUMB DISC SLOT & STEM CUTOUT (All open at top +Y -> 100% zero-support!)
        r_thumb = p.syr_thumb_pocket_w / 2  # 17.0 mm (bottom at Y = 83.0 mm)
        with Locations((0.5 * (x_slot_back + x_slot_front), p.y_syringe, 0.0)):
            Cylinder(radius=r_thumb, height=p.syr_flange_slot_w, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.5 * (x_slot_back + x_slot_front), 0.5 * (p.y_syringe + y_top + 2.0), 0.0)):
            Box(p.syr_flange_slot_w, (y_top + 2.0) - p.y_syringe, p.syr_thumb_pocket_w, mode=Mode.SUBTRACT)

        r_stem = p.syr_stem_cutout_w / 2  # 11.0 mm
        stem_len = (x_pull_front + 1.5) - (x_slot_front - 0.1)
        with Locations((x_slot_front - 0.1 + stem_len / 2, p.y_syringe, 0.0)):
            Cylinder(radius=r_stem, height=stem_len, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((x_slot_front - 0.1 + stem_len / 2, 0.5 * (p.y_syringe + y_top + 2.0), 0.0)):
            Box(stem_len, (y_top + 2.0) - p.y_syringe, p.syr_stem_cutout_w, mode=Mode.SUBTRACT)

        # 8. Top Retaining Cap Mounting Holes (2x M3 @ X=+25.2 mm, Z=±19.8 mm in thick 7.0 mm side walls!)
        x_cap = 25.2
        z_cap = 19.8
        for z_s in (-1.0, 1.0):
            with Locations((x_cap, 105.5, z_s * z_cap)):
                Cylinder(radius=p.m3_clear_d / 2, height=15.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
            with Locations((x_cap, 103.0, z_s * (z_cap + 2.2))):
                Box(p.m3_hex_af + 0.25, 2.75, 8.6, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-Y")
    return asm_part, print_part


# =============================================================================
# PART 05b: Top Plunger Retaining Cap for Carriage (Qty: 1 — NEW!)
# =============================================================================
def make_syringe_plunger_cap(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Top locking bridge cap for 05a_carriage_block_syringe50 (2x M3x16 bolts).
    Captures the 50 mL plunger thumb disc 360° so it cannot ride up during fast push/pull strokes!
    Local origin matches 05a_carriage_block_syringe50 (centered at X=+25.2 mm).
    """
    cap_len = 14.3                      # X in [18.05..32.35]
    cap_w = 48.0
    x_c = 25.2
    y_bot = p.y_syringe + 12.2          # 112.2 mm (0.2 mm crisp seating clearance above Y=112.0!)
    y_top = p.y_syringe + 20.5          # 120.5 mm (4.7 mm arch crown above Ø31.2 mm thumb disc!)
    z_bolt = 19.8

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ.offset(x_c - cap_len / 2)):
            with Locations((0.5 * (y_bot + y_top), 0.0)):
                RectangleRounded(y_top - y_bot, cap_w, radius=2.5)
        extrude(amount=cap_len)

        with Locations((x_c, p.y_syringe, 0.0)):
            Cylinder(radius=16.0, height=cap_len + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        for z_s in (-1.0, 1.0):
            with Locations((x_c, 0.5 * (y_bot + y_top), z_s * z_bolt)):
                Cylinder(radius=p.m3_clear_d / 2, height=(y_top - y_bot) + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
            with Locations((x_c, y_top - 1.5, z_s * z_bolt)):
                Cylinder(radius=p.m3_head_d / 2, height=3.2, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 06a & 06b: Heavy-Duty Ø24mm NEMA 23 Split Couplers (UNCHANGED)
# =============================================================================
def make_coupler_nema23(bore_motor: float, bore_screw: float = 8.20, p: ActuatorParams = P) -> Tuple[Part, Part]:
    length = 25.0
    od = 24.0

    with BuildPart() as bp:
        Cylinder(radius=od / 2, height=length, rotation=(0, 90, 0))

        with Locations((-length / 4 - 0.2, 0.0, 0.0)):
            Cylinder(radius=bore_motor / 2, height=length / 2 + 0.6, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((length / 4 + 0.2, 0.0, 0.0)):
            Cylinder(radius=bore_screw / 2, height=length / 2 + 0.6, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        with Locations((0.0, od / 4 + 1.0, 0.0)):
            Box(length + 2.0, od / 2 + 2.0, 1.5, mode=Mode.SUBTRACT)

        for x_off in (-6.5, 6.5):
            with Locations((x_off, 7.8, 0.0)):
                Cylinder(radius=p.m3_clear_d / 2, height=od + 4.0, mode=Mode.SUBTRACT)
            with Locations((x_off, 7.8, od / 2 - 2.6)):
                Cylinder(radius=p.m3_head_d / 2, height=5.4, mode=Mode.SUBTRACT)
            with BuildSketch(Plane.XY.offset(-od / 2 - 0.05)):
                with Locations((x_off, 7.8)):
                    RegularPolygon(radius=hex_r(p.m3_hex_af), side_count=6)
            extrude(amount=4.8, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 08: 2020 T-Slot Nut for Standard M4 Hex Nut (UNCHANGED)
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
# Existing Hardware Models (30cm 2020 + 20cm Rod/T8 + KFL08 + NEMA 23 + Syringe 50mL)
# =============================================================================
def make_existing_hardware(car_x: float, shaft_d: float = 6.35, p: ActuatorParams = P) -> Dict[str, Tuple[Part, str]]:
    hw: Dict[str, Tuple[Part, str]] = {}

    # 1. 300 mm Aluminium Extrusion 2020: X in [-150.0, +150.0]
    with BuildPart() as prof:
        Box(p.prof_len, 20.0, 20.0)
        for ys, zs, wy, wz in [(9.0, 0, 2.2, 6.0), (-9.0, 0, 2.2, 6.0), (0, 9.0, 6.0, 2.2), (0, -9.0, 6.0, 2.2)]:
            with Locations((0.0, ys, zs)):
                Box(p.prof_len + 2.0, wy, wz, mode=Mode.SUBTRACT)
    hw["hw_profile_2020"] = (prof.part, "#cbd5e1")

    # 2. 200 mm Smooth Guide Rod Ø8mm: X in [-152.0, +48.0]
    with BuildPart() as rod1:
        with Locations((-52.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=4.0, height=p.rod_len, rotation=(0, 90, 0))
    hw["hw_smooth_rod_200mm"] = (rod1.part, "#f1f5f9")

    # 3. 200 mm T8 Lead Screw Ø8mm: X in [-135.5, +64.5]
    with BuildPart() as screw:
        with Locations((-35.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.0, height=p.rod_len, rotation=(0, 90, 0))
    hw["hw_t8_lead_screw_200mm"] = (screw.part, "#e2e8f0")

    # 4. T8 Brass Flange Nut on front of Carriage
    with BuildPart() as nut:
        with Locations((car_x + 12.0 + 1.75, p.y_lead_screw, 0.0)):
            Cylinder(radius=11.0, height=3.5, rotation=(0, 90, 0))
        with Locations((car_x + 12.0 - 4.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=5.05, height=9.0, rotation=(0, 90, 0))
        with Locations((car_x + 10.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.05, height=20.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_t8_brass_nut"] = (nut.part, "#eab308")

    # 5. Pillow Block KFL08 on outer face of End Plate Right (X = +53.0..+65.0)
    kfl_x = p.x_epr_inner + p.plate_t_right
    with BuildPart() as kfl:
        with BuildSketch(Plane.YZ.offset(kfl_x)):
            with Locations((p.y_lead_screw, 0.0)):
                SlotOverall(48.0, 26.0, rotation=90)
        extrude(amount=4.8)
        with Locations((kfl_x + 5.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=10.5, height=11.0, rotation=(0, 90, 0))
            Cylinder(radius=4.05, height=14.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_kfl08"] = (kfl.part, "#64748b")

    # 6. NEMA 23 Stepper Motor mounted on outer face of End Plate Left (X = -159.0)
    mot_face_x = p.x_epl_inner - p.plate_t_left
    m_size, m_len = 57.0, 56.0
    shaft_len = 21.0
    with BuildPart() as mot:
        with Locations((mot_face_x - m_len / 2, p.y_lead_screw, 0.0)):
            Box(m_len, m_size, m_size)
        with Locations((mot_face_x + 0.8, p.y_lead_screw, 0.0)):
            Cylinder(radius=38.1 / 2, height=1.6, rotation=(0, 90, 0))
        with Locations((mot_face_x + shaft_len / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=shaft_d / 2, height=shaft_len, rotation=(0, 90, 0))
    hw["hw_nema23_motor"] = (mot.part, "#334155")

    # 7. OneHealth 50 mL Catheter-Tip Syringe Barrel (Fixed in End Plate Right slot X=+40.5..+43.1 mm)
    x_fl_back = p.x_epr_inner - 5.4     # +40.6 mm (centered in [+40.0..+43.8 mm] slot!)
    x_bar_start = x_fl_back + p.syr_flange_t  # +43.2 mm
    with BuildPart() as bar:
        # Barrel flange (horizontal wings: 54 mm wide in Z, 34 mm tall in Y, 2.6 mm thick in X)
        with BuildSketch(Plane.YZ.offset(x_fl_back)):
            with Locations((p.y_syringe, 0.0)):
                SlotOverall(p.syr_barrel_flange_span, 20.0, rotation=90)
        extrude(amount=p.syr_flange_t)
        with Locations((x_fl_back + p.syr_flange_t / 2, p.y_syringe, 0.0)):
            Cylinder(radius=17.0, height=p.syr_flange_t, rotation=(0, 90, 0))
        # Hollow cylindrical barrel (OD 31.2 mm, ID 28.4 mm, length 118 mm)
        with Locations((x_bar_start + p.syr_barrel_len / 2, p.y_syringe, 0.0)):
            Cylinder(radius=p.syr_barrel_od / 2, height=p.syr_barrel_len, rotation=(0, 90, 0))
        with Locations((x_bar_start + (p.syr_barrel_len - 2.0) / 2 - 2.0, p.y_syringe, 0.0)):
            Cylinder(radius=28.3 / 2, height=p.syr_barrel_len + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        # Front conical catheter tip nozzle (28 mm long)
        with Locations((x_bar_start + p.syr_barrel_len + 14.0, p.y_syringe, 0.0)):
            Cylinder(radius=3.5, height=28.0, rotation=(0, 90, 0))
    hw["hw_syringe_50ml_barrel"] = (bar.part, "#e2e8f0")

    # 8. OneHealth 50 mL Syringe Plunger (Locked in Carriage slot X = car_x + 25.1..27.7 mm)
    x_thumb_back = car_x + 25.1         # Centered inside [+24.5..+28.3 mm] slot!
    # At car_x = -4.0 (0 mL): x_thumb_back = +21.1 mm; rubber stopper front = +158.0 mm (right inside barrel front +159.2!)
    plunger_stem_len = 123.0            # +21.1 + 2.6 + 123.0 = +146.7 mm -> stopper +146.7..+158.7 mm!
    with BuildPart() as plg:
        # Thumb disc (Ø31.2 mm x 2.6 mm)
        with Locations((x_thumb_back + p.syr_flange_t / 2, p.y_syringe, 0.0)):
            Cylinder(radius=p.syr_thumb_d / 2, height=p.syr_flange_t, rotation=(0, 90, 0))
        # Narrow neck behind thumb disc (16 mm cross, 14 mm long -> passes cleanly through 22 mm front lip!)
        with Locations((x_thumb_back + p.syr_flange_t + 7.0, p.y_syringe, 0.0)):
            Box(14.0, 16.0, 2.2)
            Box(14.0, 2.2, 16.0)
        # Main cross-rib stem (24 mm cross inside barrel)
        with Locations((x_thumb_back + p.syr_flange_t + 14.0 + (plunger_stem_len - 14.0) / 2, p.y_syringe, 0.0)):
            Box(plunger_stem_len - 14.0, 24.0, 2.2)
            Box(plunger_stem_len - 14.0, 2.2, 24.0)
        # Rubber stopper piston (Ø27.8 mm x 12 mm -> clears Ø28.3 mm barrel ID in CAD boolean check!)
        with Locations((x_thumb_back + p.syr_flange_t + plunger_stem_len + 6.0, p.y_syringe, 0.0)):
            Cylinder(radius=27.8 / 2, height=12.0, rotation=(0, 90, 0))
    hw["hw_syringe_50ml_plunger"] = (plg.part, "#475569")

    return hw


def assemble_printed_parts(
    car_x: float,
    epl_asm: Part,
    epr_asm: Part,
    bar_clamp_asm: Part,
    sk8_asm: Part,
    lm_asm: Part,
    car_asm: Part,
    plg_cap_asm: Part,
    coup_asm: Part,
    p: ActuatorParams = P,
) -> Dict[str, Tuple[Part, str]]:
    return {
        "printed_end_plate_left": (Pos(p.x_epl_inner, 0.0, 0.0) * epl_asm, "#0284c7"),
        "printed_end_plate_right": (Pos(p.x_epr_inner, 0.0, 0.0) * epr_asm, "#0284c7"),
        "printed_barrel_clamp": (Pos(p.x_epr_inner, 0.0, 0.0) * bar_clamp_asm, "#38bdf8"),
        "printed_sk8_left": (Pos(p.x_sk8_left, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_sk8_right": (Pos(p.x_sk8_right, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_lm8uu_carriage": (Pos(car_x, p.y_guide_rod, 0.0) * lm_asm, "#f59e0b"),
        "printed_carriage_block": (Pos(car_x, 0.0, 0.0) * car_asm, "#06b6d4"),
        "printed_plunger_cap": (Pos(car_x, 0.0, 0.0) * plg_cap_asm, "#14b8a6"),
        "printed_coupler": (Pos(p.x_coupler, p.y_lead_screw, 0.0) * coup_asm, "#38bdf8"),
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

    # Remove obsolete rod-piston STL/STEP files so stl/ and step/ stay clean & unambiguous
    for old_id in ["02_end_plate_right", "05_carriage_block_8mm", "07_piston_head_8mm"]:
        for folder, ext in [(STL_DIR, ".stl"), (STEP_DIR, ".step")]:
            old_file = folder / f"{old_id}{ext}"
            if old_file.exists():
                old_file.unlink()
                print(f"  [CLEAN] Removed obsolete {old_file.name}")

    epl23_asm, epl23_print = make_end_plate_left_nema23()
    epr50_asm, epr50_print = make_end_plate_right_syringe50()
    bclamp_asm, bclamp_print = make_syringe_barrel_clamp()
    sk8_asm, sk8_print = make_sk8_2020()
    lm_asm, lm_print = make_lm8uu_bushing()
    car50_asm, car50_print = make_carriage_block_syringe50()
    pcap_asm, pcap_print = make_syringe_plunger_cap()
    coup635_asm, coup635_print = make_coupler_nema23(6.55, P.rod_clamp_d)
    coup8_asm, coup8_print = make_coupler_nema23(8.20, P.rod_clamp_d)
    tnut_m4_print = make_tnut_2020_m4()

    catalog = [
        {
            "id": "01_end_plate_left_nema23",
            "name": "End Plate Kiri — Reinforced NEMA 23",
            "qty": 1,
            "required": True,
            "upgrade_part": False,
            "part": epl23_print,
            "desc": "Pelat dudukan khusus NEMA 23 tebal 9 mm (62×108 mm, pilot Ø38.6 mm, 4× lubang M5 jarak 47.14 mm) — tidak perlu cetak ulang jika sudah punya.",
        },
        {
            "id": "02a_end_plate_right_syringe50",
            "name": "End Plate Kanan — Housing Syringe 50 mL + KFL08 [BARU]",
            "qty": 1,
            "required": True,
            "upgrade_part": True,
            "part": epr50_print,
            "desc": "CETAK ULANG: End Plate Kanan berpenyangga depan ke profil 2020 dengan cradle tanam tabung Syringe 50 mL (Ø32.2 mm) + slot pengunci sayap tabung + dudukan KFL08.",
        },
        {
            "id": "02b_syringe_barrel_clamp",
            "name": "Penjepit Atas Tabung Syringe 50 mL [BARU]",
            "qty": 1,
            "required": True,
            "upgrade_part": True,
            "part": bclamp_print,
            "desc": "BARU: Tutup penjepit atas untuk 02a_end_plate_right_syringe50 (2× baut M3×16 mm + 2× mur M3) agar tabung syringe 50 mL (Ø30–32 mm) terjepit rapat anti-goyang.",
        },
        {
            "id": "03_sk8_shaft_support_2020",
            "name": "SK8-2020 Shaft Support Ø8mm (3D Print)",
            "qty": 2,
            "required": True,
            "upgrade_part": False,
            "part": sk8_print,
            "desc": "Penyangga kedua ujung Smooth Rod bawah Ø8 mm ke alur T-slot Profil 2020 — tidak perlu cetak ulang jika sudah punya.",
        },
        {
            "id": "04_lm8uu_bushing_8mm",
            "name": "Linear Bushing LM8UU Ø8mm (Carriage Bawah)",
            "qty": 1,
            "required": True,
            "upgrade_part": False,
            "part": lm_print,
            "desc": "Bushing geser linear 1× di bagian bawah Carriage Block — tidak perlu cetak ulang jika sudah punya.",
        },
        {
            "id": "05a_carriage_block_syringe50",
            "name": "Carriage Block — Driver Plunger Syringe 50 mL [BARU]",
            "qty": 1,
            "required": True,
            "upgrade_part": True,
            "part": car50_print,
            "desc": "CETAK ULANG: Carriage Block dengan slot pendorong & penarik piringan plunger Syringe 50 mL (langkah penuh 0–50 mL), memakai ulang LM8UU & T8 Brass Nut yang ada.",
        },
        {
            "id": "05b_syringe_plunger_cap",
            "name": "Tutup Pengunci Plunger Syringe 50 mL [BARU]",
            "qty": 1,
            "required": True,
            "upgrade_part": True,
            "part": pcap_print,
            "desc": "BARU: Tutup pengunci atas untuk 05a_carriage_block_syringe50 (2× baut M3×16 mm + 2× mur M3) agar piringan plunger terkunci 360° tidak terangkat saat dorong/tarik.",
        },
        {
            "id": "06a_coupler_6p35_to_8mm_nema23",
            "name": "Heavy-Duty Coupler NEMA 23 (6.35mm → 8mm)",
            "qty": 1,
            "required": True,
            "upgrade_part": False,
            "part": coup635_print,
            "desc": "Coupler penguat Ø24 mm untuk poros NEMA 23 standar 6.35 mm — tidak perlu cetak ulang jika sudah punya.",
        },
        {
            "id": "06b_coupler_8_to_8mm_nema23",
            "name": "Heavy-Duty Coupler NEMA 23 (8mm → 8mm)",
            "qty": 1,
            "required": False,
            "upgrade_part": False,
            "part": coup8_print,
            "desc": "Opsional bila poros NEMA 23 berdiameter Ø8.0 mm.",
        },
        {
            "id": "08_tnut_2020_m4",
            "name": "T-Nut Profil 2020 (untuk Mur M4 Standar)",
            "qty": 8,
            "required": True,
            "upgrade_part": False,
            "part": tnut_m4_print,
            "desc": "Mur T-slot 2020 hasil 3D print (isi mur segi enam M4) — tidak perlu cetak ulang jika sudah punya.",
        },
    ]

    summary_rows = []
    print("=== Exporting & Validating NEMA 23 + Syringe 50 mL Printable 3D Parts ===")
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
            "upgrade_part": item["upgrade_part"],
            "desc": item["desc"],
            "size_mm": [round(float(d), 2) for d in dims],
            "volume_cm3": round(float(mesh.volume) / 1000.0, 2),
            "est_filament_g": round(float(mesh.volume) / 1000.0 * 1.24 * 0.55, 1),
            "triangles": int(len(mesh.faces)),
            "watertight": True,
        }
        summary_rows.append(info)
        tag = "[UPGRADE]" if item["upgrade_part"] else "[KEEP]   "
        print(
            f"  [OK] {tag} {pid}.stl | bed {dims[0]:.1f} x {dims[1]:.1f} x H {dims[2]:.1f} mm | "
            f"~{info['est_filament_g']}g | watertight=True"
        )

    print("\n=== Verifying Zero Collisions Across Full 0-50 mL Syringe Stroke ===")
    total_hits = 0
    for label, cx in [
        ("0 mL Full Push", P.x_car_0ml),
        ("25 mL Mid-Stroke", P.x_car_25ml),
        ("50 mL Full Draw", P.x_car_50ml),
        ("Max Mechanical Retract", P.x_car_min),
    ]:
        hw = make_existing_hardware(cx, 6.35, P)
        pr = assemble_printed_parts(cx, epl23_asm, epr50_asm, bclamp_asm, sk8_asm, lm_asm, car50_asm, pcap_asm, coup635_asm, P)
        total_hits += check_collisions({**hw, **pr}, f"Syringe50-6.35mm {label}")

    hw8 = make_existing_hardware(P.x_car_25ml, 8.0, P)
    pr8 = assemble_printed_parts(P.x_car_25ml, epl23_asm, epr50_asm, bclamp_asm, sk8_asm, lm_asm, car50_asm, pcap_asm, coup8_asm, P)
    total_hits += check_collisions({**hw8, **pr8}, "Syringe50-8mm Mid 25 mL")
    assert total_hits == 0, f"Found {total_hits} collisions!"

    asm_dir = VIEWER_MODELS_DIR / "assembly_parts"
    asm_dir.mkdir(parents=True, exist_ok=True)
    for old_asm in asm_dir.glob("*.stl"):
        old_asm.unlink()

    viewer_stls = {
        "epl_nema23": epl23_asm,
        "epr_syringe50": epr50_asm,
        "barrel_clamp": bclamp_asm,
        "sk8": sk8_asm,
        "lm8uu": lm_asm,
        "carriage_syringe50": car50_asm,
        "plunger_cap": pcap_asm,
        "coupler_6p35": coup635_asm,
        "coupler_8": coup8_asm,
    }
    for k, vpart in viewer_stls.items():
        export_stl(vpart, str(asm_dir / f"{k}.stl"), tolerance=0.03, angular_tolerance=0.12)

    mid_all = {
        **make_existing_hardware(P.x_car_25ml, 6.35, P),
        **assemble_printed_parts(P.x_car_25ml, epl23_asm, epr50_asm, bclamp_asm, sk8_asm, lm_asm, car50_asm, pcap_asm, coup635_asm, P),
    }
    manifest_asm = []
    for name, (apart, color) in mid_all.items():
        export_stl(apart, str(asm_dir / f"full_{name}.stl"), tolerance=0.04, angular_tolerance=0.15)
        manifest_asm.append({"name": f"full_{name}", "color": color, "is_printed": name.startswith("printed_")})

    with open(VIEWER_MODELS_DIR / "catalog.json", "w", encoding="utf-8") as fp:
        json.dump({"parts": summary_rows, "assembly": manifest_asm}, fp, indent=2, ensure_ascii=False)

    print("\nAll NEMA 23 + Syringe 50 mL STL, STEP, and 3D Viewer models built & verified with ZERO collisions!")


if __name__ == "__main__":
    main()

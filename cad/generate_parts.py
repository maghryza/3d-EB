#!/usr/bin/env python3
"""
Parametric 3D CAD Generator for DIY Biomedical Linear Actuator / Piston (3d-EB)
===============================================================================
Generates print-ready STL files (pre-oriented flat on Z=0 for FDM 3D printing),
editable STEP files, and assembly GLB/STL preview models.

All main shafts & bores are standardized to 8.0 mm diameter:
  - Lower linear guide smooth rod: Ø8.0 mm (supported by 2x SK8 + 1x LM8UU)
  - Middle drive screw: T8x8 trapezoidal lead screw Ø8.0 mm (KFL08 + T8 brass nut)
  - Upper piston push rod: Ø8.0 mm smooth rod (clamped in Carriage, guided through
    End Plate Right via printed Ø8mm->Ø15mm sleeve bushing or optional 2nd LM8UU)

Coordinate convention in Assembly space (mm):
  - X: Axial stroke direction (2020 profile from X=0 to X=250)
  - Y: Vertical height (center of 2020 profile at Y=0; top face at Y=+10)
       * Y =  37.0 mm : Ø8mm Guide Smooth Rod axis (SK8 base at Y=+17.0 mm)
       * Y =  72.0 mm : Ø8mm T8 Lead Screw / NEMA 17 / KFL08 axis
       * Y =  98.0 mm : Ø8mm Piston Push Rod axis
  - Z: Lateral width (center of 2020 profile at Z=0; side faces at Z=±10)

Note on build123d Plane.YZ:
  - x_dir = +Y, y_dir = +Z, z_dir = +X  --> Sketch coords are (Y, Z), extrude is +X!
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
    # 2020 T-slot Aluminium Extrusion
    prof_size: float = 20.0
    prof_len: float = 250.0
    prof_clearance: float = 20.35       # Slip-fit channel width for 2020 profile
    tslot_tongue_w: float = 5.60        # Fits 6.0mm T-slot mouth with 0.2mm side clearance
    tslot_tongue_h: float = 1.40        # Enters 1.8mm lip cleanly without bottoming

    # Vertical Axis Heights (from center of 2020 profile at Y=0)
    y_sk8_base: float = 17.0            # Top of 2020 (+10) + 7mm SK8 adapter deck
    y_guide_rod: float = 37.0           # y_sk8_base (17) + SK8 center height (20)
    y_lead_screw: float = 72.0          # T8 lead screw, NEMA 17 shaft, KFL08 center
    y_piston_rod: float = 98.0          # Upper Ø8mm piston push rod axis

    # All-8mm Shaft & Bore Clearances (tuned for standard 0.4mm nozzle FDM)
    rod_nominal_d: float = 8.00
    rod_clamp_bore_d: float = 8.20      # Snug slip-fit before tightening split clamp
    rod_sliding_bore_d: float = 8.35    # Smooth low-friction sliding clearance in bushing
    rod_passthrough_d: float = 8.70     # Non-contact clearance hole in end plates

    # LM8UU Linear Bearing (8 x 15 x 24 mm)
    lm8uu_od_bore: float = 15.25        # Slip-fit before split-clamp tightening
    lm8uu_len: float = 24.00

    # T8 Brass Flange Nut (Boss OD 10.2, Flange OD 22, 4x M3 on BCD 16.0)
    t8_boss_bore_d: float = 10.60
    t8_flange_od: float = 22.00
    t8_bcd: float = 16.00

    # KFL08 Pillow Block Flange Bearing (2-bolt oval flange, 8mm bore)
    kfl08_center_clear_d: float = 16.50 # Clears T8 screw & rotating KFL08 inner collar
    kfl08_hole_cc_min: float = 35.80    # Slotted to fit both 36.5mm and 37.0mm KFL08
    kfl08_hole_cc_max: float = 37.40
    kfl08_slot_w: float = 5.20          # Fits M4 or M5 bolts

    # SK8 Shaft Support (Base 42x14mm, 2x M5 holes at 32.0mm spacing)
    sk8_hole_cc: float = 32.00
    sk8_bolt_d: float = 5.30            # Fits M5 or M4 bolts

    # NEMA 17 Stepper Motor (42.3x42.3mm, pilot Ø22mm, 4x M3 on 31.0x31.0mm)
    nema17_pilot_d: float = 23.00
    nema17_bolt_spacing: float = 31.00

    # Fastener Clearances (FDM)
    m3_clear_d: float = 3.40
    m3_head_d: float = 6.50
    m3_hex_af: float = 5.75             # Across-flats for M3 hex nut (5.5mm nominal)
    m4_clear_d: float = 4.40
    m4_hex_af: float = 7.25             # Across-flats for M4 hex nut (7.0mm nominal)
    m5_clear_d: float = 5.40
    m5_head_d: float = 9.80
    m5_hex_af: float = 8.25             # Across-flats for M5 hex nut (8.0mm nominal)


P = ActuatorParams()


def hex_circumradius(across_flats: float) -> float:
    """Convert hex nut across-flats (AF) to circumscribed radius."""
    return across_flats / math.sqrt(3.0)


def place_on_print_bed(part: Part) -> Part:
    """Translate a part so its XY center is at (0,0) and minimum Z is exactly 0.0."""
    bb = part.bounding_box()
    cx = 0.5 * (bb.min.X + bb.max.X)
    cy = 0.5 * (bb.min.Y + bb.max.Y)
    z_min = bb.min.Z
    return Pos(-cx, -cy, -z_min) * part


def orient_face_to_bed(part: Part, normal_axis: str) -> Part:
    """
    Rotate an assembly-space part so the specified outward face normal points to -Z
    (resting flat on Z=0 print bed), and its opposite side grows toward +Z!
      - normal_axis == '-X': face at X_min lies on Z=0, +X grows upward (+Z)
      - normal_axis == '+X': face at X_max lies on Z=0, -X grows upward (+Z)
      - normal_axis == '-Y': face at Y_min lies on Z=0, +Y grows upward (+Z)
    """
    if normal_axis == "-X":
        # Need +X -> +Z: around Y by -90° maps (1,0,0) -> (0,0,1)!
        # Let's verify: R_y(theta) * [x,0,z] = [x cos + z sin, 0, -x sin + z cos]
        # For theta = -90°: cos=0, sin=-1 -> -x(-1) = +x! YES!
        return place_on_print_bed(Rot(0, -90, 0) * part)
    elif normal_axis == "+X":
        # For theta = +90°: -x(+1) = -x, so +X maps to -Z (bottom on bed) and -X maps to +Z (up)!
        return place_on_print_bed(Rot(0, 90, 0) * part)
    elif normal_axis == "-Y":
        # R_x(+90°) maps (0, y, z) -> (0, -z, +y), so +Y maps to +Z and -Y maps to -Z!
        return place_on_print_bed(Rot(90, 0, 0) * part)
    raise ValueError(f"Unsupported normal_axis={normal_axis}")


# =============================================================================
# PART 01: SK8-to-2020 Saddle Adapter (Qty: 2)
# =============================================================================
def make_sk8_adapter(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Bridges the 42mm-wide SK8 shaft support (32mm bolt spacing) onto a 20mm-wide
    2020 T-slot aluminium extrusion.
    Assembly dimensions: X = 18.0mm, Y in [+2.0, +17.0] (15.0mm), Z in [-22.0, +22.0] (44.0mm).
    """
    length_x = 18.0
    width_z = 44.0
    y_top = p.y_sk8_base       # +17.0
    y_bot = 2.0                # Hugs upper 8mm of 2020 side faces (Y=+2..+10)
    height_y = y_top - y_bot   # 15.0 mm

    with BuildPart() as bp:
        # On Plane.YZ: sketch coords are (Y, Z), extrude along +X
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_top + y_bot), 0.0)):
                RectangleRounded(height_y, width_z, radius=2.0)
        extrude(amount=length_x / 2, both=True)

        # Cut the 2020 profile channel (Z in [-10.175, +10.175], Y from bottom up to +10.0)
        chan_h = 10.0 - y_bot + 1.0
        with Locations((0.0, 10.0 - chan_h / 2, 0.0)):
            Box(length_x + 2.0, chan_h, p.prof_clearance, mode=Mode.SUBTRACT)

        # Top T-slot alignment tongue protruding down from Y=+10.0 into top slot
        with Locations((0.0, 10.0 - p.tslot_tongue_h / 2, 0.0)):
            Box(length_x, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        # 2x Center bolt holes to 2020 top T-slot (X = ±4.8mm), deeply counterbored below Y=+17.0
        for x_off in (-4.8, 4.8):
            with Locations((x_off, 0.5 * (y_top + 8.0), 0.0)):
                Cylinder(
                    radius=p.m5_clear_d / 2,
                    height=14.0,
                    rotation=(90, 0, 0),
                    mode=Mode.SUBTRACT,
                )
            cb_depth = 4.4
            with Locations((x_off, y_top - cb_depth / 2 + 0.05, 0.0)):
                Cylinder(
                    radius=p.m5_head_d / 2,
                    height=cb_depth + 0.1,
                    rotation=(90, 0, 0),
                    mode=Mode.SUBTRACT,
                )

        # 2x SK8 wing mounting holes at Z = ±16.0mm + bottom M5 hex nut traps (Y = y_bot..y_bot+4.5)
        nut_plane = Plane(origin=(0.0, y_bot - 0.05, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
        for z_off in (-p.sk8_hole_cc / 2, p.sk8_hole_cc / 2):
            with Locations((0.0, 0.5 * (y_top + y_bot), z_off)):
                Cylinder(
                    radius=p.sk8_bolt_d / 2,
                    height=height_y + 2.0,
                    rotation=(90, 0, 0),
                    mode=Mode.SUBTRACT,
                )
            with BuildSketch(nut_plane):
                with Locations((0.0, z_off)):  # y_dir of nut_plane = z_dir x x_dir = (0,1,0)x(1,0,0) = (0,0,-1); symmetric ±z_off!
                    RegularPolygon(radius=hex_circumradius(p.m5_hex_af), side_count=6)
            extrude(amount=4.55, mode=Mode.SUBTRACT)

    asm_part = bp.part
    bb = asm_part.bounding_box()
    assert abs(bb.size.X - 18.0) < 0.1 and abs(bb.size.Y - 15.0) < 0.1 and abs(bb.size.Z - 44.0) < 0.1, f"SK8 adapter bad dims: {bb.size}"
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 02: End Plate Left — NEMA 17 Motor Mount & 2020 End Saddle (Qty: 1)
# =============================================================================
def make_end_plate_left(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Mounts flush against the left end of the 2020 profile (X=0).
    Main plate spans X = [-8.0, 0.0], saddle collar wraps 2020 over X = [0.0, +22.0].
    Assembly dimensions: X = 30.0mm, Y = 111.0mm (-16..+95), Z = 52.0mm (-26..+26).
    """
    plate_t = 8.0
    plate_w = 52.0
    y_min = -16.0
    y_max = 95.0
    plate_h = y_max - y_min
    collar_len = 22.0
    gusset_t = 6.5

    with BuildPart() as bp:
        # 1. Main vertical plate: X in [-8.0, 0.0]; on Plane.YZ coords are (Y, Z)
        with BuildSketch(Plane.YZ.offset(-plate_t)):
            with Locations((0.5 * (y_min + y_max), 0.0)):
                RectangleRounded(plate_h, plate_w, radius=5.0)
        extrude(amount=plate_t)

        # 2. U-Saddle Collar wrapping Left, Right, and Bottom of 2020 profile (X in [0, +22])
        saddle_outer_w = 33.0
        saddle_y_top = 10.0
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_min + saddle_y_top), 0.0)):
                RectangleRounded(saddle_y_top - y_min, saddle_outer_w, radius=3.0)
        extrude(amount=collar_len)

        # 3. Dual Triangular Gusset Ribs on outer edges (Z = ±(plate_w/2 - gusset_t/2 - 2.0))
        z_gusset = plate_w / 2 - gusset_t / 2 - 2.0
        for z_sign in (-1.0, 1.0):
            pl = Plane.XY.offset(z_sign * z_gusset - gusset_t / 2)
            with BuildSketch(pl):
                Polygon(
                    (0.0, saddle_y_top - 2.0),
                    (collar_len, saddle_y_top - 2.0),
                    (0.0, 68.0),
                    align=None,
                )
            extrude(amount=gusset_t)

        # 4. Cut the 2020 profile pocket inside the collar (X in [0, collar_len+1], open top)
        pocket_h = 25.0  # cuts from Y = -10.175 up through Y = +14.825
        with Locations((collar_len / 2 + 0.5, -p.prof_clearance / 2 + pocket_h / 2, 0.0)):
            Box(collar_len + 1.0, pocket_h, p.prof_clearance, mode=Mode.SUBTRACT)

        # Left & right T-slot alignment tongues inside saddle (at Y=0, Z=±10)
        for z_sign in (-1.0, 1.0):
            z_center = z_sign * (p.prof_clearance / 2 - p.tslot_tongue_h / 2)
            with Locations((collar_len / 2, 0.0, z_center)):
                Box(collar_len, p.tslot_tongue_w, p.tslot_tongue_h, mode=Mode.ADD)
        # Bottom T-slot alignment tongue (at Z=0, Y=-10)
        y_tongue = -p.prof_clearance / 2 + p.tslot_tongue_h / 2
        with Locations((collar_len / 2, y_tongue, 0.0)):
            Box(collar_len, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        # 5. Fastener holes for 2020 profile:
        #    (a) M5 end-bolt through main plate at (Y=0, Z=0) + outer counterbore
        with Locations((-plate_t / 2, 0.0, 0.0)):
            Cylinder(radius=p.m5_clear_d / 2, height=plate_t + 2.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((-plate_t + 1.5, 0.0, 0.0)):
            Cylinder(radius=p.m5_head_d / 2, height=3.2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        #    (b) Side T-slot clamping holes along Z through saddle walls at X=+11mm, Y=0
        with Locations((11.0, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=saddle_outer_w + 4.0, mode=Mode.SUBTRACT)

        # 6. Ø8mm Smooth Rod Pass-Through Hole at Y = 37.0mm, Z = 0.0mm
        with Locations((-plate_t / 2, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_passthrough_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 7. NEMA 17 Stepper Motor Mount at Y = 72.0mm, Z = 0.0mm
        with Locations((-plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.nema17_pilot_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        half_sp = p.nema17_bolt_spacing / 2
        for dy in (-half_sp, half_sp):
            for dz in (-half_sp, half_sp):
                with Locations((-plate_t / 2, p.y_lead_screw + dy, dz)):
                    Cylinder(radius=p.m3_clear_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
                with Locations((-1.25, p.y_lead_screw + dy, dz)):
                    Cylinder(radius=p.m3_head_d / 2, height=2.6, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    bb = asm_part.bounding_box()
    assert abs(bb.size.X - 30.0) < 0.1 and abs(bb.size.Y - 111.0) < 0.1 and abs(bb.size.Z - 52.0) < 0.1, f"EPL bad dims: {bb.size}"
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 03: End Plate Right — Sliding 2020 Saddle + KFL08 + Ø8mm Piston Guide
# =============================================================================
def make_end_plate_right(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Sliding pass-through mount along the 2020 profile.
    Outer flat KFL08 face at X = +8.0 mm; saddle & 24mm Piston Guide Boss extend to X = -16.0 mm.
    Assembly dimensions: X = 24.0mm, Y ~ 132.5mm (-16..+116.5), Z = 54.0mm (-27..+27).
    """
    plate_t = 8.0
    plate_w = 54.0
    y_min = -16.0
    y_max = 111.0
    plate_h = y_max - y_min
    inward_len = 16.0
    gusset_t = 6.5

    with BuildPart() as bp:
        # 1. Main vertical plate: X in [0.0, +8.0] (outer face at X=+8.0 is 100% flat!)
        with BuildSketch(Plane.YZ):
            with Locations((0.5 * (y_min + y_max), 0.0)):
                RectangleRounded(plate_h, plate_w, radius=5.5)
        extrude(amount=plate_t)

        # 2. Pass-Through U-Saddle Collar extending inward: X in [-16.0, 0.0]
        saddle_outer_w = 33.0
        saddle_y_top = 10.0
        with BuildSketch(Plane.YZ.offset(-inward_len)):
            with Locations((0.5 * (y_min + saddle_y_top), 0.0)):
                RectangleRounded(saddle_y_top - y_min, saddle_outer_w, radius=3.0)
        extrude(amount=inward_len)

        # 3. Extended Upper Piston Guide Boss (X in [-16.0, 0.0] at Y = 98.0mm, total length 24mm)
        boss_od = 24.0
        with Locations((-inward_len / 2, p.y_piston_rod, 0.0)):
            Cylinder(radius=boss_od / 2, height=inward_len, rotation=(0, 90, 0), mode=Mode.ADD)
        with Locations((-inward_len / 2, p.y_piston_rod - 6.0, 0.0)):
            Box(inward_len, 10.0, 18.0, mode=Mode.ADD)

        # 4. Dual Triangular Gusset Ribs on left/right edges (X in [-16.0, 0.0])
        z_gusset = plate_w / 2 - gusset_t / 2 - 2.5
        for z_sign in (-1.0, 1.0):
            pl = Plane.XY.offset(z_sign * z_gusset - gusset_t / 2)
            with BuildSketch(pl):
                Polygon(
                    (0.0, saddle_y_top - 2.0),
                    (-inward_len, saddle_y_top - 2.0),
                    (0.0, 92.0),
                    align=None,
                )
            extrude(amount=gusset_t)

        # 5. Cut FULL PASS-THROUGH 2020 Profile Tunnel (open top above Y=+10 on inward collar too?
        #    Wait: keep open top on inward collar and clean 20.35x20.35 pass-through through main plate!)
        total_x = inward_len + plate_t + 4.0
        x_mid = 0.5 * (plate_t - inward_len)
        with Locations((x_mid, 0.0, 0.0)):
            Box(total_x, p.prof_clearance, p.prof_clearance, mode=Mode.SUBTRACT)

        span_x = inward_len + plate_t
        for z_sign in (-1.0, 1.0):
            z_c = z_sign * (p.prof_clearance / 2 - p.tslot_tongue_h / 2)
            with Locations((x_mid, 0.0, z_c)):
                Box(span_x, p.tslot_tongue_w, p.tslot_tongue_h, mode=Mode.ADD)
        y_c = -p.prof_clearance / 2 + p.tslot_tongue_h / 2
        with Locations((x_mid, y_c, 0.0)):
            Box(span_x, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        # Side T-slot locking bolt holes (M4) at X = -8.0mm, Y = 0.0mm
        with Locations((-8.0, 0.0, 0.0)):
            Cylinder(radius=p.m4_clear_d / 2, height=saddle_outer_w + 4.0, mode=Mode.SUBTRACT)

        # 6. Ø8mm Guide Smooth Rod Pass-Through Hole at Y = 37.0mm, Z = 0.0mm
        with Locations((plate_t / 2, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.rod_passthrough_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 7. KFL08 Horizontal Flange Bearing Mount at Y = 72.0mm
        with Locations((plate_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.kfl08_center_clear_d / 2, height=plate_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # 2x Horizontal slotted bolt holes along Z at Y = 72.0mm, Z = ±18.30mm
        # On Plane.YZ: x_sketch = Y, y_sketch = Z! Rotate SlotOverall by 90° so long slot axis is along Z!
        slot_cc_mid = 0.25 * (p.kfl08_hole_cc_min + p.kfl08_hole_cc_max)
        slot_overall_z = (p.kfl08_hole_cc_max - p.kfl08_hole_cc_min) / 2 + p.kfl08_slot_w
        for z_sign in (-1.0, 1.0):
            with BuildSketch(Plane.YZ.offset(-0.5)):
                with Locations((p.y_lead_screw, z_sign * slot_cc_mid)):
                    SlotOverall(slot_overall_z, p.kfl08_slot_w, rotation=90)
            extrude(amount=plate_t + 1.0, mode=Mode.SUBTRACT)

        # 8. Upper Piston Guide Bore at Y = 98.0mm (Ø15.25mm through-bore for 07_bushing_sleeve_8mm OR LM8UU)
        with Locations((x_mid, p.y_piston_rod, 0.0)):
            Cylinder(radius=p.lm8uu_od_bore / 2, height=total_x, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        # Pinch ears spanning full X in [-16.0, +8.0] so they rest 100% flat on Z=0 print bed!
        with Locations((x_mid, p.y_piston_rod + 13.0, 0.0)):
            Box(inward_len + plate_t, 9.5, 14.0, mode=Mode.ADD)
        # Top split-clamp slit across boss & ears
        with Locations((x_mid, p.y_piston_rod + 10.5, 0.0)):
            Box(total_x, 21.0, 1.6, mode=Mode.SUBTRACT)
        # M3 pinch bolt hole along Z + M3 hex nut trap on -Z ear
        with Locations((-6.0, p.y_piston_rod + 13.2, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=20.0, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-7.05)):
            with Locations((-6.0, p.y_piston_rod + 13.2)):
                RegularPolygon(radius=hex_circumradius(p.m3_hex_af), side_count=6)
        extrude(amount=2.6, mode=Mode.SUBTRACT)

    asm_part = bp.part
    bb = asm_part.bounding_box()
    assert abs(bb.size.X - 24.0) < 0.1 and abs(bb.size.Z - 54.0) < 0.1, f"EPR bad dims: {bb.size}"
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 04: Carriage Block — All-8mm Connector (LM8UU + T8 Nut + Ø8mm Piston Rod)
# =============================================================================
def make_carriage_block(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Connects LM8UU (Y=37.0), T8 Brass Nut (Y=72.0), and Ø8.0mm Piston Rod (Y=98.0).
    Assembly dimensions: X = 25.0mm (-12.5..+12.5), Y = 95.0mm (18.5..113.5), Z = 34.0mm (-17..+17).
    Front face (X = +12.5mm) is 100% flat across all 3 zones -> prints flat on Z=0 with 0 supports!
    """
    len_x = 25.0
    x_front = len_x / 2     # +12.5
    x_back = -len_x / 2     # -12.5
    body_w = 34.0
    mid_web_t = 10.0

    y_bot = 25.0
    y_top_main = 106.5

    with BuildPart() as bp:
        # 1. Front full-height plate: X in [+2.5, +12.5]; Plane.YZ coords are (Y, Z)
        with BuildSketch(Plane.YZ.offset(x_front - mid_web_t)):
            with Locations((0.5 * (y_bot + y_top_main), 0.0)):
                RectangleRounded(y_top_main - y_bot, body_w, radius=4.5)
        extrude(amount=mid_web_t)

        # 2. Rear lower block for full 25mm LM8UU housing (X in [-12.5, +2.5], Y in [25.0, 49.0], Z=28.0)
        ext_len = len_x - mid_web_t
        with BuildSketch(Plane.YZ.offset(x_back)):
            with Locations((37.0, 0.0)):
                RectangleRounded(24.0, 28.0, radius=4.0)
        extrude(amount=ext_len)

        # 3. Rear upper block for full 25mm Ø8mm Piston Rod clamp (X in [-12.5, +2.5], Y in [88.5, 106.5], Z=22.0)
        with BuildSketch(Plane.YZ.offset(x_back)):
            with Locations((97.5, 0.0)):
                RectangleRounded(18.0, 22.0, radius=3.5)
        extrude(amount=ext_len)

        # 4. Side structural ribs connecting rear lower & rear upper blocks along Z = ±14.25mm
        rib_t = 5.5
        for z_sign in (-1.0, 1.0):
            with Locations((x_back + ext_len / 2, 68.5, z_sign * (body_w / 2 - rib_t / 2))):
                Box(ext_len, 46.0, rib_t, mode=Mode.ADD)

        # 5. Top pinch-clamp ears for Ø8mm Piston Push Rod (Y in [103.0, 113.5], Z in [-7.5, +7.5])
        with Locations((0.0, 108.25, 0.0)):
            Box(len_x, 10.5, 15.0, mode=Mode.ADD)

        # 6. Bottom pinch-clamp ears for LM8UU (Y in [18.5, 27.0], Z in [-7.5, +7.5])
        with Locations((0.0, 22.75, 0.0)):
            Box(len_x, 8.5, 15.0, mode=Mode.ADD)

        # A. LM8UU Bore at Y = 37.0mm + bottom flex slit + 2x M3 pinch bolts
        with Locations((0.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=p.lm8uu_od_bore / 2, height=len_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 27.0, 0.0)):
            Box(len_x + 4.0, 20.0, 1.6, mode=Mode.SUBTRACT)
        for x_off in (-6.5, 6.5):
            with Locations((x_off, 22.2, 0.0)):
                Cylinder(radius=p.m3_clear_d / 2, height=20.0, mode=Mode.SUBTRACT)
            with BuildSketch(Plane.XY.offset(-7.55)):
                with Locations((x_off, 22.2)):
                    RegularPolygon(radius=hex_circumradius(p.m3_hex_af), side_count=6)
            extrude(amount=2.8, mode=Mode.SUBTRACT)

        # B. T8 Brass Flange Nut Mount at Y = 72.0mm + 4x M3 on BCD 16mm + rear M3 hex nut traps
        with Locations((x_front - mid_web_t / 2, p.y_lead_screw, 0.0)):
            Cylinder(radius=p.t8_boss_bore_d / 2, height=mid_web_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        r_bcd = p.t8_bcd / 2
        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            dy = r_bcd * math.sin(rad)
            dz = r_bcd * math.cos(rad)
            with Locations((x_front - mid_web_t / 2, p.y_lead_screw + dy, dz)):
                Cylinder(radius=p.m3_clear_d / 2, height=mid_web_t + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
            # Plane.YZ coords are (Y, Z)!
            with BuildSketch(Plane.YZ.offset(x_front - mid_web_t - 0.05)):
                with Locations((p.y_lead_screw + dy, dz)):
                    RegularPolygon(radius=hex_circumradius(p.m3_hex_af), side_count=6)
            extrude(amount=3.1, mode=Mode.SUBTRACT)

        # C. Upper Ø8.0mm Piston Push Rod Clamp at Y = 98.0mm + top flex slit + 2x M3 pinch bolts
        with Locations((0.0, p.y_piston_rod, 0.0)):
            Cylinder(radius=p.rod_clamp_bore_d / 2, height=len_x + 4.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, 106.5, 0.0)):
            Box(len_x + 4.0, 17.0, 1.6, mode=Mode.SUBTRACT)
        for x_off in (-6.5, 6.5):
            with Locations((x_off, 109.0, 0.0)):
                Cylinder(radius=p.m3_clear_d / 2, height=20.0, mode=Mode.SUBTRACT)
            with BuildSketch(Plane.XY.offset(-7.55)):
                with Locations((x_off, 109.0)):
                    RegularPolygon(radius=hex_circumradius(p.m3_hex_af), side_count=6)
            extrude(amount=2.8, mode=Mode.SUBTRACT)

    asm_part = bp.part
    bb = asm_part.bounding_box()
    assert abs(bb.size.X - 25.0) < 0.1 and abs(bb.size.Y - 95.0) < 0.1 and abs(bb.size.Z - 34.0) < 0.1, f"Carriage bad dims: {bb.size}"
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 05: Piston Head Cap for Ø8.0mm Rod (Qty: 1)
# =============================================================================
def make_piston_head(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Ø28mm cylindrical pushing head that clamps onto the front tip of the Ø8.0mm
    piston push rod via an M3 split clamp (with solid 6mm front thrust wall).
    """
    head_od = 28.0
    head_len = 10.0         # X in [+16.0, +26.0]
    collar_od = 18.0        # X in [0.0, +16.0]
    socket_depth = 20.0     # X in [0.0, +20.0]

    with BuildPart() as bp:
        with Locations((8.0, 0.0, 0.0)):
            Cylinder(radius=collar_od / 2, height=16.0, rotation=(0, 90, 0))
        with Locations((21.0, 0.0, 0.0)):
            Cylinder(radius=head_od / 2, height=head_len, rotation=(0, 90, 0))
        # Clamp ear X in [0.0, 16.0], Y in [4.6, 12.6], Z in [-6.0, +6.0] -> sqrt(12.6^2+6^2)=13.95 < R=14.0!
        with Locations((8.0, 8.6, 0.0)):
            Box(16.0, 8.0, 12.0)

        with Locations((socket_depth / 2 - 0.5, 0.0, 0.0)):
            Cylinder(radius=p.rod_clamp_bore_d / 2, height=socket_depth + 1.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        with Locations((8.0, 7.5, 0.0)):
            Box(16.0, 15.5, 1.5, mode=Mode.SUBTRACT)
        with Locations((7.5, 9.8, 0.0)):
            Cylinder(radius=p.m3_clear_d / 2, height=18.0, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-6.05)):
            with Locations((7.5, 9.8)):
                RegularPolygon(radius=hex_circumradius(p.m3_hex_af), side_count=6)
        extrude(amount=2.5, mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "+X")
    return asm_part, print_part


# =============================================================================
# PART 06: 2020 Base Stabilizer Foot (Qty: 2)
# =============================================================================
def make_base_foot(p: ActuatorParams = P) -> Tuple[Part, Part]:
    """
    Wide benchtop stabilizer foot (Z=76mm wide, Y in [-22, -2], X=18mm).
    """
    foot_w = 76.0
    foot_len = 18.0
    y_table = -22.0
    y_top = -2.0

    with BuildPart() as bp:
        # On Plane.YZ: sketch coords are (Y, Z)!
        with BuildSketch(Plane.YZ):
            Polygon(
                (y_table, -foot_w / 2),
                (y_table, foot_w / 2),
                (y_table + 5.0, foot_w / 2),
                (y_top, 16.5),
                (y_top, -16.5),
                (y_table + 5.0, -foot_w / 2),
                align=None,
            )
        extrude(amount=foot_len / 2, both=True)

        chan_h = (y_top + 1.0) - (-10.0)
        with Locations((0.0, -10.0 + chan_h / 2, 0.0)):
            Box(foot_len + 2.0, chan_h, p.prof_clearance, mode=Mode.SUBTRACT)

        with Locations((0.0, -10.0 + p.tslot_tongue_h / 2, 0.0)):
            Box(foot_len, p.tslot_tongue_h, p.tslot_tongue_w, mode=Mode.ADD)

        with Locations((0.0, -16.0, 0.0)):
            Cylinder(radius=p.m5_clear_d / 2, height=20.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, y_table + 3.0, 0.0)):
            Cylinder(radius=p.m5_head_d / 2, height=6.2, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

        for z_off in (-30.0, 30.0):
            with Locations((0.0, y_table + 4.0, z_off)):
                Cylinder(radius=p.m4_clear_d / 2, height=12.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    bb = asm_part.bounding_box()
    assert abs(bb.size.X - 18.0) < 0.1 and abs(bb.size.Y - 20.0) < 0.1 and abs(bb.size.Z - 76.0) < 0.1, f"Foot bad dims: {bb.size}"
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 07: Low-Friction Ø8mm Piston Guide Bushing Sleeve (OD 15mm -> ID 8.35mm)
# =============================================================================
def make_bushing_sleeve_8mm(p: ActuatorParams = P) -> Tuple[Part, Part]:
    sleeve_od = 15.00
    sleeve_len = 24.00
    flange_od = 18.00
    flange_t = 1.60

    with BuildPart() as bp:
        with Locations((sleeve_len / 2, 0.0, 0.0)):
            Cylinder(radius=sleeve_od / 2, height=sleeve_len, rotation=(0, 90, 0))
        with Locations((-flange_t / 2, 0.0, 0.0)):
            Cylinder(radius=flange_od / 2, height=flange_t, rotation=(0, 90, 0))

        total_l = sleeve_len + flange_t + 2.0
        with Locations(((sleeve_len - flange_t) / 2, 0.0, 0.0)):
            Cylinder(radius=p.rod_sliding_bore_d / 2, height=total_l, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

        for i in range(6):
            ang = math.radians(i * 60.0)
            r_pos = p.rod_sliding_bore_d / 2 + 0.15
            with Locations(((sleeve_len - flange_t) / 2, r_pos * math.sin(ang), r_pos * math.cos(ang))):
                Cylinder(radius=0.55, height=total_l, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    asm_part = bp.part
    print_part = orient_face_to_bed(asm_part, "-X")
    return asm_part, print_part


# =============================================================================
# PART 08a & 08b: 2020 T-Slot Nut Inserts (for M4 and M3 Hex Nuts)
# =============================================================================
def make_tnut_2020(bolt_d: float, hex_af: float, length: float = 14.0) -> Part:
    wing_w = 10.30
    neck_w = 5.60
    base_h = 2.40
    chamfer_h = 0.90
    neck_h = 1.40
    total_h = base_h + neck_h  # 3.80 mm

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
            Cylinder(radius=bolt_d / 2, height=total_h + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

        nut_plane = Plane(origin=(0.0, -0.05, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
        with BuildSketch(nut_plane):
            with Locations((0.0, -length / 2)):  # y_dir of nut_plane is (0,0,-1) -> z = +length/2!
                RegularPolygon(radius=hex_circumradius(hex_af), side_count=6)
        extrude(amount=2.25, mode=Mode.SUBTRACT)

    return place_on_print_bed(bp.part)


# =============================================================================
# PART 09a & 09b: Backup Split-Clamp Shaft Couplers (5mm->8mm and 8mm->8mm)
# =============================================================================
def make_backup_coupler(bore1_d: float, bore2_d: float) -> Part:
    length = 26.0
    od = 20.0

    with BuildPart() as bp:
        Cylinder(radius=od / 2, height=length)
        with Locations((0.0, 8.0, 0.0)):
            Box(13.0, 12.0, length)

        with Locations((0.0, 0.0, -length / 4 - 0.25)):
            Cylinder(radius=bore1_d / 2, height=length / 2 + 0.6, mode=Mode.SUBTRACT)
        with Locations((0.0, 0.0, length / 4 + 0.25)):
            Cylinder(radius=bore2_d / 2, height=length / 2 + 0.6, mode=Mode.SUBTRACT)

        with Locations((0.0, 8.0, 0.0)):
            Box(1.6, 16.5, length + 2.0, mode=Mode.SUBTRACT)
        # 45-degree V-notch isolation cut on ear (Plane.YZ coords are Y, Z) -> zero horizontal overhang!
        with BuildSketch(Plane.YZ):
            Polygon((7.5, 0.0), (15.0, -3.8), (15.0, 3.8), align=None)
        extrude(amount=10.0, both=True, mode=Mode.SUBTRACT)

        for z_off in (-7.2, 7.2):
            with Locations((0.0, 9.5, z_off)):
                Cylinder(radius=P.m3_clear_d / 2, height=18.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
            with BuildSketch(Plane.YZ.offset(-6.55)):
                with Locations((9.5, z_off)):
                    RegularPolygon(radius=hex_circumradius(P.m3_hex_af), side_count=6)
            extrude(amount=2.6, mode=Mode.SUBTRACT)

    return place_on_print_bed(bp.part)


# =============================================================================
# Reference Existing Hardware Models (for Full Assembly Preview & Collision Check)
# =============================================================================
def make_reference_hardware(p: ActuatorParams = P) -> Dict[str, Tuple[Part, str]]:
    hw: Dict[str, Tuple[Part, str]] = {}

    # 1. 2020 Aluminium Profile (X = 0..250, Y=0, Z=0)
    with BuildPart() as prof:
        with Locations((p.prof_len / 2, 0.0, 0.0)):
            Box(p.prof_len, 20.0, 20.0)
        for y_s, z_s, w_y, w_z in [
            (9.0, 0.0, 2.2, 6.0),
            (-9.0, 0.0, 2.2, 6.0),
            (0.0, 9.0, 6.0, 2.2),
            (0.0, -9.0, 6.0, 2.2),
        ]:
            with Locations((p.prof_len / 2, y_s, z_s)):
                Box(p.prof_len + 2.0, w_y, w_z, mode=Mode.SUBTRACT)
    hw["hw_profile_2020"] = (prof.part, "#cbd5e1")

    # 2. Smooth Guide Rod Ø8mm x 200mm (X = +5..+205, Y = 37.0)
    with BuildPart() as rod1:
        with Locations((105.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=4.0, height=200.0, rotation=(0, 90, 0))
    hw["hw_guide_rod_8mm"] = (rod1.part, "#e2e8f0")

    # 3. 2x SK8 Shaft Supports (at X = 37.0 and X = 165.0, base at Y = 17.0)
    for name, x_pos in [("hw_sk8_left", 37.0), ("hw_sk8_right", 165.0)]:
        with BuildPart() as sk8:
            with Locations((x_pos, p.y_sk8_base + 3.25, 0.0)):
                Box(14.0, 6.5, 42.0)
            with Locations((x_pos, p.y_sk8_base + 16.4, 0.0)):
                Box(14.0, 32.8, 20.0)
            with Locations((x_pos, p.y_guide_rod, 0.0)):
                Cylinder(radius=4.1, height=16.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        hw[name] = (sk8.part, "#94a3b8")

    # 4. LM8UU Linear Bearing (at Carriage X = 100.0, Y = 37.0)
    with BuildPart() as lm:
        with Locations((100.0, p.y_guide_rod, 0.0)):
            Cylinder(radius=7.5, height=24.0, rotation=(0, 90, 0))
            Cylinder(radius=4.0, height=26.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_lm8uu"] = (lm.part, "#64748b")

    # 5. T8 Lead Screw Ø8mm x 200mm (X = +17..+217, Y = 72.0)
    with BuildPart() as screw:
        with Locations((117.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.0, height=200.0, rotation=(0, 90, 0))
    hw["hw_t8_lead_screw"] = (screw.part, "#d1d5db")

    # 6. T8 Brass Flange Nut (mounted on front of Carriage at X_carriage=100 -> front=+112.5)
    with BuildPart() as nut:
        with Locations((112.5 + 1.75, p.y_lead_screw, 0.0)):
            Cylinder(radius=11.0, height=3.5, rotation=(0, 90, 0))
        with Locations((112.5 - 5.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=5.1, height=10.0, rotation=(0, 90, 0))
        with Locations((110.0, p.y_lead_screw, 0.0)):
            Cylinder(radius=4.0, height=20.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_t8_brass_nut"] = (nut.part, "#eab308")

    # 7. KFL08 Pillow Block Bearing (mounted horizontal on outer face of End Plate Right at X=200.0, Y=72.0)
    with BuildPart() as kfl:
        with BuildSketch(Plane.YZ.offset(200.0)):
            with Locations((p.y_lead_screw, 0.0)):
                SlotOverall(48.0, 26.0, rotation=90)  # horizontal along Z!
        extrude(amount=5.0)
        with Locations((205.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=11.0, height=11.0, rotation=(0, 90, 0))
            Cylinder(radius=4.0, height=14.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_kfl08"] = (kfl.part, "#71717a")

    # 8. NEMA 17 Stepper Motor + Flexible Coupler (at X = -8.0, Y = 72.0)
    with BuildPart() as nema:
        with Locations((-28.0, p.y_lead_screw, 0.0)):
            Box(40.0, 42.3, 42.3)
        with Locations((16.5, p.y_lead_screw, 0.0)):
            Cylinder(radius=9.5, height=25.0, rotation=(0, 90, 0))
            Cylinder(radius=4.1, height=26.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    hw["hw_nema17_and_coupler"] = (nema.part, "#334155")

    # 9. Piston Push Rod Ø8.0mm x 200mm (clamped in Carriage X=87.5..287.5, Y=98.0)
    with BuildPart() as prod:
        with Locations((187.5, p.y_piston_rod, 0.0)):
            Cylinder(radius=4.0, height=200.0, rotation=(0, 90, 0))
    hw["hw_piston_rod_8mm"] = (prod.part, "#f1f5f9")

    return hw


def main() -> None:
    STL_DIR.mkdir(parents=True, exist_ok=True)
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    VIEWER_MODELS_DIR.mkdir(parents=True, exist_ok=True)

    sk8_asm, sk8_print = make_sk8_adapter()
    epl_asm, epl_print = make_end_plate_left()
    epr_asm, epr_print = make_end_plate_right()
    car_asm, car_print = make_carriage_block()
    phd_asm, phd_print = make_piston_head()
    foot_asm, foot_print = make_base_foot()
    bush_asm, bush_print = make_bushing_sleeve_8mm()
    tnut_m4_print = make_tnut_2020(bolt_d=P.m4_clear_d, hex_af=P.m4_hex_af)
    tnut_m3_print = make_tnut_2020(bolt_d=P.m3_clear_d, hex_af=P.m3_hex_af)
    coup_5_8_print = make_backup_coupler(bore1_d=5.20, bore2_d=P.rod_clamp_bore_d)
    coup_8_8_print = make_backup_coupler(bore1_d=P.rod_clamp_bore_d, bore2_d=P.rod_clamp_bore_d)

    catalog = [
        {
            "id": "01_sk8_2020_adapter",
            "name": "SK8-to-2020 Saddle Adapter",
            "qty": 2,
            "required": True,
            "part": sk8_print,
            "desc": "Adapter dudukan untuk memasang 2x bracket SK8 (jarak baut 32 mm) ke atas Profil Aluminium 2020 (lebar 20 mm).",
        },
        {
            "id": "02_end_plate_left_motor",
            "name": "End Plate Kiri (Dudukan Motor NEMA 17)",
            "qty": 1,
            "required": True,
            "part": epl_print,
            "desc": "Pelat ujung kiri dengan sadel T-slot 2020, 2 sirip penguat segitiga, lubang lolos as Ø8 mm, dan dudukan motor NEMA 17.",
        },
        {
            "id": "03_end_plate_right_guide",
            "name": "End Plate Kanan (Sliding KFL08 + Guide Ø8mm)",
            "qty": 1,
            "required": True,
            "part": epr_print,
            "desc": "Pelat ujung kanan sistem geser (pass-through 2020) untuk bearing KFL08 dan rumah pemandu batang piston Ø8 mm.",
        },
        {
            "id": "04_carriage_block_8mm",
            "name": "Carriage Block Penghubung (All Ø8mm)",
            "qty": 1,
            "required": True,
            "part": car_print,
            "desc": "Blok penghubung utama yang menyatukan LM8UU (bawah), T8 Brass Nut (tengah), dan Batang Piston Ø8 mm (klem atas).",
        },
        {
            "id": "05_piston_head_8mm",
            "name": "Kepala Piston (Piston Head Ø8mm Clamp)",
            "qty": 1,
            "required": True,
            "part": phd_print,
            "desc": "Kepala pendorong silinder Ø28 mm dengan soket klem jepit M3 untuk ujung depan batang piston polos Ø8 mm.",
        },
        {
            "id": "06_base_foot_2020",
            "name": "Kaki Penopang Meja (Base Stabilizer Foot 2020)",
            "qty": 2,
            "required": True,
            "part": foot_print,
            "desc": "Kaki dudukan lebar agar rangka 2020 berdiri stabil di atas meja dan memberi ruang bebas di bawah End Plate.",
        },
        {
            "id": "07_bushing_sleeve_8mm",
            "name": "Bushing Pemandu Batang Piston Ø8mm (OD 15mm)",
            "qty": 1,
            "required": True,
            "part": bush_print,
            "desc": "Selongsong bushing low-friction (ID 8.35 mm -> OD 15.0 mm) untuk memandu batang piston Ø8 mm di End Plate Kanan (bisa diganti LM8UU ke-2).",
        },
        {
            "id": "08a_tnut_2020_m4",
            "name": "T-Nut Profil 2020 (untuk Mur M4 Standar)",
            "qty": 8,
            "required": False,
            "part": tnut_m4_print,
            "desc": "Mur T-slot 2020 hasil 3D print dengan kantong mur segi enam M4 biasa (pakai bila belum punya T-nut logam).",
        },
        {
            "id": "08b_tnut_2020_m3",
            "name": "T-Nut Profil 2020 (untuk Mur M3 Standar)",
            "qty": 8,
            "required": False,
            "part": tnut_m3_print,
            "desc": "Varian T-nut 2020 untuk mur segi enam M3 biasa.",
        },
        {
            "id": "09a_coupler_5_to_8mm_backup",
            "name": "Coupler Cadangan 5mm-ke-8mm (Split Clamp)",
            "qty": 1,
            "required": False,
            "part": coup_5_8_print,
            "desc": "Coupler kaku darurat (as motor 5 mm ke T8 lead screw 8 mm) bila flexible coupler logam belum tersedia.",
        },
        {
            "id": "09b_coupler_8_to_8mm_backup",
            "name": "Coupler Cadangan 8mm-ke-8mm (Split Clamp)",
            "qty": 1,
            "required": False,
            "part": coup_8_8_print,
            "desc": "Varian coupler cadangan 8 mm ke 8 mm bila poros motor berdiameter 8 mm.",
        },
    ]

    summary_rows = []
    print("=== Exporting & Validating Printable 3D Parts ===")
    for item in catalog:
        pid = item["id"]
        part: Part = item["part"]
        assert part.is_valid, f"OpenCASCADE B-rep invalid for {pid}"

        stl_path = STL_DIR / f"{pid}.stl"
        step_path = STEP_DIR / f"{pid}.step"
        glb_path = VIEWER_MODELS_DIR / f"{pid}.glb"

        export_stl(part, str(stl_path), tolerance=0.02, angular_tolerance=0.1)
        export_step(part, str(step_path))
        export_gltf(part, str(glb_path), binary=True, linear_deflection=0.03, angular_deflection=0.15)

        mesh = trimesh.load(str(stl_path), force="mesh")
        bb = mesh.bounds
        dims = bb[1] - bb[0]
        assert mesh.is_watertight, f"Mesh NOT watertight for {pid}!"
        assert abs(bb[0][2]) < 1e-3, f"Part {pid} not resting on Z=0 (z_min={bb[0][2]})"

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
            "watertight": bool(mesh.is_watertight),
        }
        summary_rows.append(info)
        print(
            f"  [OK] {pid}.stl | bed {dims[0]:.1f} x {dims[1]:.1f} x H {dims[2]:.1f} mm | "
            f"vol={info['volume_cm3']:.2f} cm^3 | watertight={mesh.is_watertight}"
        )

    # Save positioned assembly STLs for multi-color assembly rendering & collision verification
    asm_dir = VIEWER_MODELS_DIR / "assembly_parts"
    asm_dir.mkdir(parents=True, exist_ok=True)

    # Position printed parts at mid-stroke (Carriage at X = 100.0 mm, End Plate Right at X = 192.0 mm,
    # SK8 Left at 37.0 mm, SK8 Right at 165.0 mm so SK8 Right clears End Plate Right inward saddle [176..200]!)
    positioned_printed: Dict[str, Tuple[Part, str]] = {
        "printed_sk8_adapter_left": (Pos(37.0, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_sk8_adapter_right": (Pos(165.0, 0.0, 0.0) * sk8_asm, "#0ea5e9"),
        "printed_end_plate_left": (Pos(0.0, 0.0, 0.0) * epl_asm, "#2563eb"),
        "printed_end_plate_right": (Pos(192.0, 0.0, 0.0) * epr_asm, "#2563eb"),
        "printed_carriage_block": (Pos(100.0, 0.0, 0.0) * car_asm, "#06b6d4"),
        "printed_piston_head": (Pos(267.5, P.y_piston_rod, 0.0) * phd_asm, "#14b8a6"),
        "printed_base_foot_left": (Pos(58.0, 0.0, 0.0) * foot_asm, "#1d4ed8"),
        "printed_base_foot_right": (Pos(225.0, 0.0, 0.0) * foot_asm, "#1d4ed8"),
        "printed_bushing_sleeve": (Pos(176.0, P.y_piston_rod, 0.0) * bush_asm, "#f59e0b"),
    }

    hw_parts = make_reference_hardware(P)
    all_asm = {**hw_parts, **positioned_printed}

    print("\n=== Running 3D Boolean Interference / Collision Verification ===")
    part_names = list(all_asm.keys())
    collisions_found = 0
    for i in range(len(part_names)):
        for j in range(i + 1, len(part_names)):
            n1, n2 = part_names[i], part_names[j]
            p1, p2 = all_asm[n1][0], all_asm[n2][0]
            # Fast bounding-box pre-filter
            b1, b2 = p1.bounding_box(), p2.bounding_box()
            if (
                b1.max.X <= b2.min.X or b2.max.X <= b1.min.X
                or b1.max.Y <= b2.min.Y or b2.max.Y <= b1.min.Y
                or b1.max.Z <= b2.min.Z or b2.max.Z <= b1.min.Z
            ):
                continue
            inter = p1 & p2
            vol = inter.volume if inter is not None else 0.0
            if vol > 0.5:  # > 0.5 mm^3
                collisions_found += 1
                print(f"  [COLLISION] {n1} <-> {n2}: {vol:.2f} mm^3")
    if collisions_found == 0:
        print("  [PASS] ZERO 3D collisions across all 18 assembled hardware & printed parts!")

    manifest_asm = []
    for name, (apart, color) in all_asm.items():
        p_stl = asm_dir / f"{name}.stl"
        export_stl(apart, str(p_stl), tolerance=0.04, angular_tolerance=0.15)
        manifest_asm.append({"name": name, "color": color, "is_printed": name.startswith("printed_")})

    with open(VIEWER_MODELS_DIR / "catalog.json", "w", encoding="utf-8") as fp:
        json.dump({"parts": summary_rows, "assembly": manifest_asm}, fp, indent=2, ensure_ascii=False)

    print("\nAll STL, STEP, GLB, and assembly verification models generated successfully!")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Studio 3D Renderer for DIY Piston / Linear Actuator (3d-EB)
===========================================================
Renders high-contrast isometric CAD previews of:
  1. Full assembled actuator (existing metal parts vs custom 3D-printed parts)
  2. Complete 3D-printing build plate overview
  3. Individual close-up renders of every STL file
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pyvista as pv

pv.OFF_SCREEN = True

REPO_ROOT = Path(__file__).resolve().parent.parent
STL_DIR = REPO_ROOT / "stl"
ASM_DIR = REPO_ROOT / "viewer" / "models" / "assembly_parts"
CATALOG_PATH = REPO_ROOT / "viewer" / "models" / "catalog.json"
RENDER_DIR = REPO_ROOT / "docs" / "renders"


def setup_studio_plotter(w: int = 1400, h: int = 900) -> pv.Plotter:
    pl = pv.Plotter(off_screen=True, window_size=(w, h))
    pl.set_background("#0f172a", top="#1e293b")
    pl.enable_anti_aliasing("ssaa")
    return pl


def render_full_assembly(catalog: dict) -> None:
    pl = setup_studio_plotter(1600, 960)

    for entry in catalog["assembly"]:
        stl_file = ASM_DIR / f"{entry['name']}.stl"
        mesh = pv.read(str(stl_file))
        # Rotate from assembly (X-right, Y-up, Z-front) so Z is up in PyVista standard camera
        mesh.rotate_x(90, inplace=True)
        is_printed = entry["is_printed"]
        pl.add_mesh(
            mesh,
            color=entry["color"],
            metallic=0.12 if is_printed else 0.75,
            roughness=0.35 if is_printed else 0.25,
            pbr=True,
            smooth_shading=True,
            split_sharp_edges=True,
        )

    pl.add_light(pv.Light(position=(500, -600, 600), focal_point=(120, 0, 50), intensity=1.1))
    pl.add_light(pv.Light(position=(-350, -400, 450), focal_point=(120, 0, 50), intensity=0.65))
    pl.add_light(pv.Light(position=(120, 500, 300), focal_point=(120, 0, 50), intensity=0.45))

    # Front-right isometric view
    pl.camera_position = [
        (380.0, -370.0, 255.0),
        (115.0, 0.0, 48.0),
        (0.0, 0.0, 1.0),
    ]
    pl.add_text(
        "3d-EB DIY Piston — Full Assembly (Biru/Sian/Kuning = Komponen 3D Print, Perak = Komponen Sudah Ada)",
        position="upper_left",
        font_size=11,
        color="white",
    )
    pl.screenshot(str(RENDER_DIR / "00_full_assembly_hero.png"))
    pl.close()

    # Second angle: Rear-left isometric view (showing NEMA 17 mount, gussets, and Carriage rear nut traps)
    pl2 = setup_studio_plotter(1600, 960)
    for entry in catalog["assembly"]:
        mesh = pv.read(str(ASM_DIR / f"{entry['name']}.stl"))
        mesh.rotate_x(90, inplace=True)
        is_printed = entry["is_printed"]
        pl2.add_mesh(
            mesh,
            color=entry["color"],
            metallic=0.12 if is_printed else 0.75,
            roughness=0.35 if is_printed else 0.25,
            pbr=True,
            smooth_shading=True,
            split_sharp_edges=True,
        )
    pl2.add_light(pv.Light(position=(-450, 500, 550), focal_point=(100, 0, 50), intensity=1.1))
    pl2.add_light(pv.Light(position=(400, -450, 400), focal_point=(100, 0, 50), intensity=0.6))
    pl2.camera_position = [
        (-210.0, 360.0, 240.0),
        (105.0, 0.0, 48.0),
        (0.0, 0.0, 1.0),
    ]
    pl2.add_text(
        "3d-EB DIY Piston — Perspektif Belakang-Kiri (Sadel 2020, Penguat Segitiga & Klem Split Ø8mm)",
        position="upper_left",
        font_size=11,
        color="white",
    )
    pl2.screenshot(str(RENDER_DIR / "00_full_assembly_rear.png"))
    pl2.close()


def render_individual_parts(catalog: dict) -> None:
    colors = [
        "#0ea5e9", "#2563eb", "#3b82f6", "#06b6d4",
        "#14b8a6", "#6366f1", "#f59e0b", "#10b981",
        "#10b981", "#ec4899", "#ec4899",
    ]
    for idx, part_info in enumerate(catalog["parts"]):
        pid = part_info["id"]
        stl_path = STL_DIR / f"{pid}.stl"
        mesh = pv.read(str(stl_path))

        pl = setup_studio_plotter(1000, 800)
        # Print bed reference grid
        bb = mesh.bounds
        grid_r = max(bb[1] - bb[0], bb[3] - bb[2], 30.0) * 0.85
        plane = pv.Plane(center=(0, 0, -0.05), direction=(0, 0, 1), i_size=grid_r * 2, j_size=grid_r * 2, i_resolution=10, j_resolution=10)
        pl.add_mesh(plane, color="#334155", style="wireframe", opacity=0.45, line_width=1)

        pl.add_mesh(
            mesh,
            color=colors[idx % len(colors)],
            metallic=0.15,
            roughness=0.35,
            pbr=True,
            smooth_shading=True,
            split_sharp_edges=True,
        )
        pl.add_mesh(
            mesh.extract_feature_edges(boundary_edges=False, non_manifold_edges=False, manifold_edges=False, feature_angle=35),
            color="#e2e8f0",
            line_width=1.2,
            opacity=0.35,
        )

        cx, cy, cz = mesh.center
        diag = max(mesh.length, 25.0)
        pl.add_light(pv.Light(position=(cx + diag * 2, cy - diag * 2, cz + diag * 2.2), focal_point=(cx, cy, cz), intensity=1.15))
        pl.add_light(pv.Light(position=(cx - diag * 2, cy + diag * 1.5, cz + diag * 1.5), focal_point=(cx, cy, cz), intensity=0.55))

        pl.camera_position = [
            (cx + diag * 1.35, cy - diag * 1.45, cz + diag * 1.15),
            (cx, cy, cz),
            (0.0, 0.0, 1.0),
        ]
        dims = part_info["size_mm"]
        pl.add_text(
            f"{pid}.stl (Qty: {part_info['qty']}x)\n{dims[0]} x {dims[1]} x {dims[2]} mm | Flat on Z=0",
            position="upper_left",
            font_size=10,
            color="white",
        )
        pl.screenshot(str(RENDER_DIR / f"{pid}.png"))
        pl.close()


if __name__ == "__main__":
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    with open(CATALOG_PATH, encoding="utf-8") as fp:
        cat = json.load(fp)
    render_full_assembly(cat)
    render_individual_parts(cat)
    print("Studio renders saved to:", RENDER_DIR)

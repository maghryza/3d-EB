#!/usr/bin/env python3
"""
Studio 3D Renderer v2 for DIY Piston / Linear Actuator (3d-EB)
"""

from __future__ import annotations

import json
from pathlib import Path

import pyvista as pv

pv.OFF_SCREEN = True

REPO_ROOT = Path(__file__).resolve().parent.parent
STL_DIR = REPO_ROOT / "stl"
ASM_DIR = REPO_ROOT / "viewer" / "models" / "assembly_parts"
CATALOG_PATH = REPO_ROOT / "viewer" / "models" / "catalog.json"
RENDER_DIR = REPO_ROOT / "docs" / "renders"


def setup_studio_plotter(w: int = 1400, h: int = 900) -> pv.Plotter:
    pl = pv.Plotter(off_screen=True, window_size=(w, h))
    pl.set_background("#0b1120", top="#172554")
    pl.enable_anti_aliasing("ssaa")
    return pl


def render_full_assembly(catalog: dict) -> None:
    for view_name, cam_pos, title in [
        (
            "00_full_assembly_hero.png",
            [(275.0, -370.0, 225.0), (5.0, 0.0, 52.0), (0.0, 0.0, 1.0)],
            "3d-EB v2.0 — NEMA 23 + Syringe 50 mL Direct-Drive (Biru/Sian = 3D Print, Transparan = Syringe 50 mL)",
        ),
        (
            "00_full_assembly_rear.png",
            [(-330.0, 310.0, 220.0), (-15.0, 0.0, 52.0), (0.0, 0.0, 1.0)],
            "3d-EB v2.0 — Perspektif Belakang-Kiri (End Plate NEMA 23, Carriage Plunger 50 mL & Embedded Housing)",
        ),
    ]:
        pl = setup_studio_plotter(1600, 920)
        for entry in catalog["assembly"]:
            mesh = pv.read(str(ASM_DIR / f"{entry['name']}.stl"))
            mesh.rotate_x(90, inplace=True)
            is_printed = entry["is_printed"]
            is_barrel = "syringe_50ml_barrel" in entry["name"]
            if is_barrel:
                pl.add_mesh(
                    mesh,
                    color="#e0f2fe",
                    opacity=0.38,
                    metallic=0.05,
                    roughness=0.18,
                    smooth_shading=True,
                )
            else:
                pl.add_mesh(
                    mesh,
                    color=entry["color"],
                    metallic=0.14 if is_printed else 0.78,
                    roughness=0.34 if is_printed else 0.24,
                    pbr=True,
                    smooth_shading=True,
                    split_sharp_edges=True,
                )
        pl.add_light(pv.Light(position=(420, -520, 550), focal_point=(0, 0, 52), intensity=1.15))
        pl.add_light(pv.Light(position=(-420, 420, 450), focal_point=(0, 0, 52), intensity=0.70))
        pl.add_light(pv.Light(position=(0, -350, 150), focal_point=(0, 0, 52), intensity=0.35))
        pl.camera_position = cam_pos
        pl.add_text(title, position="upper_left", font_size=10, color="white")
        pl.screenshot(str(RENDER_DIR / view_name))
        pl.close()


def render_individual_parts(catalog: dict) -> None:
    colors = [
        "#0284c7", "#2563eb", "#0284c7", "#0ea5e9",
        "#f59e0b", "#06b6d4", "#38bdf8", "#6366f1",
        "#8b5cf6", "#14b8a6", "#10b981",
    ]
    for idx, part_info in enumerate(catalog["parts"]):
        pid = part_info["id"]
        mesh = pv.read(str(STL_DIR / f"{pid}.stl"))

        pl = setup_studio_plotter(1000, 800)
        bb = mesh.bounds
        grid_r = max(bb[1] - bb[0], bb[3] - bb[2], 28.0) * 0.85
        plane = pv.Plane(
            center=(0, 0, -0.05),
            direction=(0, 0, 1),
            i_size=grid_r * 2,
            j_size=grid_r * 2,
            i_resolution=10,
            j_resolution=10,
        )
        pl.add_mesh(plane, color="#334155", style="wireframe", opacity=0.45, line_width=1)

        pl.add_mesh(
            mesh,
            color=colors[idx % len(colors)],
            metallic=0.15,
            roughness=0.34,
            pbr=True,
            smooth_shading=True,
            split_sharp_edges=True,
        )
        pl.add_mesh(
            mesh.extract_feature_edges(
                boundary_edges=False,
                non_manifold_edges=False,
                manifold_edges=False,
                feature_angle=35,
            ),
            color="#e2e8f0",
            line_width=1.1,
            opacity=0.32,
        )

        cx, cy, cz = mesh.center
        diag = max(mesh.length, 24.0)
        pl.add_light(pv.Light(position=(cx + diag * 2, cy - diag * 2, cz + diag * 2.2), focal_point=(cx, cy, cz), intensity=1.15))
        pl.add_light(pv.Light(position=(cx - diag * 2, cy + diag * 1.5, cz + diag * 1.5), focal_point=(cx, cy, cz), intensity=0.55))
        pl.camera_position = [
            (cx + diag * 1.35, cy - diag * 1.45, cz + diag * 1.15),
            (cx, cy, cz),
            (0.0, 0.0, 1.0),
        ]
        dims = part_info["size_mm"]
        pl.add_text(
            f"{pid}.stl (Cetak {part_info['qty']}x)\n{dims[0]} x {dims[1]} x {dims[2]} mm | Flat on Z=0",
            position="upper_left",
            font_size=10,
            color="white",
        )
        pl.screenshot(str(RENDER_DIR / f"{pid}.png"))
        pl.close()


if __name__ == "__main__":
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    for old_png in RENDER_DIR.glob("*.png"):
        old_png.unlink()
    with open(CATALOG_PATH, encoding="utf-8") as fp:
        cat = json.load(fp)
    render_full_assembly(cat)
    render_individual_parts(cat)
    print("v2.2 Syringe 50 mL studio renders saved to:", RENDER_DIR)

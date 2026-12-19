# DIY Linear Actuator / Piston (for Biomedical Engineering Simulation)

Repositori desain 3D siap cetak (**`.stl` 3D Printing** & **`.step` CAD**) serta **Simulasi Perakitan & Kinematika 3D Interaktif** untuk sistem **DIY Pompa Syringe 50 mL / Linear Actuator** kelompok Biomedical Engineering — **Edisi v2.0 NEMA 23 + Syringe 50 mL Direct-Drive** *(OneHealth / OneMed 50 mL Catheter Tip)*.

Pada versi terbaru ini, **batang besi atas (`Ø8 mm`) dilepas** dan digantikan langsung oleh **Syringe 50 mL** yang tertanam kokoh di **End Plate Kanan** baru dan didorong-tarik langsung oleh **Carriage Block** baru:
- **Stepper Motor**: **NEMA 23** (`57 × 57 mm`, pilot `Ø38.1 mm`, `4×` baut **M5** jarak `47.14 mm`) dengan dudukan `End Plate Kiri` (`9 mm`) & *Heavy-Duty Coupler* `Ø24 mm` (`6.35 mm` / `8.0 mm`).
- **Profil Aluminium 2020 (`30 cm`)**: `20 cm` kiri menopang mekanisme lead screw & rel pemandu bawah, `10 cm` kanan kini langsung menopang kaki depan *housing* tabung Syringe 50 mL agar bebas lentur.
- **Syringe 50 mL Direct-Drive**: Dirancang berdasarkan dimensi fisik **OneHealth 50 mL Catheter Tip** (`OD ~31.2 mm`, langkah penuh `0–50 mL = 79.4 mm`, toleransi universal `Ø30–32 mm` berkat tutup penjepit atas `2× M3`).

![Simulasi 3D Rakitan Pompa Syringe 50 mL NEMA 23](docs/renders/00_full_assembly_hero.png)
![Perspektif Belakang Rakitan Pompa Syringe 50 mL](docs/renders/00_full_assembly_rear.png)

---

## 1. Paket Unduh Cepat (`.zip` Siap Cetak)

- **Khusus Upgrade Syringe 50 mL (4 file baru/cetak ulang saja)**: [`releases/3d-EB-v2.0.0-Syringe50mL-Upgrade-STL.zip`](releases/3d-EB-v2.0.0-Syringe50mL-Upgrade-STL.zip)
- **Full Print Kit STL (10 file lengkap + `PRINT_GUIDE.txt`)**: [`releases/3d-EB-v2.0.0-NEMA23-Syringe50mL-Full-STL.zip`](releases/3d-EB-v2.0.0-NEMA23-Syringe50mL-Full-STL.zip)
- **File CAD Editable (`.step`)**: [`releases/3d-EB-v2.0.0-NEMA23-Syringe50mL-STEP.zip`](releases/3d-EB-v2.0.0-NEMA23-Syringe50mL-STEP.zip)

---

## 2. Daftar Komponen: Sudah Ada vs Wajib 3D Print

### A. Komponen yang Sudah Dimiliki Kelompok
1. **Profil Aluminium 2020** (`30 cm / 300 mm`)
2. **Smooth Rod Ø8.0 mm** (`20 cm / 200 mm` — cukup **1 batang** sebagai rel pemandu bawah)
3. **Pillow Block Bearing KFL08** (`Ø8.0 mm`)
4. **T8 Lead Screw Rod** (`20 cm / 200 mm`, `Ø8.0 mm`, lead `8 mm`)
5. **T8 Brass Flange Nut** (mur kuningan)
6. **Stepper Motor NEMA 23** (`57 × 57 mm`, baut `4× M5`)
7. **Syringe 50 mL Catheter Tip** *(OneHealth / OneMed 50 cc)*

### B. Daftar File `.stl` Siap 3D Print di [`stl/`](stl/) *(Semua rata di `Z = 0`, TANPA SUPPORT)*

#### Part Baru / Cetak Ulang untuk Upgrade Syringe 50 mL (`4 file`)
| File STL | Nama Komponen | Qty | Ukuran di Bed (`X × Y × Z`) | Filamen | Keterangan |
| :--- | :--- | :---: | :---: | :---: | :--- |
| [`stl/02a_end_plate_right_syringe50.stl`](stl/02a_end_plate_right_syringe50.stl) | **End Plate Kanan — Housing Syringe 50 mL** | **1 pcs** | `58.0 × 50.0 × 122.0 mm` | `~78.2g` | **CETAK ULANG**: Cradle tanam tabung 50 mL (`Ø32.2 mm`), slot pengunci sayap tabung, kaki tumpu ke profil 2020, & dudukan KFL08. |
| [`stl/02b_syringe_barrel_clamp.stl`](stl/02b_syringe_barrel_clamp.stl) | **Penjepit Atas Tabung Syringe 50 mL** | **1 pcs** | `48.0 × 8.0 × 22.0 mm` | `~5.0g` | **BARU**: Tutup jepit atas untuk `02a` (`2× M3 × 16 mm` + `2× Mur M3`) agar tabung `Ø30–32 mm` terkunci rapat anti-goyang. |
| [`stl/05a_carriage_block_syringe50.stl`](stl/05a_carriage_block_syringe50.stl) | **Carriage Block — Driver Plunger 50 mL** | **1 pcs** | `44.3 × 48.0 × 97.5 mm` | `~36.9g` | **CETAK ULANG**: Slot penangkap piringan plunger untuk dorong (`0 mL`) & tarik (`50 mL`), pakai ulang LM8UU & T8 Brass Nut lama. |
| [`stl/05b_syringe_plunger_cap.stl`](stl/05b_syringe_plunger_cap.stl) | **Tutup Pengunci Plunger Syringe 50 mL** | **1 pcs** | `48.0 × 8.3 × 14.3 mm` | `~3.1g` | **BARU**: Tutup kunci atas untuk `05a` (`2× M3 × 16 mm` + `2× Mur M3`) agar plunger terkunci 360° tidak terangkat saat dorong/tarik. |

#### Part Lama yang Tetap Dipakai *(Tidak Perlu Cetak Ulang jika Sudah Ada)*
| File STL | Nama Komponen | Qty | Ukuran di Bed (`X × Y × Z`) | Filamen |
| :--- | :--- | :---: | :---: | :---: |
| [`stl/01_end_plate_left_nema23.stl`](stl/01_end_plate_left_nema23.stl) | **End Plate Kiri — Reinforced NEMA 23 (9 mm)** | **1 pcs** | `62.0 × 108.0 × 25.0 mm` | `~37.2g` |
| [`stl/03_sk8_shaft_support_2020.stl`](stl/03_sk8_shaft_support_2020.stl) | **SK8-2020 Shaft Support Ø8mm** | **2 pcs** | `29.6 × 42.5 × 12.0 mm` | `~5.1g / pcs` |
| [`stl/04_lm8uu_bushing_8mm.stl`](stl/04_lm8uu_bushing_8mm.stl) | **Linear Bushing LM8UU Ø8mm** *(1× Carriage)* | **1 pcs** | `15.0 × 15.0 × 24.0 mm` | `~1.9g` |
| [`stl/06a_coupler_6p35_to_8mm_nema23.stl`](stl/06a_coupler_6p35_to_8mm_nema23.stl) | **Heavy-Duty Coupler NEMA 23 (6.35 → 8mm)** | **1 pcs** | `24.0 × 24.0 × 25.0 mm` | `~6.4g` |
| [`stl/06b_coupler_8_to_8mm_nema23.stl`](stl/06b_coupler_8_to_8mm_nema23.stl) | **Heavy-Duty Coupler NEMA 23 (8 → 8mm)** *(opsional)* | **1 pcs** | `24.0 × 24.0 × 25.0 mm` | `~6.3g` |
| [`stl/08_tnut_2020_m4.stl`](stl/08_tnut_2020_m4.stl) | **T-Nut Profil 2020 (Mur M4)** | **8 pcs** | `10.3 × 3.8 × 14.0 mm` | `~0.2g / pcs` |

---

## 3. Galeri Render Part Upgrade Syringe 50 mL

| `02a_end_plate_right_syringe50.stl` | `02b_syringe_barrel_clamp.stl` | `05a_carriage_block_syringe50.stl` | `05b_syringe_plunger_cap.stl` |
| :---: | :---: | :---: | :---: |
| ![02a](docs/renders/02a_end_plate_right_syringe50.png) | ![02b](docs/renders/02b_syringe_barrel_clamp.png) | ![05a](docs/renders/05a_carriage_block_syringe50.png) | ![05b](docs/renders/05b_syringe_plunger_cap.png) |

---

## 4. Tambahan Baut untuk Upgrade Syringe 50 mL

Seluruh baut lama (M5 NEMA 23, M4 profil 2020 & KFL08, M3 T8 Brass Nut & LM8UU) **tetap dipakai ulang**!
- Untuk memasang 2 tutup pengunci baru (`02b` dan `05b`): cukup gunakan **`4× Baut M3 × 16 mm`** + **`4× Mur M3`** *(masukkan mur M3 ke slot samping di `02a` dan `05a`)*.
- Di `02a_end_plate_right_syringe50.stl` tersedia **2 pasang lubang M4** ke profil 2020 (depan & belakang) — memakai `2×` T-nut M4 yang sudah ada sudah cukup, atau pasang `4×` T-nut (`M4 × 10 mm`) untuk kekakuan maksimal.

---

## 5. Panduan Setting Slicer 3D Print

- **Material**: **PETG** *(disarankan)* atau **PLA+**.
- **Nozzle / Layer Height**: `0.4 mm` / `0.20 mm`.
- **Walls / Infill**: **`4 walls`** (`1.6 mm`), Top/Bottom `5 layers`, **Infill `35–40%` Gyroid / Cubic**.
- **Support**: **OFF / Tidak Perlu Support** *(seluruh sudut overhang sudah `≤ 45°` dan bridging maksimal hanya `13.5–25 mm` lurus)*.
- **Estimasi Filamen Upgrade (4 part baru)**: **`~123 gram`**.

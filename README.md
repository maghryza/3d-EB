# DIY Linear Actuator / Piston (for Biomedical Engineering Simulation)

Repositori desain 3D siap cetak (**`.stl` 3D Printing** & **`.step` CAD**) serta **Simulasi Perakitan & Kinematika 3D Interaktif** untuk sistem **DIY Piston / Linear Actuator** kelompok Biomedical Engineering.

Seluruh geometri disesuaikan secara presisi dengan dimensi fisik komponen:
- **Profil Aluminium 2020**: **`30 cm` (`300 mm`)** — `20 cm` segmen kiri sebagai ruang mekanisme ulir/pemandu, dan `10 cm` segmen kanan sebagai dek penopang kerja di bawah kepala piston.
- **Smooth Rod & T8 Lead Screw**: **`20 cm` (`200 mm`)**, diameter **`Ø8.0 mm`** (langkah kerja / *stroke* bersih **`0 – 100 mm`**).
- **Stepper Motor**: Disediakan **dua versi** *End Plate Kiri* dan *Coupler* (**NEMA 17** maupun **NEMA 23**).

![Simulasi 3D Rakitan DIY Piston](docs/renders/00_full_assembly_hero.png)
![Perspektif Belakang Rakitan](docs/renders/00_full_assembly_rear.png)

---

## 1. Struktur Folder

- **[`stl/`](stl/)** — Seluruh file **`.stl` siap cetak 3D** untuk komponen yang belum ada (sudah diletakkan rata di atas *build plate* `Z = 0`, **tanpa *support***).
- **[`step/`](step/)** — File CAD **`.step`** standar industri (bisa diedit di SolidWorks, Fusion 360, Onshape, FreeCAD).
- **[`viewer/`](viewer/)** — **Simulasi 3D Interaktif** ([`viewer/index.html`](viewer/index.html)): *Tahapan Perakitan (0–7)*, *Exploded View Slider*, *Switch NEMA 17 / NEMA 23*, *Sorot Komponen*, *Inspeksi & Download STL*, serta *Uji Gerak Piston*.
- **[`cad/`](cad/)** — Kode Python CAD parametrik `build123d` ([`generate_parts.py`](cad/generate_parts.py)) + skrip *render* ([`render_previews.py`](cad/render_previews.py)).

---

## 2. Daftar Komponen: Sudah Ada vs Wajib 3D Print

### A. Komponen yang Sudah Dimiliki Kelompok
1. **Profil Aluminium 2020** (`30 cm / 300 mm`)
2. **Smooth Rod Ø8.0 mm** (`20 cm / 200 mm` — rel pemandu bawah & batang piston atas)
3. **Pillow Block Bearing KFL08** (`Ø8.0 mm`)
4. **T8 Lead Screw Rod** (`20 cm / 200 mm`, `Ø8.0 mm`, lead `8 mm`)
5. **T8 Brass Flange Nut** (mur kuningan)
6. **Stepper Motor** (tersedia pilihan dudukan **NEMA 17** & **NEMA 23**)

### B. Daftar File `.stl` Komponen yang Kurang (Siap 3D Print di [`stl/`](stl/))

| File STL | Nama Komponen | Qty Cetak | Ukuran di Bed (`X × Y × Z`) | Estimasi Filamen | Keterangan |
| :--- | :--- | :---: | :---: | :---: | :--- |
| [`stl/01a_end_plate_left_nema17.stl`](stl/01a_end_plate_left_nema17.stl) | **End Plate Kiri — NEMA 17** | **1 pcs** *(pilih 01a/01b)* | `50.0 × 99.0 × 20.0 mm` | `~23.8g` | Cetak ini bila Stepper Motor berukuran **NEMA 17** (`42×42 mm`, baut `31 mm`). |
| [`stl/01b_end_plate_left_nema23.stl`](stl/01b_end_plate_left_nema23.stl) | **End Plate Kiri — NEMA 23** | **1 pcs** *(pilih 01a/01b)* | `60.0 × 105.0 × 20.0 mm` | `~26.3g` | Cetak ini bila Stepper Motor berukuran **NEMA 23** (`57×57 mm`, baut `47.14 mm`). |
| [`stl/02_end_plate_right.stl`](stl/02_end_plate_right.stl) | **End Plate Kanan (KFL08 + Guide)** | **1 pcs** | `50.0 × 109.5 × 24.0 mm` | `~26.9g` | Dipasang pada posisi `20 cm` dari kiri di atas profil `30 cm`; memegang `KFL08` & bushing pemandu piston. |
| [`stl/03_sk8_shaft_support_2020.stl`](stl/03_sk8_shaft_support_2020.stl) | **SK8-2020 Shaft Support Ø8mm** | **2 pcs** | `29.6 × 42.5 × 12.0 mm` | `~5.1g / pcs` | Penyangga kiri & kanan Smooth Rod Ø8 mm yang mengunci langsung ke T-slot 2020. |
| [`stl/04_lm8uu_bushing_8mm.stl`](stl/04_lm8uu_bushing_8mm.stl) | **Linear Bushing LM8UU Ø8mm** | **2 pcs** | `15.0 × 15.0 × 24.0 mm` | `~1.9g / pcs` | `1×` dipasang di bawah Carriage Block, `1×` dipasang di lubang pemandu atas End Plate Kanan. |
| [`stl/05_carriage_block_8mm.stl`](stl/05_carriage_block_8mm.stl) | **Carriage Block (Flush Split-Clamp)** | **1 pcs** | `32.0 × 80.0 × 24.0 mm` | `~27.9g` | Blok penghubung ramping (baut M3 tanam tanpa tonjolan luar) untuk LM8UU, T8 Brass Nut, dan Batang Piston Ø8 mm. |
| [`stl/06a_coupler_5_to_8mm.stl`](stl/06a_coupler_5_to_8mm.stl) | **Split Coupler 5mm → 8mm** | **1 pcs** *(pilih sesuai as motor)* | `20.5 × 20.5 × 25.0 mm` | `~4.6g` | Untuk poros motor `Ø5 mm` (NEMA 17). Tersedia juga [`06b_coupler_6p35_to_8mm.stl`](stl/06b_coupler_6p35_to_8mm.stl) (`6.35 mm`) & [`06c_coupler_8_to_8mm.stl`](stl/06c_coupler_8_to_8mm.stl) (`8 mm`). |
| [`stl/07_piston_head_8mm.stl`](stl/07_piston_head_8mm.stl) | **Kepala Piston Silinder Ø26mm** | **1 pcs** | `26.0 × 26.0 × 24.0 mm` | `~6.2g` | Kepala pendorong silinder mulus dengan slot mur tanam M3 untuk mengunci ujung Batang Piston Ø8 mm. |
| [`stl/08_tnut_2020_m4.stl`](stl/08_tnut_2020_m4.stl) | **T-Nut Profil 2020 (Mur M4)** | **6–8 pcs** | `10.3 × 3.8 × 14.0 mm` | `~0.2g / pcs` | Mur T-slot 2020 cetak 3D (isi mur M4 biasa) untuk mengunci `End Plate` & `SK8` ke profil 2020. |

---

## 3. Galeri Render Komponen `.stl`

| `01a_end_plate_left_nema17.stl` | `01b_end_plate_left_nema23.stl` | `02_end_plate_right.stl` |
| :---: | :---: | :---: |
| ![01a](docs/renders/01a_end_plate_left_nema17.png) | ![01b](docs/renders/01b_end_plate_left_nema23.png) | ![02](docs/renders/02_end_plate_right.png) |

| `03_sk8_shaft_support_2020.stl` (2×) | `04_lm8uu_bushing_8mm.stl` (2×) | `05_carriage_block_8mm.stl` |
| :---: | :---: | :---: |
| ![03](docs/renders/03_sk8_shaft_support_2020.png) | ![04](docs/renders/04_lm8uu_bushing_8mm.png) | ![05](docs/renders/05_carriage_block_8mm.png) |

| `06a_coupler_5_to_8mm.stl` | `07_piston_head_8mm.stl` | `08_tnut_2020_m4.stl` (6–8×) |
| :---: | :---: | :---: |
| ![06a](docs/renders/06a_coupler_5_to_8mm.png) | ![07](docs/renders/07_piston_head_8mm.png) | ![08](docs/renders/08_tnut_2020_m4.png) |

---

## 4. Panduan Setting Slicer 3D Print

- **Material**: **PETG** atau **PLA+**.
- **Layer Height**: `0.20 mm` (`0.16 mm` disarankan untuk `04_lm8uu_bushing_8mm.stl` + oleskan sedikit *grease*/pelumas silikon pada alur dalam).
- **Walls / Perimeters**: **`4 walls`**, Top/Bottom `5 layers`, **Infill**: **`35–40%` Gyroid / Cubic**.
- **Support**: **OFF / Tidak Perlu Support** (semua file `.stl` sudah menghadap rata pada `Z = 0`).
- **Total Estimasi Filamen**: Hanya **`~100 gram`** untuk seluruh set lengkap!

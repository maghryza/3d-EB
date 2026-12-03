# DIY Linear Actuator / Piston (for Biomedical Engineering Simulation)

Repositori desain 3D siap cetak (**`.stl` 3D Printing** & **`.step` CAD**) serta **Simulasi Perakitan & Kinematika 3D Interaktif** untuk sistem **DIY Piston / Linear Actuator** kelompok Biomedical Engineering — versi final khusus **Stepper Motor NEMA 23**.

Seluruh geometri disesuaikan secara presisi dengan dimensi fisik komponen:
- **Stepper Motor**: **NEMA 23** (`57 × 57 mm`, pilot `Ø38.1 mm`, `4×` baut **M5** jarak `47.14 mm`) dengan dudukan `End Plate Kiri` diperkuat (`tebal 9 mm`) & *Heavy-Duty Coupler* `Ø24 mm` (tersedia varian poros `6.35 mm` maupun `8.0 mm`).
- **Profil Aluminium 2020**: **`30 cm` (`300 mm`)** — `20 cm` segmen kiri sebagai ruang mekanisme ulir/pemandu, dan `10 cm` segmen kanan sebagai dek kerja di bawah kepala piston.
- **Smooth Rod & T8 Lead Screw**: **`20 cm` (`200 mm`)**, diameter **`Ø8.0 mm`** (langkah kerja / *stroke* bersih **`0 – 100 mm`**).

![Simulasi 3D Rakitan DIY Piston NEMA 23](docs/renders/00_full_assembly_hero.png)
![Perspektif Belakang Rakitan NEMA 23](docs/renders/00_full_assembly_rear.png)

---

## 1. Struktur Folder

- **[`stl/`](stl/)** — Seluruh file **`.stl` siap cetak 3D** untuk komponen yang belum ada (sudah diletakkan rata di atas *build plate* `Z = 0`, **tanpa *support***).
- **[`step/`](step/)** — File CAD **`.step`** standar industri (bisa diedit di SolidWorks, Fusion 360, Onshape, FreeCAD).
- **[`releases/`](releases/)** — Paket `.zip` siap unduh 1-klik untuk kirim langsung ke tempat jasa 3D print.
- **[`viewer/`](viewer/)** — **Simulasi 3D Interaktif** ([`viewer/index.html`](viewer/index.html)): *Tahapan Perakitan (0–7)*, *Exploded View Slider*, *Switch As NEMA 23 (`6.35 mm` / `8.0 mm`)*, *Sorot Komponen*, *Inspeksi & Download STL*, serta *Uji Gerak Piston*.
- **[`cad/`](cad/)** — Kode Python CAD parametrik `build123d` ([`generate_parts.py`](cad/generate_parts.py)) + skrip *render* ([`render_previews.py`](cad/render_previews.py)).

---

## 2. Daftar Komponen: Sudah Ada vs Wajib 3D Print

### A. Komponen yang Sudah Dimiliki Kelompok
1. **Profil Aluminium 2020** (`30 cm / 300 mm`)
2. **Smooth Rod Ø8.0 mm** (`20 cm / 200 mm` — rel pemandu bawah & batang piston atas)
3. **Pillow Block Bearing KFL08** (`Ø8.0 mm`)
4. **T8 Lead Screw Rod** (`20 cm / 200 mm`, `Ø8.0 mm`, lead `8 mm`)
5. **T8 Brass Flange Nut** (mur kuningan)
6. **Stepper Motor NEMA 23** (`57 × 57 mm`, baut `4× M5`)

### B. Daftar File `.stl` Komponen yang Kurang (Siap 3D Print di [`stl/`](stl/))

| File STL | Nama Komponen | Qty Cetak | Ukuran di Bed (`X × Y × Z`) | Estimasi Filamen | Keterangan |
| :--- | :--- | :---: | :---: | :---: | :--- |
| [`stl/01_end_plate_left_nema23.stl`](stl/01_end_plate_left_nema23.stl) | **End Plate Kiri — Reinforced NEMA 23** | **1 pcs** | `62.0 × 108.0 × 25.0 mm` | `~35g` | Tebal pelat `9 mm`, pilot `Ø38.6 mm`, `4× M5` jarak `47.14 mm`, sadel T-slot `16 mm` + penguat torsi. |
| [`stl/02_end_plate_right.stl`](stl/02_end_plate_right.stl) | **End Plate Kanan (KFL08 + Guide)** | **1 pcs** | `50.0 × 109.5 × 24.0 mm` | `~27g` | Dipasang pada jarak `20 cm` dari kiri di atas profil `30 cm`; memegang `KFL08` & bushing pemandu piston. |
| [`stl/03_sk8_shaft_support_2020.stl`](stl/03_sk8_shaft_support_2020.stl) | **SK8-2020 Shaft Support Ø8mm** | **2 pcs** | `29.6 × 42.5 × 12.0 mm` | `~5.1g / pcs` | Penyangga kiri & kanan Smooth Rod Ø8 mm yang mengunci langsung ke T-slot 2020. |
| [`stl/04_lm8uu_bushing_8mm.stl`](stl/04_lm8uu_bushing_8mm.stl) | **Linear Bushing LM8UU Ø8mm** | **2 pcs** | `15.0 × 15.0 × 24.0 mm` | `~1.9g / pcs` | `1×` dipasang di bawah Carriage Block, `1×` dipasang di lubang pemandu atas End Plate Kanan. |
| [`stl/05_carriage_block_8mm.stl`](stl/05_carriage_block_8mm.stl) | **Carriage Block (Flush Split-Clamp)** | **1 pcs** | `32.0 × 80.0 × 24.0 mm` | `~28g` | Blok penghubung ramping (baut M3 tanam tanpa tonjolan luar) untuk LM8UU, T8 Brass Nut, dan Batang Piston Ø8 mm. |
| [`stl/06a_coupler_6p35_to_8mm_nema23.stl`](stl/06a_coupler_6p35_to_8mm_nema23.stl) | **Heavy-Duty Coupler NEMA 23 (6.35 → 8mm)** | **1 pcs** *(cek as motor)* | `24.0 × 24.0 × 25.0 mm` | `~6.7g` | Untuk poros standar NEMA 23 **`Ø6.35 mm` (`1/4"`)** ke T8 Lead Screw Ø8 mm. |
| [`stl/06b_coupler_8_to_8mm_nema23.stl`](stl/06b_coupler_8_to_8mm_nema23.stl) | **Heavy-Duty Coupler NEMA 23 (8 → 8mm)** | **1 pcs** *(opsional)* | `24.0 × 24.0 × 25.0 mm` | `~6.3g` | Cetak varian ini **hanya jika** poros motor NEMA 23 kalian berdiameter **`Ø8.0 mm`**. |
| [`stl/07_piston_head_8mm.stl`](stl/07_piston_head_8mm.stl) | **Kepala Piston Silinder Ø26mm** | **1 pcs** | `26.0 × 26.0 × 24.0 mm` | `~6.2g` | Kepala pendorong silinder mulus dengan slot mur tanam M3 untuk mengunci ujung Batang Piston Ø8 mm. |
| [`stl/08_tnut_2020_m4.stl`](stl/08_tnut_2020_m4.stl) | **T-Nut Profil 2020 (Mur M4)** | **6–8 pcs** | `10.3 × 3.8 × 14.0 mm` | `~0.2g / pcs` | Mur T-slot 2020 cetak 3D (isi mur M4 biasa) untuk mengunci `End Plate` & `SK8` ke profil 2020. |

---

## 3. Galeri Render Komponen `.stl` (NEMA 23 Edition)

| `01_end_plate_left_nema23.stl` (1×) | `02_end_plate_right.stl` (1×) | `03_sk8_shaft_support_2020.stl` (2×) |
| :---: | :---: | :---: |
| ![01](docs/renders/01_end_plate_left_nema23.png) | ![02](docs/renders/02_end_plate_right.png) | ![03](docs/renders/03_sk8_shaft_support_2020.png) |

| `04_lm8uu_bushing_8mm.stl` (2×) | `05_carriage_block_8mm.stl` (1×) | `06a_coupler_6p35_to_8mm_nema23.stl` (1×) |
| :---: | :---: | :---: |
| ![04](docs/renders/04_lm8uu_bushing_8mm.png) | ![05](docs/renders/05_carriage_block_8mm.png) | ![06a](docs/renders/06a_coupler_6p35_to_8mm_nema23.png) |

| `07_piston_head_8mm.stl` (1×) | `08_tnut_2020_m4.stl` (6–8×) | `06b_coupler_8_to_8mm_nema23.stl` (Opsional) |
| :---: | :---: | :---: |
| ![07](docs/renders/07_piston_head_8mm.png) | ![08](docs/renders/08_tnut_2020_m4.png) | ![06b](docs/renders/06b_coupler_8_to_8mm_nema23.png) |

---

## 4. Kebutuhan Baut & Mur Standar (NEMA 23)

- **Baut & Mur M5**: `4× M5 × 20 mm` + `4× Mur M5` (mengunci motor **NEMA 23** ke `End Plate Kiri` tebal 9 mm) + `1× M5 × 16 mm` (ujung kiri profil 2020).
- **Baut & Mur M4**: `8× M4 × 12 mm` + `8× Mur M4` (untuk `End Plate Kiri`, `End Plate Kanan`, `2× SK8-2020` ke T-slot 2020 memakai `08_tnut_2020_m4.stl`) + `2× M4 × 16 mm` + `2× Mur M4` (mengunci `KFL08` ke `End Plate Kanan`).
- **Baut & Mur M3**: `4× M3 × 16 mm` + `4× Mur M3` (`T8 Brass Nut` ke `Carriage Block`), `5× M3 × 20 mm` + `5× Mur M3` (klem `2× SK8`, `1×` bawah & `2×` atas `Carriage Block`), `2× M3 × 18 mm` + `2× Mur M3` (klem `Heavy-Duty Coupler Ø24 mm`), dan `1× M3 × 10 mm` + `1× Mur M3` (pengunci `Kepala Piston`).

---

## 5. Panduan Setting Slicer 3D Print (NEMA 23 Heavy-Duty)

- **Material**: **PETG** *(sangat disarankan untuk menahan torsi NEMA 23)* atau **PLA+**.
- **Layer Height**: `0.20 mm` (`0.16 mm` disarankan untuk `04_lm8uu_bushing_8mm.stl` + oleskan sedikit *grease*/pelumas silikon pada alur dalam).
- **Walls / Perimeters**: **`4–5 walls`** (`1.6–2.0 mm`), Top/Bottom `5 layers`, **Infill**: **`40%` Gyroid / Cubic** (khusus `01_end_plate_left_nema23.stl` dan `06a/06b` coupler boleh hingga `50%` untuk kekuatan torsi ekstra).
- **Support**: **OFF / Tidak Perlu Support** (semua file `.stl` sudah menghadap rata pada `Z = 0`).
- **Total Estimasi Filamen**: Sekitar **`~118 gram`** untuk 1 set lengkap!

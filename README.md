# 3d-EB — DIY Linear Actuator / Piston (Biomedical Engineering)

Repositori desain 3D siap cetak (**3D Printing `.stl`** & editable CAD **`.step`**) untuk merakit sistem **DIY Piston / Linear Actuator** berbasis **Profil Aluminium 2020** dengan standarisasi **seluruh batang dan lubang poros Ø8.0 mm**.

![Rakitan Penuh DIY Piston](docs/renders/00_full_assembly_hero.png)
![Perspektif Belakang Rakitan](docs/renders/00_full_assembly_rear.png)

---

## 1. Struktur Folder Repositori

- **[`stl/`](stl/)** — File **`.stl` siap cetak 3D** (sudah diorientasikan rata di atas *build plate* `Z = 0`, **tanpa perlu *support*** di *slicer*!).
- **[`step/`](step/)** — File CAD standar industri **`.step`** (bisa dibuka & diedit di SolidWorks, Fusion 360, Onshape, atau FreeCAD).
- **[`cad/`](cad/)** — Source code CAD parametrik Python berbasis `build123d` ([`generate_parts.py`](cad/generate_parts.py)) & *renderer* studio ([`render_previews.py`](cad/render_previews.py)).
- **[`viewer/`](viewer/)** — Aplikasi web **3D STL & Assembly Viewer** interaktif ([`viewer/index.html`](viewer/index.html)).
- **[`docs/renders/`](docs/renders/)** — Gambar *render* 3D resolusi tinggi untuk setiap komponen dan rakitan penuh.

---

## 2. Inventaris Komponen yang Sudah Ada vs Komponen 3D Print

### A. Komponen Mekanis yang Sudah Dimiliki Kelompok
1. **1× Profil Aluminium Extrusion 2020 (T-Slot)** (`20 × 20 mm`, panjang `~250 mm`)
2. **1× Smooth Rod / As Polos #1 (`Ø8.0 mm × ~200 mm`)** — Rel pemandu bawah
3. **1× Smooth Rod / Batang Polos #2 (`Ø8.0 mm × ~200 mm`)** — **Batang Pendorong Piston (`Ø8.0 mm`)**
4. **2× SK8 Linear Shaft Support** (bore `Ø8.0 mm`, lebar alas `42 mm`, jarak lubang baut `32 mm`)
5. **1× Linear Bearing LM8UU** (`ID 8 mm × OD 15 mm × panjang 24 mm`)
6. **1× T8 Lead Screw** (`Ø8.0 mm × ~200 mm`, pitch `2 mm`, lead `8 mm`)
7. **1× T8 Brass Flange Nut** (boss `OD 10.2 mm`, flensa `OD 22 mm`, `4×` lubang `BCD 16 mm`)
8. **1× Pillow Block Flange Bearing KFL08** (bore `Ø8.0 mm`, jarak baut sayap `36.5 mm`)
9. *(Motor Penggerak Stepper **NEMA 17** + **Flexible Coupler 5mm–8mm** + Baut/Mur M3, M4, M5)*

> **Catatan Rekayasa Penting:**
> - Karena lebar **SK8** (`42 mm`, jarak baut `32 mm`) lebih lebar dari **Profil Aluminium 2020** (`20 mm`), disediakan **`01_sk8_2020_adapter.stl`** agar SK8 mengunci lurus dan kokoh ke T-slot 2020.
> - Karena panjang **Profil Aluminium 2020** (`~250 mm`) lebih panjang daripada **T8 Lead Screw & As Polos** (`~200 mm`), **`03_end_plate_right_guide.stl`** dirancang dengan **Terowongan Geser (*Sliding Pass-Through Saddle*)** sehingga posisinya bisa digeser sepanjang profil 2020 menyesuaikan panjang aktual T8 Lead Screw tanpa perlu memotong profil! Kedua End Plate juga memiliki lubang tembus `Ø8.7 mm` pada sumbu as polos bawah (`Y = 37 mm`) agar as polos `200 mm` bebas keluar-masuk.

---

### B. Daftar File `.stl` yang Perlu Di-3D Print (`stl/`)

#### Komponen Utama (Wajib Dicetak)

| File STL | Nama Komponen | Qty Cetak | Ukuran di Bed (`X × Y × Z`) | Estimasi Filamen | Fungsi Utama |
| :--- | :--- | :---: | :---: | :---: | :--- |
| [`stl/01_sk8_2020_adapter.stl`](stl/01_sk8_2020_adapter.stl) | **SK8-to-2020 Saddle Adapter** | **2 pcs** | `44.0 × 15.0 × 18.0 mm` | `~5g / pcs` | Dudukan sadel + *nut trap* M5 untuk memasang 2× SK8 ke atas profil 2020. |
| [`stl/02_end_plate_left_motor.stl`](stl/02_end_plate_left_motor.stl) | **End Plate Kiri (Motor Mount)** | **1 pcs** | `52.0 × 111.0 × 30.0 mm` | `~41g` | Dudukan motor NEMA 17 (`Y = 72 mm`), lubang lolos as Ø8 mm (`Y = 37 mm`), sadel 2020 + 2 sirip penguat segitiga. |
| [`stl/03_end_plate_right_guide.stl`](stl/03_end_plate_right_guide.stl) | **End Plate Kanan (KFL08 + Guide Ø8mm)** | **1 pcs** | `54.0 × 131.8 × 24.0 mm` | `~47g` | Pelat ujung kanan sistem geser sepanjang rel 2020 untuk bearing KFL08 (`Y = 72 mm`) & rumah pemandu batang piston Ø8 mm (`Y = 98 mm`). |
| [`stl/04_carriage_block_8mm.stl`](stl/04_carriage_block_8mm.stl) | **Carriage Block Penghubung (All Ø8mm)** | **1 pcs** | `34.0 × 95.0 × 25.0 mm` | `~32g` | Menyatukan klem LM8UU (`Y = 37 mm`), T8 Brass Nut (`Y = 72 mm`), dan klem jepit ganda **Batang Piston Ø8 mm** (`Y = 98 mm`). |
| [`stl/05_piston_head_8mm.stl`](stl/05_piston_head_8mm.stl) | **Kepala Piston (Ø8mm Split Clamp)** | **1 pcs** | `28.0 × 28.0 × 26.0 mm` | `~7g` | Kepala pendorong `Ø28 mm` dengan klem baut M3 untuk ujung depan batang piston polos Ø8 mm. |
| [`stl/06_base_foot_2020.stl`](stl/06_base_foot_2020.stl) | **Kaki Penopang Meja (Base Foot 2020)** | **2 pcs** | `76.0 × 20.0 × 18.0 mm` | `~12g / pcs` | Kaki dudukan lebar agar rangka 2020 berdiri stabil & memberi jarak bebas `6 mm` di bawah End Plate. |
| [`stl/07_bushing_sleeve_8mm.stl`](stl/07_bushing_sleeve_8mm.stl) | **Bushing Pemandu Batang Piston Ø8mm** | **1 pcs** *(+1 cadangan)* | `18.0 × 18.0 × 25.6 mm` | `~2.2g` | Selongsong *low-friction* (`ID 8.35 mm → OD 15.0 mm`) yang dipasang ke lubang atas End Plate Kanan (juga kompatibel langsung dengan LM8UU ke-2 bila ada). |

#### Komponen Pendukung / Cadangan (Opsional — Cetak Bila Belum Punya)

| File STL | Nama Komponen | Qty Saran | Ukuran di Bed | Kapan Dicetak? |
| :--- | :--- | :---: | :---: | :--- |
| [`stl/08a_tnut_2020_m4.stl`](stl/08a_tnut_2020_m4.stl) | **T-Nut Profil 2020 (Mur M4)** | `6–8 pcs` | `10.3 × 3.8 × 14.0 mm` | Cetak bila belum punya *metal T-nut 2020*; cukup isi dengan mur segi enam M4 biasa dari toko bangunan. |
| [`stl/08b_tnut_2020_m3.stl`](stl/08b_tnut_2020_m3.stl) | **T-Nut Profil 2020 (Mur M3)** | `6–8 pcs` | `10.3 × 3.8 × 14.0 mm` | Alternatif T-nut 2020 jika memakai baut & mur M3. |
| [`stl/09a_coupler_5_to_8mm_backup.stl`](stl/09a_coupler_5_to_8mm_backup.stl) | **Coupler Cadangan 5mm → 8mm** | `1 pcs` | `20.0 × 24.0 × 26.0 mm` | Cadangan darurat penyambung as motor `Ø5 mm` (NEMA 17) ke T8 Lead Screw `Ø8 mm` bila *flexible coupler* logam belum ada. |
| [`stl/09b_coupler_8_to_8mm_backup.stl`](stl/09b_coupler_8_to_8mm_backup.stl) | **Coupler Cadangan 8mm → 8mm** | `1 pcs` | `20.0 × 24.0 × 26.0 mm` | Cadangan darurat bila poros motor yang digunakan juga berdiameter `Ø8 mm`. |

---

## 3. Galeri Preview Komponen `.stl`

| `01_sk8_2020_adapter.stl` (2×) | `02_end_plate_left_motor.stl` (1×) | `03_end_plate_right_guide.stl` (1×) |
| :---: | :---: | :---: |
| ![01](docs/renders/01_sk8_2020_adapter.png) | ![02](docs/renders/02_end_plate_left_motor.png) | ![03](docs/renders/03_end_plate_right_guide.png) |

| `04_carriage_block_8mm.stl` (1×) | `05_piston_head_8mm.stl` (1×) | `06_base_foot_2020.stl` (2×) |
| :---: | :---: | :---: |
| ![04](docs/renders/04_carriage_block_8mm.png) | ![05](docs/renders/05_piston_head_8mm.png) | ![06](docs/renders/06_base_foot_2020.png) |

| `07_bushing_sleeve_8mm.stl` (1×) | `08a_tnut_2020_m4.stl` (Opsional) | `09a_coupler_5_to_8mm_backup.stl` (Opsional) |
| :---: | :---: | :---: |
| ![07](docs/renders/07_bushing_sleeve_8mm.png) | ![08a](docs/renders/08a_tnut_2020_m4.png) | ![09a](docs/renders/09a_coupler_5_to_8mm_backup.png) |

---

## 4. Rekomendasi Setting 3D Printing (Cura / Bambu Studio / PrusaSlicer / OrcaSlicer)

Seluruh file di folder [`stl/`](stl/) **sudah diputar otomatis ke orientasi cetak terbaik (`Flat on Z = 0`)**:
- **Material**: **PETG** *(paling direkomendasikan untuk komponen mekanis)* atau **PLA+ / Tough PLA**.
- **Nozzle & Layer Height**: Nozzle `0.4 mm`, Layer Height **`0.20 mm`**.
- **Wall / Perimeters**: **`4 walls`** (`1.6 mm`) agar rumah baut & klem jepit (*split clamp*) sangat kuat.
- **Top / Bottom Shells**: `5 layers` (`1.0 mm`).
- **Infill**: **`35% – 40%` Gyroid** atau **Cubic**.
- **Supports**: **OFF (Tidak perlu support sama sekali!)** — seluruh *overhang*, lubang baut, dan kantong mur dirancang mandiri untuk FDM.
- *(Khusus `07_bushing_sleeve_8mm.stl`: gunakan Layer Height `0.16 mm` dan beri sedikit pelumas/grease silikon/PTFE pada bagian dalam alur mikro agar gerakan batang piston Ø8 mm ekstra licin).*

---

## 5. Daftar Baut & Mur Standar yang Diperlukan

- **Baut & Mur M3**:
  - `4× M3 × 10 mm` — mengunci motor NEMA 17 ke `End Plate Kiri`
  - `4× M3 × 16 mm` + `4× Mur M3` — mengunci flensa `T8 Brass Nut` ke `Carriage Block`
  - `6× M3 × 20 mm` + `6× Mur M3` — mengencangkan seluruh klem jepit (*split clamp*): `2×` bawah Carriage (LM8UU), `2×` atas Carriage (Batang Piston Ø8 mm), `1×` atas End Plate Kanan (Bushing/LM8UU), `1×` Kepala Piston Ø8 mm.
- **Baut & Mur M4 / M5**:
  - `4× M5 × 16 mm` + `4× Mur M5` (atau M4) — mengunci `2× SK8` ke `2× SK8 Adapter`
  - `2× M4 × 16 mm` + `2× Mur M4` — mengunci `KFL08` ke `End Plate Kanan`
  - `8–10× M4 × 12 mm` + T-Nut 2020 (bisa pakai `08a_tnut_2020_m4.stl` + mur M4 biasa) — mengunci `SK8 Adapter`, `End Plate Kiri`, `End Plate Kanan`, dan `Base Foot` ke alur T-slot profil 2020.

---

## 6. Urutan Perakitan Singkat

1. **Pasang Kaki & End Plate Kiri**: Geser `2× Base Foot` ke alur bawah profil 2020, lalu pasang `End Plate Kiri` rata di ujung kiri profil 2020. Baut motor NEMA 17 + Coupler di `End Plate Kiri`.
2. **Pasang Rel Bawah Ø8 mm**: Kunci `2× SK8 Adapter` + `2× SK8` di atas profil 2020. Masukkan **As Polos #1 (Ø8 mm)** melewati lubang bawah End Plate & kedua SK8, **masukkan `LM8UU` di tengahnya**, lalu kencangkan baut penjepit SK8.
3. **Pasang End Plate Kanan & Bearing KFL08**: Geser `End Plate Kanan` masuk dari ujung kanan profil 2020 hingga jaraknya pas dengan ujung **T8 Lead Screw** (`~192 mm` dari kiri). Baut `KFL08` secara horizontal di sisi luar `End Plate Kanan`. Masukkan `07_bushing_sleeve_8mm` (atau `LM8UU` ke-2) ke lubang pemandu atas `End Plate Kanan` lalu kencangkan baut klem M3-nya.
4. **Pasang T8 Lead Screw & Carriage Block**: Pasang `T8 Brass Nut` pada `T8 Lead Screw`, hubungkan ujung kiri ulir ke Coupler motor dan ujung kanan menembus `KFL08`. Jepitkan `Carriage Block` ke `LM8UU` bawah dan bautkan ke flensa `T8 Brass Nut`.
5. **Pasang Batang Piston Ø8 mm & Kepala Piston**: Masukkan **Batang Polos #2 (Ø8 mm)** menembus bushing atas `End Plate Kanan` hingga masuk penuh ke klem atas `Carriage Block`, kencangkan `2×` baut M3 klem atas Carriage, lalu pasang `Kepala Piston` di ujung depan batang piston Ø8 mm. Sistem siap diuji!

---

## 7. Menjalankan Ulang Generator CAD / Viewer 3D

```bash
# Regenerasi seluruh file STL, STEP, GLB + verifikasi zero-collision
python3 cad/generate_parts.py

# Render ulang gambar studio ke docs/renders/
xvfb-run -a python3 cad/render_previews.py

# Jalankan server lokal untuk membuka 3D Viewer interaktif (viewer/index.html)
serve . -l 8080
```

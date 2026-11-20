# 2-D Path Tracing with Inverse Kinematics (Versi Python)

Re-implementasi contoh MATLAB Robotics System Toolbox **"2-D Path Tracing with Inverse Kinematics"**
(https://www.mathworks.com/help/robotics/ug/2d-inverse-kinematics-example.html) menggunakan Python
dalam bentuk **Jupyter Notebook**.

Dokumen ini punya dua fungsi:
1. **Penjelasan proyek** — untuk pembaca (dosen, teman sekelas, saya sendiri).
2. **Instruksi kerja untuk Claude Code** — lihat bagian [Instruksi untuk Claude Code](#instruksi-untuk-claude-code).

---

## 1. Penjelasan Proyek

### 1.1 Apa yang dilakukan proyek ini?
Sebuah lengan robot planar **2 derajat kebebasan (2-DOF)** dengan dua sendi putar (revolute)
diperintahkan agar ujung lengannya (*end-effector* / *tool*) **menggambar sebuah lingkaran** di bidang XY.
Kita hanya tahu *posisi ujung yang diinginkan* di setiap waktu; tugas program adalah mencari
**sudut sendi** yang menghasilkan posisi itu. Inilah **Inverse Kinematics (IK)**.

| Konsep | Input | Output |
|---|---|---|
| Forward Kinematics (FK) | sudut sendi (q1, q2) | posisi ujung (x, y) |
| Inverse Kinematics (IK) | posisi ujung (x, y) | sudut sendi (q1, q2) |

### 1.2 Model robot
```
base ──(joint1, revolute)── link1 ──(joint2, revolute)── link2 ──(fixed)── tool
```
- Panjang link: `L1 = 0.3`, `L2 = 0.3` (satuan meter, mengikuti contoh MATLAB).
- Hanya 2 sendi yang bergerak → robot hanya bisa mengatur **posisi x dan y**, bukan orientasi.

### 1.3 Forward Kinematics
```
x = L1·cos(q1) + L2·cos(q1 + q2)
y = L1·sin(q1) + L2·sin(q1 + q2)
```

### 1.4 Inverse Kinematics analitik (hukum cosinus)
```
c2 = (x² + y² − L1² − L2²) / (2·L1·L2)        # harus di rentang [-1, 1], kalau tidak → di luar jangkauan
s2 = ±sqrt(1 − c2²)                            # + = elbow-down, − = elbow-up (pilih konsisten)
q2 = atan2(s2, c2)
q1 = atan2(y, x) − atan2(L2·s2, L1 + L2·c2)
```

### 1.5 Inverse Kinematics numerik (meniru solver MATLAB)
MATLAB memakai `inverseKinematics` (solver iteratif) dengan bobot `[0 0 0 1 1 0]`, artinya:
abaikan orientasi (3 angka pertama) dan posisi z, **hanya cocokkan x dan y**.
Di Python ini ditiru dengan meminimalkan error posisi:
```
minimize || FK(q) − [x_target, y_target] ||²
```
menggunakan `scipy.optimize.least_squares`, dengan **tebakan awal = solusi titik sebelumnya**
(sama seperti `qInitial = qSol` di MATLAB) agar gerakan mulus dan tidak "melompat" ke konfigurasi siku lain.

### 1.6 Lintasan
Lingkaran di bidang XY, sama dengan contoh MATLAB:
- `t = 0 : 0.2 : 10` detik → 51 titik
- `center = [0.3, 0.1]`, `radius = 0.15`
- `theta = t · (2π / t_akhir)`
- `points = center + radius · [cos(theta), sin(theta)]`

Cek jangkauan: jarak titik terjauh dari base ≈ 0.47 m dan terdekat ≈ 0.17 m, keduanya di dalam
workspace robot (0 – 0.6 m), jadi semua titik bisa dicapai.

### 1.7 Pemetaan MATLAB → Python

| MATLAB | Python |
|---|---|
| `rigidBodyTree`, `rigidBody`, `rigidBodyJoint` | konstanta `L1`, `L2` + fungsi `forward_kinematics(q)` |
| `homeConfiguration(robot)` | `q0 = np.array([0.0, 0.0])` |
| `inverseKinematics` + `weights=[0 0 0 1 1 0]` | `ik_analytic()` dan `ik_numeric()` (scipy, hanya x–y) |
| `qInitial = qSol` | tebakan awal = solusi sebelumnya di loop |
| `show(robot, q)`, `view(2)` | gambar link dengan `matplotlib` (2-D) |
| loop animasi + `rateControl` | `matplotlib.animation.FuncAnimation` |

---

## 2. Struktur File (target)

```
2d-ik-path-tracing/
├── README.md                     # dokumen ini
├── requirements.txt
├── ik_2d_path_tracing.ipynb      # notebook utama
└── outputs/
    ├── trajectory.png            # lintasan target vs hasil
    ├── joint_angles.png          # q1, q2 terhadap waktu
    └── ik_animation.gif          # animasi lengan menggambar lingkaran
```

---

## Instruksi untuk Claude Code

> Claude Code: kerjakan langkah di bawah secara berurutan. Tulis penjelasan (markdown cell) dalam
> **Bahasa Indonesia**, kode dan nama variabel dalam bahasa Inggris. Jaga notebook tetap sederhana
> dan mudah dibaca mahasiswa — jangan menambah fitur di luar daftar ini tanpa bertanya.

### Langkah 0 — Setup
- Buat `requirements.txt` berisi: `numpy`, `matplotlib`, `scipy`, `pillow`, `jupyter`.
- Buat folder `outputs/`.

### Langkah 1 — Notebook `ik_2d_path_tracing.ipynb`
Susun notebook dengan bagian-bagian berikut (setiap bagian diawali markdown cell penjelasan singkat):

1. **Pendahuluan** — ringkasan tujuan (ambil dari bagian 1.1 README) dan tabel FK vs IK.
2. **Import & parameter** — `numpy`, `matplotlib`, `scipy.optimize.least_squares`;
   `L1 = 0.3`, `L2 = 0.3`.
3. **Forward kinematics** — fungsi `forward_kinematics(q) -> (elbow_xy, tool_xy)`.
   Tampilkan satu plot robot pada konfigurasi home `q = [0, 0]`.
4. **Lintasan lingkaran** — buat `t`, `theta`, `points` persis seperti bagian 1.6. Plot lintasannya.
5. **IK analitik** — fungsi `ik_analytic(x, y, elbow="down")`:
   - beri `ValueError` jika titik di luar jangkauan (|c2| > 1);
   - pakai satu konfigurasi siku secara konsisten.
6. **IK numerik** — fungsi `ik_numeric(x, y, q_init)` dengan `least_squares`
   (residual = FK(q) − target, hanya x dan y). Di loop, `q_init` = solusi sebelumnya; titik pertama
   memakai `q0 = [0, 0]`.
7. **Selesaikan seluruh lintasan** — simpan hasil ke `qs_analytic` dan `qs_numeric` (shape `(51, 2)`).
8. **Validasi** —
   - hitung error posisi FK(q) vs target untuk kedua metode (tampilkan max & mean error);
   - bandingkan `qs_analytic` vs `qs_numeric` (beda sudut maksimum, setelah di-*wrap* ke [-π, π]);
   - `assert` error posisi max < 1e-6 m.
9. **Plot hasil** —
   - `outputs/trajectory.png`: lintasan target (garis hitam) + posisi tool hasil IK (titik);
   - `outputs/joint_angles.png`: q1 dan q2 (derajat) terhadap waktu.
10. **Animasi** — `FuncAnimation` yang menggambar base, link1, link2, tool, lintasan target,
    dan jejak tool. Sumbu `[-0.1, 0.7] × [-0.3, 0.5]`, aspek rasio sama (seperti `axis` di MATLAB).
    - Simpan ke `outputs/ik_animation.gif` (writer `pillow`, ~20 fps).
    - Tampilkan juga inline dengan `HTML(anim.to_jshtml())`.
11. **Kesimpulan** — 3–5 poin: perbedaan IK analitik vs numerik, pentingnya tebakan awal,
    dan keterbatasan robot 2-DOF (tidak bisa mengatur orientasi).

### Langkah 2 — Jalankan & periksa
- Jalankan notebook dari awal sampai akhir (`jupyter nbconvert --to notebook --execute --inplace ik_2d_path_tracing.ipynb`).
- Pastikan tidak ada error, assert lolos, dan ketiga file di `outputs/` terbentuk.
- Buka `trajectory.png` dan pastikan titik hasil berada tepat di atas lingkaran target.

### Kriteria selesai
- [ ] Notebook berjalan bersih dari atas ke bawah tanpa error.
- [ ] Error posisi kedua metode < 1e-6 m.
- [ ] Hasil analitik dan numerik konsisten (konfigurasi siku sama, tidak ada lompatan sudut).
- [ ] `trajectory.png`, `joint_angles.png`, `ik_animation.gif` ada di `outputs/`.
- [ ] Semua markdown cell berbahasa Indonesia dan menjelaskan langkahnya.

---

## 3. Cara Menjalankan (untuk pengguna)
```bash
pip install -r requirements.txt
jupyter notebook ik_2d_path_tracing.ipynb
```

## 4. Referensi
- MathWorks, *2-D Path Tracing with Inverse Kinematics* — https://www.mathworks.com/help/robotics/ug/2d-inverse-kinematics-example.html
- P. Corke, *Robotics, Vision and Control* (bab kinematika lengan planar).

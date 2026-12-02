# Panduan Belajar Lengkap: 2-D Path Tracing with Inverse Kinematics

Panduan ini dibuat supaya kamu **paham setiap file dan setiap baris kode** di proyek ini, lalu
bisa mempresentasikannya dengan percaya diri.

**Cara memakai panduan ini:**
1. Baca **Bagian 1–2** dulu untuk melihat gambaran besar dan isi setiap file.
2. Pelajari **Bagian 3–5** (matematika dan konsep). Kerjakan contoh hitungan dengan kalkulator.
3. Buka notebook di samping panduan ini, lalu ikuti **Bagian 6** (bedah kode sel per sel).
4. Coba **Bagian 9** (eksperimen). Mengubah kode sendiri adalah cara tercepat untuk paham.
5. Latih **Bagian 10–12** (tanya-jawab dan presentasi) menjelang hari H.

> Semua angka di panduan ini diambil dari hasil menjalankan kode proyek, bukan perkiraan.

---

## Daftar Isi
0. [Ringkasan satu menit](#0-ringkasan-satu-menit)
1. [Peta file proyek](#1-peta-file-proyek)
2. [Alur kerja program dari awal sampai akhir](#2-alur-kerja-program-dari-awal-sampai-akhir)
3. [Bekal matematika](#3-bekal-matematika)
4. [Konsep robotika](#4-konsep-robotika)
5. [Rumus, penurunan, dan contoh hitungan](#5-rumus-penurunan-dan-contoh-hitungan)
6. [Bedah notebook sel per sel](#6-bedah-notebook-sel-per-sel)
7. [Contekan fungsi numpy, scipy, dan matplotlib](#7-contekan-fungsi-numpy-scipy-dan-matplotlib)
8. [Hasil dan cara membaca file output](#8-hasil-dan-cara-membaca-file-output)
9. [Eksperimen untuk memperdalam pemahaman](#9-eksperimen-untuk-memperdalam-pemahaman)
10. [Latihan tanya-jawab](#10-latihan-tanya-jawab)
11. [Alur presentasi](#11-alur-presentasi)
12. [Checklist dan glosarium](#12-checklist-dan-glosarium)

---

## 0. Ringkasan satu menit

> Kami punya lengan robot dua sendi di bidang datar dan ingin ujungnya menggambar lingkaran.
> Yang kami tahu hanya **posisi ujung yang diinginkan** di tiap waktu, jadi kami harus mencari
> **sudut sendi** yang menghasilkan posisi itu. Masalah ini disebut **inverse kinematics (IK)**.
> Kami menyelesaikannya dengan dua cara: **rumus langsung (analitik)** dan **optimasi iteratif
> (numerik)** yang meniru solver MATLAB. Kedua cara memberi hasil yang sama, dengan error posisi
> jauh di bawah 1 mikrometer. Gerakannya juga mulus karena solusi titik sebelumnya dipakai sebagai
> tebakan awal untuk titik berikutnya.

---

## 1. Peta file proyek

```
ai-dan-robotika/
├── README.md                  ← deskripsi proyek + instruksi kerja
├── BELAJAR.md                 ← panduan ini
├── requirements.txt           ← daftar library Python yang dibutuhkan
├── ik_2d_path_tracing.ipynb   ← NOTEBOOK UTAMA (semua kode ada di sini)
└── outputs/                   ← hasil yang dibuat otomatis oleh notebook
    ├── trajectory.png
    ├── joint_angles.png
    └── ik_animation.gif
```

### 1.1 `README.md`
Punya dua fungsi:
- **Penjelasan proyek:** apa itu FK/IK, model robot, rumus, lintasan, dan tabel padanan MATLAB → Python.
- **Spesifikasi kerja:** daftar langkah yang harus dipenuhi notebook (bagian 1–11) dan *kriteria selesai*.

Kalau dosen bertanya "apa target proyek ini?", jawabannya ada di bagian *Kriteria selesai* README:
notebook berjalan bersih, error < 1e-6 m, hasil analitik dan numerik konsisten, ketiga file output ada,
dan semua penjelasan berbahasa Indonesia.

### 1.2 `requirements.txt`
```
numpy
matplotlib
scipy
pillow
jupyter
```
| Library | Dipakai untuk |
|---|---|
| `numpy` | Array, trigonometri (`cos`, `sin`, `arctan2`), operasi vektor |
| `matplotlib` | Plot gambar dan animasi (`FuncAnimation`) |
| `scipy` | `scipy.optimize.least_squares`, solver untuk IK numerik |
| `pillow` | "Mesin" penulis file GIF (`writer="pillow"`) |
| `jupyter` | Membuka dan menjalankan notebook `.ipynb` |

Pasang semuanya dengan `pip install -r requirements.txt`.

### 1.3 `ik_2d_path_tracing.ipynb`
File notebook Jupyter. Isinya **20 sel**: 11 sel markdown (penjelasan) dan 9 sel kode, yang
membentuk 11 bagian sesuai README. Notebook ini juga menyimpan **output** setiap sel (teks, gambar,
dan animasi). Karena animasinya ikut tersimpan di dalam file, ukurannya sekitar 2.4 MB.

> Sebenarnya file `.ipynb` adalah file teks berformat JSON. Isinya daftar sel; setiap sel punya
> tipe (`markdown`/`code`), isi (`source`), dan hasil (`outputs`). Jupyter menampilkannya sebagai
> halaman yang rapi.

### 1.4 Folder `outputs/`
Dibuat otomatis oleh `os.makedirs("outputs", exist_ok=True)` di sel import. Isinya ditulis ulang
setiap kali notebook dijalankan.

| File | Dibuat di bagian | Isi |
|---|---|---|
| `trajectory.png` | 9 | Lingkaran target dan posisi tool hasil IK |
| `joint_angles.png` | 9 | Grafik q1 dan q2 (derajat) terhadap waktu |
| `ik_animation.gif` | 10 | Animasi 51 frame, 20 fps, sekitar 2.5 detik |

### 1.5 Cara menjalankan
```bash
pip install -r requirements.txt
jupyter notebook ik_2d_path_tracing.ipynb          # buka di browser, lalu Run All
# atau jalankan tanpa membuka browser:
python -m jupyter nbconvert --to notebook --execute --inplace ik_2d_path_tracing.ipynb
```
> Di laptop ini perintah `jupyter` tidak langsung dikenali terminal, jadi pakai `python -m jupyter ...`.

---

## 2. Alur kerja program dari awal sampai akhir

```
 Parameter robot          Lintasan target
 L1 = 0.3, L2 = 0.3       51 titik lingkaran (points)
        │                          │
        └────────────┬─────────────┘
                     ▼
     ┌──────── untuk setiap titik (x, y) ────────┐
     │  ik_analytic(x, y)  → qs_analytic[i]      │
     │  ik_numeric(x, y, q_init) → qs_numeric[i] │
     │  q_init = qs_numeric[i]   (warm start)    │
     └───────────────────────────────────────────┘
                     │
                     ▼
     Validasi: FK(q) harus kembali ke (x, y)
     error < 1e-6 m?  analitik ≈ numerik?
                     │
                     ▼
     Plot (trajectory.png, joint_angles.png)
     Animasi (ik_animation.gif)
```

**Ide kuncinya:** IK menghasilkan sudut, lalu kita **cek balik dengan FK**. Kalau FK dari sudut
hasil IK jatuh tepat di titik target, berarti IK-nya benar. Inilah alasan FK ditulis duluan:
FK dipakai sebagai alat uji.

---

## 3. Bekal matematika

### 3.1 Radian dan derajat
- Komputer (numpy) bekerja dalam **radian**. 180° = π rad ≈ 3.1416 rad.
- Konversi: `derajat = radian × 180/π`, di kode memakai `np.degrees(...)`.
- Contoh: q2 = 1.389 rad = 79.6°.

### 3.2 Sin dan cos sebagai koordinat
Sebuah batang sepanjang L yang membentuk sudut θ terhadap sumbu x punya ujung di:
```
(L·cos θ, L·sin θ)
```
Seluruh forward kinematics dibangun dari fakta sederhana ini.

### 3.3 `atan2(y, x)`, bukan `atan(y/x)`
`atan2` mengembalikan sudut dari sumbu x ke titik (x, y), dalam rentang **(−π, π]**.

| Titik | `atan(y/x)` | `atan2(y, x)` | Benar? |
|---|---|---|---|
| (1, 1) | 45° | 45° | keduanya benar |
| (−1, −1) | 45° ✗ | −135° ✓ | `atan` salah kuadran |
| (0, 1) | error (bagi 0) | 90° ✓ | `atan` gagal |

Karena itu robotika selalu memakai `atan2`.

### 3.4 Hukum cosinus
Untuk segitiga dengan sisi a, b, c, di mana γ adalah sudut di depan sisi c:
```
c² = a² + b² − 2ab·cos γ
```
Ini dasar IK analitik (lihat 5.2).

### 3.5 Identitas trigonometri
- `sin²θ + cos²θ = 1`, sehingga kalau cos diketahui, `sin = ±√(1 − cos²)`. Tanda ± inilah sumber dua solusi IK.
- `cos(π − θ) = −cos θ`, dipakai saat menurunkan hukum cosinus untuk robot.

### 3.6 Norma (panjang vektor)
`‖(a, b)‖ = √(a² + b²)`. Di kode: `np.linalg.norm(v)`.
Error posisi = norma dari selisih (posisi hasil − posisi target).

### 3.7 Least squares (kuadrat terkecil)
Kalau tidak ada rumus untuk mencari q, kita **mencarinya** dengan meminimalkan jumlah kuadrat error:
```
cost(q) = ½ · (ex² + ey²),   ex = x_FK(q) − x_target,  ey = y_FK(q) − y_target
```
Solver mulai dari tebakan awal, menghitung ke arah mana q harus digeser agar cost turun, menggeser
q, lalu mengulanginya sampai cost ≈ 0. Kenapa error dikuadratkan? Supaya selalu positif, error besar
dihukum lebih berat, dan fungsinya mulus sehingga mudah diturunkan.

---

## 4. Konsep robotika

### 4.1 Istilah penting
| Istilah | Arti sederhana |
|---|---|
| **Link** | Batang lengan robot. Di sini ada 2, masing-masing 0.3 m. |
| **Joint revolute** | Sendi putar seperti engsel. Nilainya berupa sudut. |
| **DOF (degree of freedom)** | Jumlah sendi yang bisa digerakkan. Robot ini **2-DOF**. |
| **End-effector / tool** | Ujung lengan yang "menggambar". |
| **Base** | Pangkal robot, diam di titik (0, 0). |
| **Konfigurasi** | Kumpulan sudut sendi, `q = [q1, q2]`. |
| **Workspace** | Semua titik yang bisa dicapai tool. Di sini berupa piringan berjari-jari 0.6 m (karena L1 = L2, titik pusat (0, 0) juga bisa dicapai saat lengan terlipat). |
| **Lintasan (trajectory)** | Deretan titik target yang harus dilewati tool terhadap waktu. |

### 4.2 Model robot
```
base ──(joint1, revolute)── link1 ──(joint2, revolute)── link2 ──(fixed)── tool
```
- **q1** = sudut link1 terhadap sumbu x (absolut).
- **q2** = sudut link2 **terhadap arah link1** (relatif). Kalau q2 = 0, lengan lurus.
- Sudut link2 terhadap sumbu x = **q1 + q2**.

### 4.3 FK vs IK
| | Input | Output | Banyak jawaban |
|---|---|---|---|
| **Forward Kinematics** | sudut (q1, q2) | posisi (x, y) | Selalu tepat 1 |
| **Inverse Kinematics** | posisi (x, y) | sudut (q1, q2) | 0 (di luar jangkauan), 1 (tepat di batas), 2 (umumnya), atau tak hingga (di titik (0, 0)) |

Analogi: FK menjawab *"kalau bahu dan siku saya tekuk segini, tangan saya di mana?"*.
IK menjawab *"saya mau mengambil gelas di sana, bahu dan siku harus ditekuk berapa?"*.

### 4.4 Dua solusi: elbow-down dan elbow-up
Contoh nyata untuk titik pertama lintasan (0.45, 0.1):

| | q1 | q2 | Posisi siku |
|---|---|---|---|
| **Elbow-down** (dipakai) | −27.27° | +79.60° | (0.267, −0.137), di bawah |
| **Elbow-up** | +52.33° | −79.60° | (0.183, 0.237), di atas |

```
        elbow-up
           o (0.18, 0.24)
          / \
         /   \
 base ●─/─ ─ ─●  tool (0.45, 0.10)
         \   /
          \ /
           o (0.27, −0.14)
        elbow-down
```
Perhatikan bahwa **q2 kedua solusi sama besar, hanya berbeda tanda**. Di proyek ini:
**q2 > 0 berarti elbow-down**, dan **q2 < 0 berarti elbow-up**.

### 4.5 Singularitas
Singularitas adalah konfigurasi di mana robot **kehilangan kemampuan bergerak ke suatu arah**.
Pada robot 2-link, ini terjadi ketika `sin q2 = 0`:
- **q2 = 0:** lengan lurus, tool di batas luar workspace (0.6 m). Robot tidak bisa bergerak menjauh.
- **q2 = ±π:** lengan terlipat penuh.

Secara matematis, singularitas ditandai determinan **Jacobian** yang bernilai nol:
```
J = [ −L1·sin q1 − L2·sin(q1+q2)    −L2·sin(q1+q2) ]
    [  L1·cos q1 + L2·cos(q1+q2)     L2·cos(q1+q2) ]

det J = L1 · L2 · sin q2
```
Jacobian menjelaskan "kalau sudut digeser sedikit, tool bergeser ke mana". Selama lintasan, q2
berada di antara **78° dan 148°**, jauh dari 0° dan 180°, jadi robot **tidak pernah melewati singularitas**.

> Catatan: `q0 = [0, 0]` (tebakan awal titik pertama) **adalah** konfigurasi singular, karena
> lengannya lurus. Ini akan dibahas lagi di Bagian 9.

### 4.6 Kenapa 2-DOF tidak bisa mengatur orientasi
Setiap sendi memberi satu "kenop" yang bisa diputar. Posisi (x, y) sudah membutuhkan 2 kenop.
Orientasi tool (ke mana ujungnya menghadap) adalah besaran ke-3, jadi butuh sendi ke-3.
Pada robot ini orientasi tool = q1 + q2, dan nilainya **otomatis ikut** ditentukan oleh posisi.

---

## 5. Rumus, penurunan, dan contoh hitungan

### 5.1 Forward Kinematics
```
siku:  xe = L1·cos q1                 ye = L1·sin q1
tool:  x  = xe + L2·cos(q1 + q2)      y  = ye + L2·sin(q1 + q2)
```
**Contoh 1 (home):** q = [0, 0], sehingga siku = (0.3, 0) dan tool = (0.3 + 0.3, 0) = **(0.6, 0)**.
**Contoh 2:** q = [−27.27°, 79.60°], sehingga q1 + q2 = 52.33°.
- siku = (0.3·cos(−27.27°), 0.3·sin(−27.27°)) = (0.267, −0.137)
- tool = (0.267 + 0.3·cos 52.33°, −0.137 + 0.3·sin 52.33°) = (0.267 + 0.183, −0.137 + 0.237) = **(0.45, 0.10)** ✓

### 5.2 Penurunan IK analitik

**Langkah 1, mencari q2.** Base, siku, dan tool membentuk segitiga dengan sisi L1, L2, dan
r = jarak base ke tool, di mana `r² = x² + y²`. Sudut di dalam segitiga pada siku adalah (π − q2).
Dengan hukum cosinus:
```
r² = L1² + L2² − 2·L1·L2·cos(π − q2)
   = L1² + L2² + 2·L1·L2·cos q2

⇒  c2 = cos q2 = (x² + y² − L1² − L2²) / (2·L1·L2)
```
- **Syarat dapat dicapai:** −1 ≤ c2 ≤ 1. Kalau |c2| > 1, tidak ada sudut yang memenuhi, artinya titik di luar jangkauan.
- `s2 = sin q2 = ±√(1 − c2²)` (dua kemungkinan tanda, yaitu dua solusi).
- `q2 = atan2(s2, c2)`. Dipakai `atan2`, bukan `acos(c2)`, supaya tanda s2 ikut terbawa.

**Langkah 2, mencari q1.**
```
q1 = atan2(y, x) − atan2(L2·s2, L1 + L2·c2)
     └── α ──┘     └────── β ──────┘
```
- **α** = sudut garis base→tool terhadap sumbu x.
- **β** = sudut antara link1 dan garis base→tool. Asalnya: kalau link1 dianggap sebagai "sumbu x
  lokal", tool berada di (L1 + L2·c2, L2·s2), dan sudut titik itu adalah β.
- Link1 berada β di bawah garis base→tool (untuk elbow-down), sehingga q1 = α − β.

### 5.3 Contoh hitungan lengkap (titik pertama, x = 0.45, y = 0.1)
Coba ikuti dengan kalkulator:

| Langkah | Hitungan | Hasil |
|---|---|---|
| r² | 0.45² + 0.1² = 0.2025 + 0.01 | 0.2125 |
| c2 | (0.2125 − 0.09 − 0.09) / (2·0.3·0.3) = 0.0325 / 0.18 | 0.18056 |
| cek | \|0.18056\| ≤ 1 | dapat dicapai ✓ |
| s2 | +√(1 − 0.18056²) | 0.98356 |
| q2 | atan2(0.98356, 0.18056) | 1.389 rad = **79.60°** |
| α | atan2(0.1, 0.45) | 12.53° |
| β | atan2(0.3·0.98356, 0.3 + 0.3·0.18056) = atan2(0.2951, 0.3542) | 39.80° |
| q1 | 12.53° − 39.80° | −0.476 rad = **−27.27°** |

> **Pola menarik:** β = 39.80° = q2/2 tepat. Ini bukan kebetulan. Karena L1 = L2, segitiganya
> sama kaki, sehingga β selalu setengah dari q2.

### 5.4 IK numerik
Masalahnya dirumuskan sebagai optimasi:
```
cari q yang meminimalkan  ‖FK(q) − [x_target, y_target]‖²
```
- **Residual:** vektor 2 angka, `FK(q) − target`. Solver berusaha membuat keduanya nol.
- **Solver:** `scipy.optimize.least_squares` (metode default *Trust Region Reflective*, keluarga
  Gauss-Newton). Di setiap iterasi, solver memakai Jacobian (dihitung otomatis secara numerik) untuk
  memperkirakan langkah perbaikan q.
- **Toleransi berhenti:** `xtol = ftol = gtol = 1e-12`. Solver berhenti kalau perubahan q, perubahan
  cost, atau gradien sudah sekecil itu.

### 5.5 Padanan dengan MATLAB
MATLAB memakai `inverseKinematics` dengan `weights = [0 0 0 1 1 0]`:

| Posisi | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Arti | rotasi x | rotasi y | rotasi z | posisi x | posisi y | posisi z |
| Bobot | 0 | 0 | 0 | **1** | **1** | 0 |

Artinya: **hanya posisi x dan y yang dicocokkan**. Di Python, hal ini sama dengan membuat residual
yang **hanya berisi x dan y**.

| MATLAB | Python (proyek ini) |
|---|---|
| `rigidBodyTree`, `rigidBody`, `rigidBodyJoint` | `L1`, `L2` + `forward_kinematics(q)` |
| `homeConfiguration(robot)` | `q0 = np.array([0.0, 0.0])` |
| `inverseKinematics` + weights | `ik_numeric()` (dan `ik_analytic()` sebagai pembanding) |
| `qInitial = qSol` | `q_init = qs_numeric[i]` |
| `show(robot, q)`, `view(2)` | `draw_robot()` / plot `matplotlib` |
| loop + `rateControl` | `FuncAnimation` |

### 5.6 Lintasan lingkaran
```
t      = 0 : 0.2 : 10              → 51 titik (0, 0.2, 0.4, ..., 10)
theta  = t · (2π / 10)             → 0 sampai 2π (satu putaran penuh)
points = [0.3, 0.1] + 0.15 · [cos θ, sin θ]
```
- **Kenapa 51 titik?** 10 / 0.2 = 50 interval, ditambah 1 karena titik awal juga dihitung.
- Titik pertama (θ = 0) = (0.45, 0.10), sama dengan titik terakhir (θ = 2π), sehingga lingkarannya tertutup.
- **Cek jangkauan:** jarak ke base antara 0.167 m dan 0.466 m, di dalam batas 0.6 m. ✓
- Jarak antar titik berurutan = 2π·0.15 / 50 ≈ 1.9 cm.

---

## 6. Bedah notebook sel per sel

Buka `ik_2d_path_tracing.ipynb` dan ikuti bagian ini. Kode yang ditampilkan di sini **sama persis**
dengan isi notebook.

### Bagian 1: Pendahuluan (markdown)
Berisi judul, tujuan, tabel FK vs IK, dan diagram robot. Tidak ada kode.

### Bagian 2: Import & parameter
```python
import os

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.optimize import least_squares
from IPython.display import HTML

L1 = 0.3  # panjang link 1 [m]
L2 = 0.3  # panjang link 2 [m]

os.makedirs("outputs", exist_ok=True)
```
| Baris | Penjelasan |
|---|---|
| `import os` | Modul bawaan Python untuk urusan file dan folder. |
| `import numpy as np` | Library array. Disingkat `np`, sesuai konvensi umum. |
| `import matplotlib.pyplot as plt` | Antarmuka plot, disingkat `plt`. |
| `FuncAnimation` | Kelas pembuat animasi frame demi frame. |
| `least_squares` | Solver optimasi untuk IK numerik. |
| `HTML` | Menampilkan HTML (pemutar animasi) di dalam notebook. |
| `L1 = 0.3`, `L2 = 0.3` | Panjang link dalam meter. Seluruh "model robot" cukup dua angka ini. |
| `os.makedirs(..., exist_ok=True)` | Membuat folder `outputs`. `exist_ok=True` mencegah error kalau foldernya sudah ada. |

### Bagian 3: Forward kinematics
```python
def forward_kinematics(q):
    # Kembalikan (elbow_xy, tool_xy) untuk sudut sendi q = [q1, q2].
    q1, q2 = q
    elbow_xy = np.array([L1 * np.cos(q1), L1 * np.sin(q1)])
    tool_xy = elbow_xy + np.array([L2 * np.cos(q1 + q2), L2 * np.sin(q1 + q2)])
    return elbow_xy, tool_xy
```
| Baris | Penjelasan |
|---|---|
| `q1, q2 = q` | *Unpacking*: memecah array 2 elemen menjadi dua variabel. |
| `elbow_xy = ...` | Posisi siku = ujung link1 (rumus 5.1). |
| `tool_xy = elbow_xy + ...` | Posisi tool = posisi siku + vektor link2 dengan sudut **q1 + q2**. |
| `return elbow_xy, tool_xy` | Mengembalikan dua nilai (tuple). Posisi siku dibutuhkan untuk menggambar robot. |

Cara memakainya: `elbow, tool = forward_kinematics(q)`, atau `forward_kinematics(q)[1]` kalau hanya butuh tool.

```python
def draw_robot(ax, q, color="tab:blue"):
    # Gambar base -> elbow -> tool sebagai garis.
    elbow, tool = forward_kinematics(q)
    xs = [0, elbow[0], tool[0]]
    ys = [0, elbow[1], tool[1]]
    ax.plot(xs, ys, "-o", color=color, lw=4, markersize=8)
    ax.plot(0, 0, "ks", markersize=12)  # base
```
- Robot digambar sebagai **satu garis patah 3 titik**: base (0, 0) → siku → tool.
- `"-o"` artinya garis (`-`) dengan penanda bulat (`o`) di setiap titik. `lw=4` membuat garis tebal.
- `"ks"` artinya warna hitam (`k` = black) dengan penanda kotak (`s` = square) untuk base.
- `ax` adalah objek "sumbu" (kanvas plot). Fungsi ini menggambar di `ax` yang diberikan.

```python
q0 = np.array([0.0, 0.0])  # konfigurasi home
elbow0, tool0 = forward_kinematics(q0)
print("Posisi siku :", elbow0)
print("Posisi tool :", tool0)

fig, ax = plt.subplots(figsize=(5, 4))
draw_robot(ax, q0)
ax.set_xlim(-0.1, 0.7)
ax.set_ylim(-0.3, 0.5)
ax.set_aspect("equal")
...
plt.show()
```
- **Output:** `Posisi siku : [0.3 0. ]` dan `Posisi tool : [0.6 0. ]`. Ini sesuai hitungan manual.
- `plt.subplots(figsize=(5, 4))` membuat gambar (`fig`) berukuran 5×4 inci dan satu sumbu (`ax`).
- `set_xlim` / `set_ylim` membatasi tampilan ke [−0.1, 0.7] × [−0.3, 0.5], sama dengan `axis` di MATLAB.
- `set_aspect("equal")` membuat 1 satuan x = 1 satuan y. Tanpa ini, lingkaran akan tampak lonjong dan panjang link terlihat berbeda.

### Bagian 4: Lintasan lingkaran
```python
t = np.arange(0, 10 + 1e-9, 0.2)   # 0 : 0.2 : 10  -> 51 titik
center = np.array([0.3, 0.1])
radius = 0.15
theta = t * (2 * np.pi / t[-1])
points = center + radius * np.column_stack([np.cos(theta), np.sin(theta)])

dist = np.linalg.norm(points, axis=1)
```
| Baris | Penjelasan |
|---|---|
| `np.arange(0, 10 + 1e-9, 0.2)` | Deret 0, 0.2, …, 10. `arange` **tidak** menyertakan batas akhir, jadi ditambah `1e-9` supaya 10 ikut. Bedanya dengan MATLAB `0:0.2:10` yang otomatis menyertakan 10. |
| `t[-1]` | Elemen terakhir (= 10). Indeks `-1` di Python berarti "dari belakang". |
| `theta = t * (2π / 10)` | Mengubah waktu menjadi sudut: t = 0 → 0, t = 10 → 2π. |
| `np.column_stack([cos, sin])` | Menyusun dua array 51 elemen menjadi matriks **51×2** (kolom 0 = cos, kolom 1 = sin). |
| `center + radius * ...` | *Broadcasting*: `center` (2 elemen) otomatis ditambahkan ke **setiap baris** matriks 51×2. |
| `np.linalg.norm(points, axis=1)` | Panjang setiap baris, yaitu jarak setiap titik ke base. `axis=1` artinya "per baris". |

**Output:** `Jumlah titik : 51` dan `Jarak min / max : 0.167 m / 0.466 m`.

### Bagian 5: IK analitik
```python
def ik_analytic(x, y, elbow="down"):
    # IK analitik lengan planar 2-DOF. Kembalikan np.array([q1, q2]).
    c2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError(f"Titik ({x:.3f}, {y:.3f}) di luar jangkauan robot")
    sign = 1.0 if elbow == "down" else -1.0
    s2 = sign * np.sqrt(1 - c2**2)
    q2 = np.arctan2(s2, c2)
    q1 = np.arctan2(y, x) - np.arctan2(L2 * s2, L1 + L2 * c2)
    return np.array([q1, q2])
```
| Baris | Penjelasan |
|---|---|
| `elbow="down"` | Parameter *default*: kalau tidak diisi, otomatis memakai elbow-down. |
| `x**2` | Pangkat dua (`**` = pangkat di Python). |
| `if abs(c2) > 1: raise ValueError(...)` | **Pemeriksaan jangkauan.** `raise` menghentikan fungsi dan melempar error dengan pesan yang jelas. Tanpa pemeriksaan ini, `np.sqrt` dari bilangan negatif menghasilkan `nan` diam-diam. |
| `f"...{x:.3f}..."` | *f-string*: memasukkan nilai variabel ke teks, `.3f` = 3 angka di belakang koma. |
| `sign = 1.0 if ... else -1.0` | *Conditional expression* (if dalam satu baris). Memilih tanda s2. |
| `q2 = np.arctan2(s2, c2)` | Rumus 5.2 langkah 1. |
| `q1 = ...` | Rumus 5.2 langkah 2 (α − β). |

```python
q_test = ik_analytic(*points[0])
...
try:
    ik_analytic(1.0, 0.0)
except ValueError as e:
    print("ValueError         :", e)
```
- `*points[0]` adalah *unpacking* argumen: `points[0]` = `[0.45, 0.1]` dipecah menjadi `x = 0.45, y = 0.1`.
- **Uji bolak-balik:** IK lalu FK harus kembali ke titik yang sama. Output: `FK(q) : [0.45 0.1 ]` ✓
- `try ... except` **menangkap** error supaya notebook tidak berhenti. Titik (1, 0) berjarak 1 m > 0.6 m, sehingga muncul pesan
  `ValueError : Titik (1.000, 0.000) di luar jangkauan robot`.

### Bagian 6: IK numerik
```python
def ik_numeric(x, y, q_init):
    # IK numerik: cari q yang meminimalkan ||FK(q) - target||^2.
    target = np.array([x, y])

    def residual(q):
        _, tool_xy = forward_kinematics(q)
        return tool_xy - target

    result = least_squares(residual, q_init, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    return result.x
```
| Baris | Penjelasan |
|---|---|
| `def residual(q):` di dalam fungsi | *Fungsi bersarang (nested)*. Fungsi ini "mengingat" `target` dari fungsi luarnya (disebut *closure*). |
| `_, tool_xy = ...` | `_` artinya "nilai ini tidak dipakai" (posisi siku diabaikan). |
| `return tool_xy - target` | Residual 2 elemen [ex, ey]. Solver berusaha membuatnya [0, 0]. |
| `least_squares(residual, q_init, ...)` | Solver memanggil `residual` berkali-kali dengan q yang terus diperbaiki, dimulai dari `q_init`. |
| `result.x` | Hasil akhir q. Objek `result` juga punya `.cost` (nilai akhir ½·Σerror²), `.nfev` (jumlah pemanggilan fungsi), `.success`, dan lain-lain. |

> Perhatikan: `ik_numeric` **tidak** tahu apa pun soal elbow-up/down. Konfigurasi yang didapat
> ditentukan sepenuhnya oleh **`q_init`**.

### Bagian 7: Selesaikan seluruh lintasan
```python
n_points = len(points)
qs_analytic = np.zeros((n_points, 2))
qs_numeric = np.zeros((n_points, 2))

q_init = q0.copy()
for i, (x, y) in enumerate(points):
    qs_analytic[i] = ik_analytic(x, y, elbow="down")
    qs_numeric[i] = ik_numeric(x, y, q_init)
    q_init = qs_numeric[i]  # qInitial = qSol
```
| Baris | Penjelasan |
|---|---|
| `np.zeros((51, 2))` | Menyiapkan "wadah" kosong 51 baris × 2 kolom (q1, q2) yang nanti diisi. |
| `q0.copy()` | Membuat salinan. Tanpa `.copy()`, `q_init` dan `q0` bisa menunjuk ke data yang sama. |
| `enumerate(points)` | Memberi indeks `i` sekaligus isi baris. `(x, y)` langsung memecah baris menjadi dua variabel. |
| `q_init = qs_numeric[i]` | **Inti warm start:** solusi titik ini menjadi tebakan awal titik berikutnya. |

**Output:** `qs_analytic.shape: (51, 2)` dan `qs_numeric.shape: (51, 2)`.

### Bagian 8: Validasi
```python
def wrap_to_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def position_errors(qs):
    tools = np.array([forward_kinematics(q)[1] for q in qs])
    return np.linalg.norm(tools - points, axis=1)


err_analytic = position_errors(qs_analytic)
err_numeric = position_errors(qs_numeric)
angle_diff = np.abs(wrap_to_pi(qs_analytic - qs_numeric))
...
max_step = np.abs(wrap_to_pi(np.diff(qs_numeric, axis=0))).max()
...
assert err_analytic.max() < 1e-6, "Error posisi IK analitik terlalu besar"
assert err_numeric.max() < 1e-6, "Error posisi IK numerik terlalu besar"
```
| Bagian | Penjelasan |
|---|---|
| `wrap_to_pi` | Memetakan sudut berapa pun ke [−π, π). Cara kerja: geser +π, ambil sisa bagi 2π (hasilnya 0 sampai 2π), lalu geser −π. Contoh: 370° → 10°, 190° → −170°. |
| `[... for q in qs]` | *List comprehension*: menjalankan FK untuk setiap baris q dan mengumpulkan posisi tool-nya. |
| `tools - points` | Selisih per titik (51×2). `norm(axis=1)` menghasilkan 51 angka error, satu per titik. |
| `angle_diff` | Seberapa beda sudut analitik dan numerik. Kalau konfigurasi sikunya sama, angkanya ≈ 0. |
| `np.diff(qs_numeric, axis=0)` | Selisih antar baris berurutan (q[i+1] − q[i]). Ukuran 50×2. Dipakai untuk mendeteksi **lompatan**. |
| `assert kondisi, pesan` | Kalau kondisi salah, program berhenti dengan `AssertionError`. Ini **tes otomatis**: notebook tidak bisa "lolos" kalau hasilnya salah. |

**Output:**
```
Analitik : error max = 1.11e-16 m, mean = 4.78e-17 m
Numerik  : error max = 1.58e-12 m, mean = 2.89e-13 m
Beda sudut maks analitik vs numerik = 7.20e-12 rad
Perubahan sudut maks antar titik    = 6.65 derajat
Semua assert lolos ✔
```

### Bagian 9: Plot hasil
```python
tools_analytic = np.array([forward_kinematics(q)[1] for q in qs_analytic])
tools_numeric = np.array([forward_kinematics(q)[1] for q in qs_numeric])

fig, ax = plt.subplots(figsize=(6, 5))
ax.plot(points[:, 0], points[:, 1], "k-", lw=1.5, label="lintasan target")
ax.plot(tools_analytic[:, 0], tools_analytic[:, 1], "o", mfc="none", ms=9,
        color="tab:blue", label="IK analitik")
ax.plot(tools_numeric[:, 0], tools_numeric[:, 1], ".", ms=7,
        color="tab:red", label="IK numerik")
...
fig.savefig("outputs/trajectory.png", dpi=150, bbox_inches="tight")
```
- `points[:, 0]` berarti semua baris, kolom 0 (semua x). `points[:, 1]` berarti semua y.
- **Trik visual:** hasil analitik digambar sebagai **lingkaran kosong besar** (`"o"`, `mfc="none"` = *marker face color* kosong)
  dan hasil numerik sebagai **titik merah kecil** di dalamnya. Kalau titik merah tepat di tengah
  lingkaran biru, artinya kedua metode memberi posisi yang sama.
- `savefig(..., dpi=150, bbox_inches="tight")` menyimpan gambar beresolusi 150 dpi dengan tepi kosong dipotong.

Grafik kedua (`joint_angles.png`) menggambar q1 dan q2 terhadap t: analitik sebagai **garis**
dan numerik sebagai tanda **×**. `np.degrees` mengubah radian menjadi derajat supaya mudah dibaca.

### Bagian 10: Animasi
```python
fig, ax = plt.subplots(figsize=(5, 5))
...
ax.plot(points[:, 0], points[:, 1], "k--", lw=1, label="lintasan target")
ax.plot(0, 0, "ks", markersize=12)                                   # base
link1_line, = ax.plot([], [], "-", color="tab:blue", lw=5, label="link1")
link2_line, = ax.plot([], [], "-", color="tab:orange", lw=5, label="link2")
joints, = ax.plot([], [], "ko", markersize=7)
tool_dot, = ax.plot([], [], "o", color="tab:red", markersize=8, label="tool")
trace_line, = ax.plot([], [], "-", color="tab:red", lw=2, alpha=0.6, label="jejak tool")
title = ax.set_title("")
```
- **Pola animasi matplotlib:** gambar elemen yang **diam** sekali saja (lintasan target, base), lalu
  buat elemen yang **bergerak** sebagai garis **kosong** (`ax.plot([], [])`). Di setiap frame, isi
  datanya diganti.
- **Kenapa ada koma di `link1_line, = ...`?** `ax.plot` mengembalikan *list* berisi garis. Koma
  mengambil elemen pertamanya (sama seperti `link1_line = ax.plot(...)[0]`).

```python
def update(i):
    elbow, tool = forward_kinematics(qs_numeric[i])
    link1_line.set_data([0, elbow[0]], [0, elbow[1]])
    link2_line.set_data([elbow[0], tool[0]], [elbow[1], tool[1]])
    joints.set_data([0, elbow[0]], [0, elbow[1]])
    tool_dot.set_data([tool[0]], [tool[1]])
    trace_line.set_data(tools_numeric[: i + 1, 0], tools_numeric[: i + 1, 1])
    title.set_text(f"t = {t[i]:.1f} s")
    return link1_line, link2_line, joints, tool_dot, trace_line, title


anim = FuncAnimation(fig, update, frames=n_points, interval=50, blit=False)
anim.save("outputs/ik_animation.gif", writer="pillow", fps=20)
plt.close(fig)

HTML(anim.to_jshtml())
```
| Baris | Penjelasan |
|---|---|
| `update(i)` | Dipanggil sekali per frame dengan `i = 0, 1, …, 50`. Fungsi ini menghitung FK untuk q ke-i lalu memperbarui semua garis. |
| `set_data(xs, ys)` | Mengganti titik-titik sebuah garis. Link1: (0,0)→siku. Link2: siku→tool. |
| `tool_dot.set_data([tool[0]], [tool[1]])` | Dibungkus `[...]` karena `set_data` butuh *list*, bukan satu angka. |
| `tools_numeric[: i + 1, 0]` | Baris 0 sampai i, sehingga jejak tool tumbuh seiring waktu. |
| `FuncAnimation(..., frames=51, interval=50)` | 51 frame, jeda 50 ms per frame (untuk pemutar di notebook). |
| `blit=False` | Gambar ulang seluruh frame. Lebih sederhana dan aman; `blit=True` lebih cepat tapi lebih rewel. |
| `anim.save(..., writer="pillow", fps=20)` | Simpan GIF 20 frame/detik → 51/20 ≈ 2.5 detik. Butuh library `pillow`. |
| `plt.close(fig)` | Supaya notebook tidak menampilkan gambar statis tambahan di bawah animasi. |
| `HTML(anim.to_jshtml())` | Mengubah animasi menjadi pemutar JavaScript (dengan tombol play/pause) di dalam notebook. |

> Animasi memakai `qs_numeric` (hasil yang meniru MATLAB). Kalau diganti `qs_analytic`, hasilnya
> identik secara visual.

### Bagian 11: Kesimpulan (markdown)
Lima poin: kelebihan analitik, kelebihan numerik, pentingnya tebakan awal, dua solusi siku, dan
keterbatasan 2-DOF. Semuanya dibahas di panduan ini.

---

## 7. Contekan fungsi numpy, scipy, dan matplotlib

| Fungsi | Arti | Contoh di proyek |
|---|---|---|
| `np.array([a, b])` | Membuat array | `q0 = np.array([0.0, 0.0])` |
| `np.zeros((n, m))` | Array nol n×m | wadah `qs_analytic` |
| `np.arange(a, b, step)` | Deret a sampai sebelum b | `t` |
| `np.cos`, `np.sin` | Trigonometri (radian) | FK |
| `np.arctan2(y, x)` | Sudut 4 kuadran | IK analitik |
| `np.sqrt` | Akar | `s2` |
| `np.pi` | π | `theta` |
| `np.degrees` | Radian ke derajat | plot sudut |
| `np.column_stack` | Gabung array sebagai kolom | `points` |
| `np.linalg.norm(v, axis=1)` | Panjang vektor per baris | error, jarak |
| `np.diff(a, axis=0)` | Selisih baris berurutan | deteksi lompatan |
| `np.abs`, `.max()`, `.mean()`, `.min()` | Nilai mutlak, maks, rata-rata, min | validasi |
| `a[:, 0]` | Semua baris, kolom 0 | ambil semua x |
| `a[-1]` | Elemen terakhir | `t[-1]` |
| `least_squares(f, x0, ...)` | Minimalkan Σ f(x)² | IK numerik |
| `plt.subplots(figsize=...)` | Buat gambar dan sumbu | semua plot |
| `ax.plot(x, y, fmt)` | Garis/titik. Format: warna (`k` hitam), garis (`-`, `--`), penanda (`o`, `.`, `x`, `s`) | semua plot |
| `ax.set_xlim/ylim` | Batas sumbu | [−0.1, 0.7] × [−0.3, 0.5] |
| `ax.set_aspect("equal")` | Skala x = y | supaya lingkaran bulat |
| `fig.savefig(path, dpi=...)` | Simpan gambar | PNG output |
| `FuncAnimation(fig, update, frames)` | Animasi | GIF |

---

## 8. Hasil dan cara membaca file output

### 8.1 Angka utama
| Ukuran | IK analitik | IK numerik |
|---|---|---|
| Error posisi maksimum | 1.1 × 10⁻¹⁶ m | 1.6 × 10⁻¹² m |
| Error posisi rata-rata | 4.8 × 10⁻¹⁷ m | 2.9 × 10⁻¹³ m |
| Waktu untuk 51 titik (laptop ini) | ≈ 0.2 ms | ≈ 25 ms |
| Evaluasi fungsi per titik | — (rumus langsung) | rata-rata 4.2, maks 6 |

- Beda sudut analitik vs numerik: **7.2 × 10⁻¹² rad** (praktis identik).
- Perubahan sudut terbesar antar titik: **6.65°**, jadi tidak ada lompatan.
- Rentang sudut: **q1 ≈ −75.3° s/d −9.6°**, **q2 ≈ 78.1° s/d 147.7°** (q2 selalu positif, artinya selalu elbow-down).

**Membaca angka error:**
- 1e-16 adalah batas presisi angka *floating point* (*machine epsilon* ≈ 2.2e-16), jadi praktis **nol**.
- 1e-12 m = sepersejuta mikrometer. Lebih besar dari analitik karena solver berhenti saat "sudah cukup
  dekat", tetapi tetap jauh di bawah syarat 1e-6 m.
- Sebagai perbandingan, robot industri biasanya punya ketelitian sekitar 0.01–0.1 mm (1e-5 sampai 1e-4 m).
  Error perhitungan kita jauh lebih kecil, jadi bukan faktor pembatas.

### 8.2 `trajectory.png`
- Garis hitam = lingkaran target.
- Lingkaran biru kosong = posisi tool hasil IK analitik. Titik merah = hasil IK numerik.
- **Yang harus terlihat:** setiap titik merah tepat di tengah lingkaran biru, dan semuanya tepat di atas garis hitam.
- Kotak hitam di (0, 0) = base robot.

### 8.3 `joint_angles.png`
- Sumbu x = waktu (0–10 s), sumbu y = sudut (derajat).
- Garis = analitik, tanda × = numerik. Tanda × jatuh tepat di garis, artinya kedua metode sama.
- **Pola yang perlu dijelaskan:**
  - Kurva **mulus** tanpa loncatan, berkat konfigurasi siku yang konsisten.
  - Nilai di t = 10 s **sama dengan** di t = 0 s, karena lintasannya tertutup.
  - **q2 paling besar (≈148°) sekitar t ≈ 5.5 s.** Saat itu tool berada di sisi lingkaran yang paling
    dekat ke base (≈0.17 m), sehingga lengan harus terlipat paling dalam.
  - **q2 paling kecil (≈78°) di awal/akhir**, saat tool berada di sisi terjauh (≈0.47 m) dan lengan paling terbuka.
  - Ingat dari hukum cosinus: makin dekat target ke base, makin besar q2.

### 8.4 `ik_animation.gif`
- Biru = link1, oranye = link2, titik hitam = sendi, titik merah = tool, garis merah = jejak tool.
- Siku selalu berada di **bawah** garis base–tool, sesuai elbow-down.
- Judul menampilkan waktu `t = ... s`.

---

## 9. Eksperimen untuk memperdalam pemahaman

Cara terbaik untuk paham adalah **mengubah sesuatu dan melihat apa yang terjadi**. Lakukan di
salinan notebook atau sel baru. Hasil yang tertulis di bawah sudah diuji.

### Eksperimen A: Ganti konfigurasi siku
Di bagian 7, ubah `elbow="down"` menjadi `elbow="up"`.
- **Hasil:** assert error posisi tetap **lolos** (elbow-up juga solusi yang sah!), tetapi beda sudut
  analitik vs numerik menjadi **besar**, karena numerik tetap di elbow-down.
- **Pelajaran:** "error posisi kecil" saja tidak cukup untuk menyatakan dua metode konsisten. Sudutnya juga harus dibandingkan.

### Eksperimen B: Tebakan awal dengan q2 negatif
Ubah `q0 = np.array([0.0, -0.5])`.
- **Hasil:** solver numerik masuk ke **elbow-up** di semua 51 titik (q2 < 0), sehingga tidak cocok lagi dengan analitik `elbow="down"`.
- **Pelajaran:** pada IK numerik, **tebakan awal yang menentukan konfigurasi**.

### Eksperimen C: Tebakan awal acak di setiap titik (tanpa warm start)
Ganti isi loop numerik dengan:
```python
qs_numeric[i] = ik_numeric(x, y, np.random.uniform(-np.pi, np.pi, 2))
```
- **Hasil (contoh dengan seed 0):** 30 titik jatuh ke elbow-up dan 21 ke elbow-down. Perubahan sudut
  maksimum antar titik melonjak dari 6.65° menjadi **178.5°**. Animasinya akan terlihat lengan
  "melompat-lompat" walaupun tool tetap di atas lingkaran.
- **Pelajaran:** inilah alasan **warm start** (`qInitial = qSol`) penting.

### Eksperimen D: Warm start vs selalu mulai dari [0, 0]
Ganti `q_init = qs_numeric[i]` dengan `q_init = q0`.
- **Hasil:** pada lintasan ini, semua titik **kebetulan** tetap elbow-down dan gerakannya tetap mulus,
  tetapi solver butuh rata-rata **7.0** evaluasi fungsi per titik dibanding **4.2** dengan warm start.
- **Pelajaran:** warm start membuat solver lebih **cepat** dan lebih **aman**. Tanpa warm start,
  hasilnya bergantung pada keberuntungan (lihat Eksperimen C).

### Eksperimen E: Target di luar jangkauan
```python
print(ik_numeric(1.0, 0.0, np.array([0.3, 0.3])))
```
- **Hasil:** tidak ada error! Solver mengembalikan q ≈ [0, 0] (lengan lurus ke arah target) dengan
  tool di (0.6, 0). Error-nya masih **0.4 m**.
- Bandingkan dengan `ik_analytic(1.0, 0.0)` yang langsung memberi `ValueError`.
- **Pelajaran:** solver numerik **diam-diam** memberi "jawaban terbaik yang mungkin". Hasilnya harus
  dicek sendiri (misalnya lewat `result.cost`), dan itulah fungsi bagian validasi.
- **Bonus:** kalau tebakan awalnya `[0, 0]`, solver langsung berhenti di [0, 0]. Di konfigurasi
  singular itu, arah perbaikan (gradien) bernilai nol, jadi solver "tidak tahu harus ke mana".

### Eksperimen F: Ubah lintasan
- `radius = 0.3` (jarak terjauh 0.616 m) atau `center = np.array([0.5, 0.1])` (jarak terjauh 0.66 m)
  melewati batas 0.6 m. **Hasil:** `ValueError` dari `ik_analytic`. Ini bagus untuk demo saat presentasi.
- Hati-hati: `radius = 0.25` **belum** keluar jangkauan (jarak terjauh 0.566 m), jadi tidak akan error.
- `center = np.array([0.2, 0.2])`, `radius = 0.1` masih dalam jangkauan. Amati bentuk kurva sudutnya yang berubah.

### Eksperimen G: Ubah panjang link
`L1 = 0.4`, `L2 = 0.2`. Workspace berubah menjadi **cincin** 0.2–0.6 m (titik yang lebih dekat dari
0.2 m tidak bisa dicapai). Jalankan ulang. Lingkaran default punya titik terdekat 0.167 m, jadi akan muncul `ValueError`.

---

## 10. Latihan tanya-jawab

### Konsep dasar
**T: Apa bedanya FK dan IK?**
J: FK menghitung posisi dari sudut, jawabannya selalu tepat satu. IK menghitung sudut dari posisi,
jawabannya bisa dua (elbow-up/down), satu (di batas jangkauan), atau tidak ada (di luar jangkauan).

**T: Kenapa FK perlu dibuat kalau tujuannya IK?**
J: FK dipakai untuk (1) residual di IK numerik dan (2) memvalidasi hasil IK, yaitu FK(q_IK) harus kembali ke target. FK juga dipakai untuk menggambar robot.

**T: Apa arti q2?**
J: Sudut link2 **relatif terhadap link1**. Kalau q2 = 0, lengan lurus. Sudut absolut link2 = q1 + q2.

**T: Workspace robot ini seperti apa?**
J: Piringan berjari-jari L1 + L2 = 0.6 m. Karena L1 = L2, jangkauan minimum |L1 − L2| = 0, sehingga titik pusat pun bisa dicapai (lengan terlipat penuh).

### IK analitik
**T: Turunkan rumus c2.**
J: Lihat 5.2: segitiga base–siku–tool, hukum cosinus dengan sudut dalam (π − q2), lalu cos(π − q2) = −cos q2.

**T: Apa yang terjadi kalau target di luar jangkauan?**
J: |c2| > 1, sehingga √(1 − c2²) tidak terdefinisi. Fungsi memberi `ValueError` dengan pesan yang jelas.

**T: Kenapa pakai `atan2(s2, c2)`, bukan `acos(c2)`?**
J: `acos` hanya menghasilkan 0..π (selalu positif), sehingga informasi tanda (elbow-up/down) hilang. `atan2` memakai s2 dan c2 sekaligus, jadi tandanya ikut terbawa.

**T: Kenapa β = q2/2 di contoh hitungan?**
J: Karena L1 = L2, segitiga base–siku–tool sama kaki. Kedua sudut alasnya sama, dan jumlahnya = q2.

### IK numerik
**T: Bagaimana cara kerja `least_squares`?**
J: Solver mulai dari tebakan awal, menghitung residual dan Jacobian (secara numerik), memperkirakan langkah q yang menurunkan error, lalu mengulanginya sampai perubahan sangat kecil (toleransi 1e-12). Pada lintasan ini rata-rata hanya butuh sekitar 4 evaluasi fungsi per titik.

**T: Apa arti bobot `[0 0 0 1 1 0]`?**
J: Urutannya [rotasi x, y, z, posisi x, y, z]. Hanya posisi x dan y yang dicocokkan. Orientasi diabaikan karena robot 2-DOF tidak bisa mengaturnya, dan z diabaikan karena robot bergerak di bidang datar.

**T: Kenapa tebakan awal = solusi sebelumnya?**
J: Titik-titik berurutan hanya berjarak sekitar 1.9 cm, sehingga solusi sebelumnya sudah sangat dekat. Solver jadi lebih cepat (4.2 vs 7.0 evaluasi) dan tetap di konfigurasi siku yang sama. Dengan tebakan acak, 30 dari 51 titik jatuh ke elbow-up dan lengan melompat sampai 178.5°.

**T: Kenapa hasil numerik elbow-down?**
J: Kami cek secara eksperimen. Dari q0 = [0, 0], solver mendarat di q2 > 0, lalu warm start menjaganya di sana. Catatan jujur: [0, 0] adalah konfigurasi singular (lengan lurus), jadi arah awalnya ditentukan oleh cara kerja internal solver, bukan oleh teori. Karena itu analitik di-set `elbow="down"` dan kecocokannya **diverifikasi** dengan membandingkan sudut di bagian validasi. Kalau q0 diganti [0, −0.5], hasilnya menjadi elbow-up.

**T: Kenapa pakai `least_squares`, bukan `minimize`?**
J: Masalahnya berbentuk jumlah kuadrat residual. `least_squares` dirancang khusus untuk bentuk itu (keluarga Gauss-Newton), sehingga lebih cepat dan stabil.

### Analitik vs numerik
**T: Mana yang lebih baik?**
J: Untuk robot ini, analitik: eksak (1e-16), sekitar 100× lebih cepat, dan langsung mendeteksi target di luar jangkauan. Tetapi rumus analitik hanya ada untuk robot sederhana. Untuk robot 6-DOF atau berbentuk khusus, numerik lebih umum dan bisa dipakai. Karena itu MATLAB memakai numerik sebagai default.

**T: Kenapa error numerik (1e-12) lebih besar dari analitik (1e-16)?**
J: Solver iteratif berhenti saat perubahan sudah di bawah toleransi (1e-12), bukan saat error tepat nol. Analitik langsung menghitung jawabannya, sehingga error-nya hanya pembulatan komputer.

### Validasi dan kode
**T: Bagaimana kalian tahu hasilnya benar?**
J: Ada tiga bukti: (1) FK dari sudut hasil IK kembali ke target dengan error < 1e-6 m, dijaga oleh `assert`; (2) dua metode yang berbeda total memberi sudut yang sama (beda 7e-12 rad); (3) tidak ada lompatan sudut (maks 6.65° antar titik).

**T: Kenapa perlu wrap ke [−π, π]?**
J: θ dan θ + 2π adalah arah yang sama. Tanpa wrap, dua jawaban identik bisa terlihat berbeda 360°.

**T: Apa fungsi `assert`?**
J: Sebagai tes otomatis. Kalau error melebihi 1e-6 m, notebook berhenti dengan error, jadi hasil yang salah tidak akan lolos diam-diam.

### Lanjutan
**T: Apa itu singularitas, dan apakah lintasan ini melewatinya?**
J: Konfigurasi di mana det J = L1·L2·sin q2 = 0 (q2 = 0 atau π). Di sana robot kehilangan satu arah gerak. Lintasan ini aman karena q2 berada di 78°–148°.

**T: Bagaimana kalau robotnya 3-DOF?**
J: Untuk posisi x–y saja, robot menjadi *redundan* (solusinya tak hingga). Sendi ke-3 bisa dipakai untuk mengatur orientasi tool. Pendekatan numerik tinggal menambah residual orientasi.

**T: Apakah ini sudah memperhitungkan kecepatan/torsi motor?**
J: Belum. Ini murni **kinematika** (geometri gerak). Kecepatan, gaya, dan torsi masuk ke ranah **dinamika** dan **kontrol**, yang di luar cakupan proyek ini.

**T: Apa bedanya dengan versi MATLAB?**
J: Matematika dan lintasannya sama. MATLAB memodelkan robot dengan `rigidBodyTree` dan memakai solver `inverseKinematics`. Kami cukup memakai dua konstanta panjang link dan fungsi FK sendiri, dengan `least_squares` sebagai solver, lalu menambahkan IK analitik sebagai pembanding.

---

## 11. Alur presentasi (±10 menit)

| Menit | Topik | Yang ditampilkan | Poin bicara |
|---|---|---|---|
| 0–1 | Pembuka | `ik_animation.gif` | "Bagaimana robot tahu sudut sendinya supaya ujungnya menggambar lingkaran?" |
| 1–3 | Konsep | Tabel FK vs IK, gambar elbow-up/down | IK bisa punya 2 solusi, jadi harus memilih satu dengan konsisten. |
| 3–4 | Model & FK | Diagram robot, rumus FK | q2 relatif; FK dipakai untuk menguji IK. |
| 4–6 | IK analitik | Segitiga + hukum cosinus, contoh hitungan titik pertama | Syarat \|c2\| ≤ 1; `atan2`; elbow-down. |
| 6–7.5 | IK numerik | Rumus minimasi, bobot `[0 0 0 1 1 0]` | Warm start = `qInitial = qSol`. |
| 7.5–9 | Hasil | `trajectory.png`, `joint_angles.png`, tabel error | Error 1e-16 vs 1e-12, beda sudut 7e-12 rad, tidak ada lompatan. |
| 9–10 | Kesimpulan | 3–5 poin | Analitik vs numerik, tebakan awal, keterbatasan 2-DOF. |

**Tips:**
- Sebelum presentasi, jalankan *Kernel → Restart & Run All* supaya semua output segar dan tidak ada error.
- Simpan GIF dan kedua PNG secara terpisah di slide, untuk berjaga-jaga kalau notebook lambat dibuka.
- **Demo langsung yang aman:**
  1. Ubah `radius = 0.3` lalu jalankan, sehingga muncul `ValueError` (menunjukkan cek jangkauan).
  2. Ubah `q0 = [0, -0.5]` lalu jalankan, sehingga beda sudut analitik vs numerik menjadi besar (menunjukkan pengaruh tebakan awal).
  3. Kembalikan nilai semula.
- Kalau ditanya sesuatu yang tidak kamu tahu, jawab jujur dan arahkan ke apa yang sudah kamu verifikasi.

---

## 12. Checklist dan glosarium

### Checklist sebelum presentasi
- [ ] Bisa menjelaskan isi setiap file di proyek (Bagian 1).
- [ ] Bisa menjelaskan FK vs IK dengan kata-kata sendiri.
- [ ] Bisa menurunkan rumus c2 dari hukum cosinus di papan.
- [ ] Bisa menghitung contoh titik pertama (q ≈ [−27.3°, 79.6°]) tanpa melihat catatan.
- [ ] Bisa menjelaskan arti bobot `[0 0 0 1 1 0]`.
- [ ] Bisa menjelaskan kenapa tebakan awal = solusi sebelumnya (dengan bukti Eksperimen C).
- [ ] Bisa menjelaskan setiap baris di `ik_analytic` dan `ik_numeric`.
- [ ] Tahu tiga cara validasi (error FK, beda sudut, lompatan).
- [ ] Hafal angka utama: L = 0.3 m, 51 titik, pusat (0.3, 0.1), r = 0.15, error < 1e-6 m.
- [ ] Bisa menjelaskan kenapa 2-DOF tidak bisa mengatur orientasi.
- [ ] Notebook sudah dijalankan ulang dan ketiga file di `outputs/` ada.

### Glosarium
| Istilah | Arti |
|---|---|
| **Broadcasting** | Aturan numpy untuk mengoperasikan array berbeda ukuran (mis. 2 elemen + 51×2). |
| **Closure** | Fungsi bersarang yang "mengingat" variabel dari fungsi luarnya (`residual` mengingat `target`). |
| **Cost** | Nilai yang diminimalkan solver, ½·Σ residual². |
| **Elbow-down / up** | Dua konfigurasi siku untuk titik yang sama. Di proyek ini q2 > 0 berarti down. |
| **Jacobian** | Matriks turunan posisi tool terhadap sudut sendi; menunjukkan arah gerak tool kalau sudut digeser sedikit. |
| **Kinematika** | Ilmu tentang geometri gerak, tanpa memperhitungkan gaya. |
| **Machine epsilon** | Ketelitian terkecil angka *float* (≈ 2.2e-16). |
| **Residual** | Selisih hasil dengan target; solver berusaha membuatnya nol. |
| **Singularitas** | Konfigurasi di mana robot kehilangan satu arah gerak (det J = 0). |
| **Warm start** | Memakai solusi sebelumnya sebagai tebakan awal. |
| **Workspace** | Semua titik yang bisa dicapai tool. |
| **Wrap to π** | Memetakan sudut ke rentang [−π, π). |

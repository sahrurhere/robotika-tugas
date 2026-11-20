# Panduan Belajar & Presentasi — 2-D Path Tracing with Inverse Kinematics

Panduan ini untuk **memahami proyek sampai bisa menjelaskannya sendiri** di depan kelas.
Urutan bacanya: konsep → rumus → isi notebook → hasil → latihan tanya-jawab → alur presentasi.

---

## 0. Ringkasan satu menit (hafalkan ini)

> Kami punya lengan robot dua sendi di bidang datar. Kami ingin ujungnya menggambar lingkaran.
> Yang kami tahu hanya **posisi ujung yang diinginkan** di tiap waktu, jadi kami harus mencari
> **sudut sendi** yang menghasilkan posisi itu. Masalah ini disebut **inverse kinematics**.
> Kami menyelesaikannya dengan dua cara, yaitu **rumus langsung (analitik)** dan **optimasi
> iteratif (numerik)** yang meniru MATLAB. Kedua cara memberi hasil yang sama dengan error posisi
> di bawah 1e-6 m. Gerakannya juga mulus karena kami memakai solusi titik sebelumnya sebagai
> tebakan awal.

---

## 1. Konsep dasar

### 1.1 Istilah penting

| Istilah | Arti sederhana |
|---|---|
| **Link** | Batang lengan robot (di sini ada 2, masing-masing panjang 0.3 m). |
| **Joint revolute** | Sendi putar, seperti engsel. Nilainya berupa sudut (q1, q2). |
| **DOF (degree of freedom)** | Jumlah sendi yang bisa digerakkan. Robot ini **2-DOF**. |
| **End-effector / tool** | Ujung lengan, bagian yang "menggambar". |
| **Base** | Pangkal robot, tetap diam di titik (0, 0). |
| **Konfigurasi** | Kumpulan sudut sendi, `q = [q1, q2]`. |
| **Workspace** | Semua titik yang bisa dicapai ujung robot. Di sini berupa cincin dengan jari-jari 0 sampai 0.6 m. |

### 1.2 FK vs IK, inti dari proyek

| | Input | Output | Sifat |
|---|---|---|---|
| **Forward Kinematics (FK)** | sudut (q1, q2) | posisi (x, y) | Mudah. Selalu ada tepat **satu** jawaban. |
| **Inverse Kinematics (IK)** | posisi (x, y) | sudut (q1, q2) | Lebih sulit. Jawabannya bisa **0, 1, atau 2** (bahkan tak hingga). |

Analogi: FK seperti bertanya *"kalau bahu dan siku saya tekuk segini, tangan saya ada di mana?"*.
IK kebalikannya: *"saya mau mengambil gelas di sana, bahu dan siku harus ditekuk berapa?"*.

### 1.3 Mengapa IK bisa punya 2 jawaban?

Untuk menyentuh satu titik, siku bisa berada **di bawah** atau **di atas** garis base–tool:

```
   elbow-up            elbow-down
      o                  
     / \               base ●───────● tool
base●   ●tool               \     /
                             \   /
                               o
```

Dua konfigurasi ini disebut **elbow-down** dan **elbow-up**. Selama robot bergerak, kita harus
**memilih satu dan konsisten**. Kalau tidak, lengan akan tiba-tiba "melompat" dari satu bentuk
ke bentuk lain.

---

## 2. Rumus-rumus beserta asal-usulnya

### 2.1 Forward Kinematics

```
x = L1·cos(q1) + L2·cos(q1 + q2)
y = L1·sin(q1) + L2·sin(q1 + q2)
```

**Asal-usul:** posisi siku = `L1·(cos q1, sin q1)`. Link 2 membentuk sudut **q1 + q2** terhadap
sumbu x, karena q2 diukur *relatif terhadap link 1*. Posisi tool = posisi siku + `L2·(cos(q1+q2), sin(q1+q2))`.

> Poin penting: **q2 adalah sudut relatif**, bukan sudut absolut. Ini sering ditanyakan.

### 2.2 IK analitik dengan hukum cosinus

Misalkan `r² = x² + y²` (kuadrat jarak base ke target). Base, siku, dan tool membentuk segitiga
dengan sisi L1, L2, dan r. Dari hukum cosinus:

```
r² = L1² + L2² + 2·L1·L2·cos(q2)
⇒ c2 = cos(q2) = (x² + y² − L1² − L2²) / (2·L1·L2)
```

- Kalau **|c2| > 1**, target **di luar jangkauan** karena tidak ada sudut yang cosinusnya > 1.
  Program memberi `ValueError`.
- `s2 = ±√(1 − c2²)`. Tanda **+** berarti **elbow-down** (dipakai di proyek ini), tanda **−** berarti elbow-up.
- `q2 = atan2(s2, c2)`

Lalu sudut bahu:

```
q1 = atan2(y, x) − atan2(L2·s2, L1 + L2·c2)
       ↑ sudut garis base→target    ↑ sudut antara link1 dan garis base→target
```

**Mengapa `atan2`, bukan `atan`?** `atan2(y, x)` memperhatikan tanda x dan y, sehingga sudutnya
benar di keempat kuadran (rentang −π sampai π). `atan(y/x)` hanya memberi −π/2 sampai π/2 dan
gagal bila x = 0.

### 2.3 IK numerik dengan optimasi

Kita tidak memakai rumus, melainkan **mencari** q yang membuat error sekecil mungkin:

```
minimize  || FK(q) − target ||²
```

- Fungsi residual: `FK(q) − [x_target, y_target]` (vektor 2 angka, hanya x dan y).
- Solver: `scipy.optimize.least_squares`. Solver ini mulai dari tebakan awal, lalu memperbaiki q
  sedikit demi sedikit sampai error ≈ 0.
- Ini meniru `inverseKinematics` di MATLAB dengan bobot `[0 0 0 1 1 0]`:
  - 3 angka pertama = orientasi (rotasi), bobot 0 artinya **diabaikan**;
  - angka ke-4 dan ke-5 = posisi x dan y, bobot 1 artinya **dicocokkan**;
  - angka ke-6 = posisi z, bobot 0 artinya diabaikan (robot hanya bergerak di bidang datar).

**Tebakan awal (warm start):** titik pertama memakai `q0 = [0, 0]`. Setiap titik berikutnya
memakai **solusi titik sebelumnya** (di MATLAB: `qInitial = qSol`). Karena titik-titik lintasan
berdekatan, solusi sebelumnya sudah sangat dekat dengan jawaban baru. Akibatnya solver cepat
konvergen dan tetap berada di konfigurasi siku yang sama.

### 2.4 Lintasan lingkaran

```
t      = 0 : 0.2 : 10            → 51 titik
theta  = t · (2π / 10)           → satu putaran penuh
points = [0.3, 0.1] + 0.15 · [cos(theta), sin(theta)]
```

Cek jangkauan: jarak titik ke base berkisar **0.167 m – 0.466 m**. Rentang ini masih di dalam
workspace 0 – 0.6 m, jadi semua titik bisa dicapai.

> Titik pertama dan terakhir sama (theta = 0 dan 2π), jadi lingkarannya tertutup.

---

## 3. Isi notebook per bagian

| # | Bagian | Yang dilakukan | Kalimat untuk presentasi |
|---|---|---|---|
| 1 | Pendahuluan | Tujuan + tabel FK vs IK | "Masalahnya adalah IK, yaitu dari posisi kita cari sudut." |
| 2 | Import & parameter | numpy, matplotlib, scipy; `L1 = L2 = 0.3` | "Robotnya cukup diwakili dua angka panjang link." |
| 3 | Forward kinematics | `forward_kinematics(q)` mengembalikan (posisi siku, posisi tool); plot home `[0, 0]` | "Pada q = [0, 0] lengan lurus, tool ada di (0.6, 0)." |
| 4 | Lintasan | Membuat 51 titik lingkaran | "Lingkaran berpusat di (0.3, 0.1), jari-jari 0.15." |
| 5 | IK analitik | `ik_analytic(x, y, elbow="down")` dengan hukum cosinus dan `ValueError` | "Jawaban langsung lewat rumus; titik (1, 0) ditolak karena terlalu jauh." |
| 6 | IK numerik | `ik_numeric(x, y, q_init)` dengan `least_squares` | "Cara umum yang meniru solver MATLAB." |
| 7 | Seluruh lintasan | Loop 51 titik, warm start | "Tebakan awal = solusi sebelumnya." |
| 8 | Validasi | Error posisi, beda sudut, `assert` | "Kami buktikan hasilnya benar, bukan hanya terlihat benar." |
| 9 | Plot hasil | `trajectory.png`, `joint_angles.png` | "Titik hasil tepat di atas lingkaran." |
| 10 | Animasi | `FuncAnimation` lalu GIF | "Ini robotnya menggambar lingkaran." |
| 11 | Kesimpulan | 5 poin | — |

### Detail kode yang perlu dipahami

- **`wrap_to_pi(a) = (a + π) % 2π − π`** memetakan sudut ke rentang [−π, π]. Ini perlu karena
  sudut 10° dan 370° sebenarnya sama. Tanpa wrap, dua metode bisa terlihat "beda 360°" padahal identik.
- **`np.arange(0, 10 + 1e-9, 0.2)`**: angka `1e-9` ditambahkan supaya 10 ikut terhitung. `arange`
  tidak menyertakan titik akhir, dan ada pembulatan floating point.
- **`xtol=ftol=gtol=1e-12`** adalah toleransi berhenti solver. Nilainya dibuat ketat supaya error
  numerik jauh di bawah 1e-6.
- **`assert err.max() < 1e-6`**: kalau gagal, notebook berhenti dengan error. Ini berfungsi sebagai tes otomatis.

---

## 4. Hasil (angka untuk slide)

| Ukuran | IK analitik | IK numerik |
|---|---|---|
| Error posisi maksimum | 1.1 × 10⁻¹⁶ m | 1.6 × 10⁻¹² m |
| Error posisi rata-rata | 4.8 × 10⁻¹⁷ m | 2.9 × 10⁻¹³ m |

- Beda sudut maksimum analitik vs numerik: **7.2 × 10⁻¹² rad** (praktis identik).
- Perubahan sudut terbesar antar titik: **6.65°**, jadi **tidak ada lompatan**.
- Titik pertama (0.45, 0.1) memberi q = [−0.476, 1.389] rad ≈ **[−27.3°, 79.6°]**.
- Rentang sudut selama gerakan: q1 ≈ −75° s/d −10°, q2 ≈ 78° s/d 148° (selalu positif, artinya elbow-down).

**Cara membaca angka error:**
- Error analitik ~1e-16 adalah batas presisi komputer (*machine epsilon*), jadi praktis nol.
- Error numerik ~1e-12 lebih besar karena solver berhenti setelah "cukup dekat", tapi tetap
  jauh lebih kecil dari 1 mikrometer (1e-6 m).

**Cara membaca `joint_angles.png`:** kurva q1 dan q2 mulus dan kembali ke nilai awal di t = 10 s,
karena lintasannya tertutup. Tanda × (numerik) jatuh tepat di garis (analitik).

---

## 5. Analitik vs numerik

| | Analitik | Numerik |
|---|---|---|
| Cara kerja | Rumus langsung | Iterasi / optimasi |
| Kecepatan | Sangat cepat | Lebih lambat (banyak iterasi) |
| Ketelitian | Eksak (~1e-16) | Sangat dekat (~1e-12) |
| Pilihan siku | Ditentukan eksplisit (`elbow="down"`) | Tergantung tebakan awal |
| Robot rumit (6-DOF, dst.) | Sering tidak ada rumusnya | Tetap bisa dipakai |
| Target di luar jangkauan | Langsung terdeteksi (\|c2\| > 1) | Solver hanya memberi titik "terdekat"; error-nya harus dicek sendiri |

**Kesimpulan:** analitik paling baik bila rumusnya ada. Numerik lebih umum, karena itu MATLAB
memakainya sebagai default.

---

## 6. Latihan tanya-jawab (kemungkinan pertanyaan dosen)

**T: Apa bedanya FK dan IK?**
J: FK menghitung posisi dari sudut, jawabannya selalu unik. IK menghitung sudut dari posisi,
jawabannya bisa lebih dari satu atau tidak ada.

**T: Kenapa robot ini tidak bisa mengatur orientasi tool?**
J: Robot hanya punya 2 sendi, jadi hanya 2 "kenop" yang bisa diputar. Posisi x dan y sudah
memakai keduanya. Untuk mengatur orientasi juga dibutuhkan sendi ke-3. Karena itu bobot
orientasi di MATLAB diberi 0.

**T: Apa yang terjadi kalau target di luar jangkauan?**
J: Pada rumus analitik, |c2| > 1 sehingga √(1 − c2²) tidak terdefinisi, dan program memberi
`ValueError`. Contohnya titik (1, 0) yang jaraknya 1 m, padahal jangkauan maksimum 0.6 m.

**T: Kenapa tebakan awal memakai solusi sebelumnya?**
J: Titik-titik lintasan berdekatan, jadi solusi sebelumnya sudah dekat dengan jawaban baru.
Solver jadi cepat dan tetap di konfigurasi siku yang sama. Kalau setiap titik dimulai dari [0, 0],
solver bisa "jatuh" ke elbow-up di sebagian titik sehingga lengan melompat-lompat.

**T: Kenapa hasil numerik sama dengan elbow-down?**
J: Kami mengeceknya secara eksperimen. Dari q0 = [0, 0], solver mendarat di solusi dengan q2 > 0,
dan warm start menjaganya di sana untuk semua titik. Lalu IK analitik kami set `elbow="down"`
supaya sama. Catatan jujur: q0 = [0, 0] adalah posisi lengan lurus (*singular*), sehingga dari
titik itu arah siku sebenarnya ditentukan oleh perilaku internal solver, bukan oleh teori.
Karena itu kami memverifikasinya dengan perbandingan sudut di bagian validasi.

**T: Apa itu singularitas?**
J: Konfigurasi di mana robot kehilangan kemampuan bergerak ke suatu arah. Pada robot ini terjadi
saat q2 = 0 (lengan lurus, di batas luar workspace) atau q2 = π (lengan terlipat). Lintasan kami
tidak melewati keduanya, karena q2 tetap di antara 78° dan 148°.

**T: Kenapa perlu wrap ke [−π, π] saat membandingkan sudut?**
J: Karena sudut θ dan θ + 2π menunjuk arah yang sama. Tanpa wrap, dua jawaban yang sebenarnya
identik bisa terlihat berbeda 360°.

**T: Kenapa pakai `least_squares`, bukan `minimize` biasa?**
J: Masalahnya memang berbentuk "jumlah kuadrat residual". `least_squares` dirancang khusus untuk
bentuk itu (keluarga Gauss-Newton / trust-region), sehingga lebih cepat dan stabil.

**T: Apa bedanya dengan versi MATLAB?**
J: Matematikanya sama. MATLAB memodelkan robot dengan `rigidBodyTree` dan solver
`inverseKinematics`. Kami cukup memakai dua konstanta panjang link dan fungsi FK sendiri, lalu
`least_squares` sebagai solver. Kami juga menambahkan IK analitik sebagai pembanding.

**T: Bagaimana kalau robotnya 3-DOF?**
J: Untuk posisi x dan y saja, robot menjadi *redundan* (punya tak hingga solusi). Sendi ke-3 bisa
dipakai untuk mengatur orientasi tool. Pendekatan numerik tetap bisa dipakai dengan menambah
residual orientasi.

---

## 7. Saran alur presentasi (±10 menit)

1. **Masalah (1 menit):** tampilkan GIF animasi dulu sebagai pembuka, lalu jelaskan
   *"bagaimana robot tahu sudut sendinya?"*.
2. **Konsep (2 menit):** tabel FK vs IK, gambar elbow-up vs elbow-down.
3. **Model & FK (1 menit):** diagram robot dan rumus FK; tekankan bahwa q2 relatif.
4. **IK analitik (2 menit):** segitiga dan hukum cosinus, kondisi |c2| ≤ 1.
5. **IK numerik (1.5 menit):** ide optimasi, bobot MATLAB `[0 0 0 1 1 0]`, warm start.
6. **Hasil (1.5 menit):** `trajectory.png`, `joint_angles.png`, tabel error.
7. **Kesimpulan (1 menit):** analitik vs numerik, pentingnya tebakan awal, keterbatasan 2-DOF.

**Tips:**
- Buka notebook dan jalankan *Restart & Run All* sebelum presentasi supaya semua output segar.
- Siapkan GIF (`outputs/ik_animation.gif`) secara terpisah, untuk berjaga-jaga kalau notebook lambat.
- Kalau diminta demo langsung, ubah `center` atau `radius` di bagian 4 lalu jalankan ulang.
  Coba juga radius yang membuat lingkaran keluar dari jangkauan (misalnya `center = [0.5, 0.1]`)
  untuk menunjukkan `ValueError`.

---

## 8. Checklist sebelum presentasi

- [ ] Bisa menjelaskan FK vs IK dengan kata-kata sendiri.
- [ ] Bisa menurunkan rumus `c2` dari hukum cosinus di papan.
- [ ] Bisa menjelaskan arti bobot `[0 0 0 1 1 0]`.
- [ ] Tahu mengapa tebakan awal = solusi sebelumnya.
- [ ] Hafal angka utama: L = 0.3 m, 51 titik, pusat (0.3, 0.1), r = 0.15, error < 1e-6 m.
- [ ] Bisa menjelaskan mengapa robot 2-DOF tidak bisa mengatur orientasi.
- [ ] Notebook sudah dijalankan ulang dan ketiga file di `outputs/` ada.

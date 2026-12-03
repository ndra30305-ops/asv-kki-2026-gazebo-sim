# 🚤 Simulasi ASV KKI 2026 — Gazebo Harmonic + ROS 2

Simulasi kapal otonom (*Autonomous Surface Vehicle*, ASV) pada arena yang dibuat mengikuti
**Panduan Kontes Kapal Indonesia (KKI) 2026**. Kapal mengikuti lintasan melewati 10 gerbang
bola apung, berhenti untuk **mengambil foto** di kotak hijau (permukaan) dan kotak biru
(bawah air), lalu **docking** dan menghitung waktu tempuh.

> **Project-1** · Mata kuliah: Arsitektur Sistem Robot Cerdas RET502 · Oleh: Bintang Andra Nugraha (4222401079) · Robotika, Politeknik Negeri Batam

![Gazebo (kiri) dan RViz (kanan) setelah simulasi selesai](docs/images/gazebo_rviz.jpg)

---

## 📑 Daftar Isi
1. [Fitur](#-fitur)
2. [Arena & Lintasan](#️-arena--lintasan)
3. [Cara Kerja Sistem](#️-cara-kerja-sistem)
4. [Struktur Repository](#-struktur-repository)
5. [Instalasi](#️-instalasi)
6. [Cara Menjalankan](#️-cara-menjalankan)
7. [Topik ROS 2 & Parameter](#-topik-ros-2--parameter)
8. [Hasil](#-hasil)
9. [Keterbatasan](#️-keterbatasan)
10. [Pengembangan Selanjutnya](#-pengembangan-selanjutnya)

---

## ✨ Fitur
- **Arena 60 × 30 m** (dua lajur kembar, kiri dan kanan) lengkap dengan dinding, air, dan pencahayaan terang.
- **10 pasang bola apung** merah–hijau (jarak 2 m), **3 bola docking biru** (jarak 30 cm), dermaga, serta kotak misi hijau dan biru.
- **Kapal ASV** 0,9 × 0,5 m dengan **dua kamera**: kamera permukaan dan kamera bawah air.
- **Path planning**: waypoint → spline *Catmull-Rom* → *pure pursuit*.
- **Misi otomatis**: ikuti jalur → foto di kotak biru → foto di kotak hijau → docking → catat waktu tempuh.
- **RViz** otomatis terbuka: peta arena, jalur rencana, jalur yang ditempuh, posisi kapal, dan tampilan kedua kamera.
- Pilihan **lajur kiri / kanan** (`lane:=left|right`).

## 🗺️ Arena & Lintasan
Bentuk lintasan diukur dari Gambar 1 pada Panduan KKI 2026 (skala 30 m per kolam) dan disimpan
dalam satuan meter di [`asv_arena/track.py`](asv_arena/track.py).

| Elemen | Jumlah | Keterangan |
|---|---|---|
| Bola hijau | 10 | Sisi **kanan** arah gerak kapal |
| Bola merah | 10 | Sisi **kiri** arah gerak kapal |
| Bola docking biru | 3 | Jarak antar pusat 0,30 m |
| Kotak hijau | 1 | Di permukaan air → foto **permukaan** |
| Kotak biru | 1 | 0,4 m di bawah air → foto **bawah air** |
| Dermaga | 1 | Titik start dan finish |

Urutan perjalanan: start di dermaga → sisi kanan → atas → sisi kiri → **kotak biru** → **kotak hijau** → kembali ke dermaga.

## ⚙️ Cara Kerja Sistem

```mermaid
flowchart LR
    A[track.py<br/>waypoint lintasan] --> B[Spline Catmull-Rom<br/>jalur halus]
    B --> C[Pure Pursuit<br/>hitung v dan ω]
    C -->|/cmd_vel| D[Gazebo<br/>kapal bergerak]
    D -->|/odom| C
    D -->|kamera| E[Mission node<br/>simpan foto PNG]
    C --> F[RViz]
```

**1. Path planning.** Titik tengah antar-gerbang bola dan titik kurva (`WAYPOINTS`) dihaluskan menjadi
jalur rapat 10 cm dengan interpolasi *Catmull-Rom* (fungsi `smooth_path` di [`track.py`](asv_arena/track.py)).

**2. Path following (pure pursuit).** Pada tiap langkah, kapal mencari titik di jalur sejauh
*lookahead* (1,5 m) di depannya, lalu menghitung kecepatan linear `v` dan kecepatan sudut `ω`
agar mengarah ke titik itu ([`planner.py`](asv_arena/planner.py)). Kecepatan otomatis turun di
tikungan dan saat mendekati dermaga.

**3. Misi (state machine)** di [`mission.py`](asv_arena/mission.py):

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> RUN: data /odom diterima
    RUN --> PHOTO: dekat kotak (< 0,35 m)
    PHOTO --> RUN: berhenti 1,5 dtk, foto tersimpan
    RUN --> DONE: sampai dermaga
    DONE --> [*]
```

Di tiap kotak, kapal berhenti 1,5 detik, menyimpan satu gambar PNG ke `~/asv_photos/`
(kamera permukaan untuk kotak hijau, kamera bawah air untuk kotak biru), lalu memeriksa
persentase piksel berwarna target dan menampilkannya di terminal (`OK` / `KOTAK TIDAK TERLIHAT`).

**4. Gerak kapal.** Memakai plugin `VelocityControl` Gazebo (gerak kinematik, **tanpa dinamika air**),
dan posisi sebenarnya dibaca dari plugin `OdometryPublisher`.

## 📁 Struktur Repository
```
asv-kki-2026-gazebo-sim/
├── asv_arena/
│   ├── track.py        # geometri lintasan (EDIT di sini untuk ubah bentuk lapangan)
│   ├── world_gen.py    # generator world Gazebo (.sdf)
│   ├── planner.py      # pure pursuit
│   └── mission.py      # node ROS 2: misi, foto, docking, visualisasi RViz
├── launch/arena.launch.py   # menjalankan Gazebo + bridge + misi + RViz
├── worlds/                  # asv_arena.sdf (lajur kiri), asv_arena_right.sdf (lajur kanan)
├── rviz/arena.rviz          # konfigurasi RViz
├── docs/images/             # screenshot Gazebo + RViz dan foto hasil misi
├── package.xml  setup.py  setup.cfg  resource/
└── README.md  LICENSE
```

## 🛠️ Instalasi

**Persyaratan:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (`gz sim`) · GPU dengan OpenGL.
Dites oleh penulis di Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic.

```bash
# 1. Paket ROS 2 yang dibutuhkan
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz python3-numpy

# 2. Ambil kode ke dalam workspace
mkdir -p ~/arena_ws/src && cd ~/arena_ws/src
git clone https://github.com/ndra30305-ops/asv-kki-2026-gazebo-sim.git

# 3. Build
source /opt/ros/jazzy/setup.bash
cd ~/arena_ws
colcon build --symlink-install --packages-select asv_arena
source install/setup.bash
```

## ▶️ Cara Menjalankan
```bash
source /opt/ros/jazzy/setup.bash
source ~/arena_ws/install/setup.bash

ros2 launch asv_arena arena.launch.py                # lajur kiri
ros2 launch asv_arena arena.launch.py lane:=right    # lajur kanan (cermin)
ros2 launch asv_arena arena.launch.py rviz:=false    # tanpa RViz
```
Gazebo dan RViz akan terbuka, lalu kapal berjalan sendiri (± 100 detik). Di akhir, terminal menampilkan
`SELESAI. Waktu tempuh NT = ... s`. Foto hasil misi ada di `~/asv_photos/`.

Setelah mengubah `track.py` atau `world_gen.py`, buat ulang world lalu build ulang:
```bash
cd ~/arena_ws/src/asv-kki-2026-gazebo-sim && python3 -m asv_arena.world_gen worlds/asv_arena.sdf
cd ~/arena_ws && colcon build --symlink-install --packages-select asv_arena
```

## 📡 Topik ROS 2 & Parameter

| Topik | Tipe | Arah | Fungsi |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | masuk | Posisi dan arah kapal |
| `/cmd_vel` | `geometry_msgs/Twist` | keluar | Perintah gerak kapal |
| `/camera/surface/image` | `sensor_msgs/Image` | masuk | Kamera permukaan |
| `/camera/underwater/image` | `sensor_msgs/Image` | masuk | Kamera bawah air |
| `/planned_path` | `nav_msgs/Path` | keluar | Jalur rencana (RViz) |
| `/traveled_path` | `nav_msgs/Path` | keluar | Jalur yang sudah ditempuh |
| `/arena_markers`, `/asv_marker` | `visualization_msgs` | keluar | Bola, dermaga, kotak, kapal |

| Parameter | Default | Keterangan |
|---|---|---|
| `lane` | `left` | Lajur yang dipakai (`left` / `right`) |
| `speed` | `0.8` | Kecepatan maksimum (m/s) |
| `lookahead` | `1.5` | Jarak pandang pure pursuit (m) |
| `photo_dir` | `~/asv_photos` | Folder penyimpanan foto |

## 📸 Hasil

### Tampilan simulasi
Gazebo (kiri) dan RViz (kanan) setelah simulasi selesai. Di RViz, garis hijau adalah jalur rencana dan
garis merah adalah jalur yang benar-benar ditempuh kapal; keduanya hampir berimpit. Kapal (oranye)
berhenti di dermaga (abu-abu) pada akhir misi, setelah melewati kotak biru dan kotak hijau.

![Gazebo dan RViz](docs/images/gazebo_rviz.jpg)

### Foto hasil misi
| Foto kotak hijau (kamera permukaan) | Foto kotak biru (kamera bawah air) |
|---|---|
| ![Surface](docs/images/surface.png) | ![Underwater](docs/images/underwater.png) |

- **Foto permukaan:** kotak hijau terlihat besar di bagian bawah gambar dengan tepi atasnya jelas.
  Dinding kolam dan 3 bola docking biru juga terlihat di kejauhan.
- **Foto bawah air:** seluruh gambar berwarna biru, sehingga **bentuk kotak belum terlihat**. Kamera
  dipasang terlalu dekat dengan kotak (lihat bagian Keterbatasan).

**Waktu tempuh:** `99 detik`

## ⚠️ Keterbatasan
- Gerak kapal **kinematik**, tanpa gaya apung, hambatan air, atau gelombang.
- Lintasan memakai **koordinat tetap**; belum mendeteksi bola dari kamera.
- Kamera bawah air dipasang menghadap lurus ke bawah pada jarak sangat dekat dari kotak, sehingga fotonya penuh warna biru dan tepi kotak tidak terlihat (terbukti pada hasil di atas). Perbaikan: pindahkan kamera lebih tinggi atau ke depan lambung.
- Belum ada dashboard web, deteksi tabrakan, dan penilaian otomatis seperti di panduan KKI.

## 🚀 Pengembangan Selanjutnya
- Deteksi bola merah/hijau dari kamera (OpenCV) sebagai pengganti jalur tetap.
- Peta dan navigasi dengan Nav2.
- Dashboard web untuk menampilkan foto dan posisi kapal.
- Penerapan ke robot nyata (mini PC, encoder, webcam).

## 📚 Referensi
- Panduan Kontes Kapal Indonesia (KKI) 2026, Dit. Belmawa.
- [Gazebo Sim (Harmonic)](https://gazebosim.org/docs/harmonic) · [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)

## 📄 Lisensi
[MIT](LICENSE)

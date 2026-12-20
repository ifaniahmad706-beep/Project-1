# RET502: Project-1 — Simulasi Arsitektur Robot (ROS 2 Jazzy, Gazebo Harmonic, & RViz)

Repository ini berisi implementasi dan dokumentasi lengkap **Project-1** mata kuliah **RET502**: simulasi robot *differential drive* berbasis **ROS 2 Jazzy** dan **Gazebo Harmonic** yang bernavigasi secara otonom dari titik *start* melewati rintangan (*obstacle*) bola dan balok berwarna hingga *docking* di titik *finish*, disertai pelacakan posisi berbasis **overhead camera + ArUco marker**, fusi orientasi **IMU**, kendali **LED indikator**, serta visualisasi real-time di **RViz2**.

---

## Daftar Isi

1. [Gambaran Tugas & Spesifikasi Arena](#1-gambaran-tugas--spesifikasi-arena)
2. [Arsitektur Sistem & Alur Data](#2-arsitektur-sistem--alur-data)
3. [Struktur Repository](#3-struktur-repository)
4. [Cara Kerja Kontroler (`aruco_route_follower_v7.py`)](#4-cara-kerja-kontroler-aruco_route_follower_v7py)
5. [Prasyarat & Penyiapan Workspace](#5-prasyarat--penyiapan-workspace)
6. [Verifikasi Konfigurasi RViz (`arena.rviz` & `arena_light.rviz`)](#6-verifikasi-konfigurasi-rviz-arenarviz--arena_lightrviz)
7. [Panduan Menjalankan Simulasi (Langkah demi Langkah)](#7-panduan-menjalankan-simulasi-langkah-demi-langkah)
8. [Dokumentasi Hasil Simulasi & Pengujian](#8-dokumentasi-hasil-simulasi--pengujian)
9. [Penanganan Kendala (*Troubleshooting*)](#9-penanganan-kendala-troubleshooting)

---

## 1. Gambaran Tugas & Spesifikasi Arena

Sesuai instruksi tugas **RET502: Project-1**:
1. Membuat simulasi arsitektur robot menggunakan **Gazebo** dan **ROS 2**.
2. Menjalankan misi robot dari titik **start** melewati rangkaian *obstacle* hingga **docking ke finish**.
3. Memvisualisasikan pergerakan robot menggunakan **RViz**.
4. Mendokumentasikan arsitektur, cara menjalankan, dan hasil simulasi secara rinci.

### Spesifikasi Arena (`make_track_world.py` & `track.sdf`)
Arena dimodelkan pada skala **1:10** dari gambar kerja ($30 \times 30$ satuan $\rightarrow 3.0 \times 3.0\text{ m}$):

| Komponen | Spesifikasi |
| :--- | :--- |
| **Ukuran Arena** | $3.0\text{ m} \times 3.0\text{ m}$ (frame dunia `track_world` / `map`) |
| **Titik Start Robot** | $x = 1.068\text{ m},\; y = -1.052\text{ m},\; z = 0.05\text{ m},\; \text{yaw} = 1.5708\text{ rad}$ (menghadap $+Y$, di depan `balok_start`) |
| **Titik Finish (Docking)** | $x = 0.8152\text{ m},\; y = -1.2636\text{ m}$ (di samping `balok_start` dan 3 bola biru penanda *finish*) |
| **Obstacle Bola (23 buah)** | Radius $r = 0.03\text{ m}$: 10 pasang bola **Hijau–Merah** berjarak $20\text{ cm}$ antar pasangan di sepanjang lintasan, serta 3 bola **Biru** di area *finish* |
| **Obstacle / Penanda Balok** | `balok_start` (biru, di start/finish), `balok_biru` di $(-0.9701, -0.8723)$, dan `balok_hijau` di $(-0.7011, -1.1658)$, tinggi $0.10\text{ m}$ |
| **Kamera Overhead** | Model `overhead_camera` pada $(0, 0, 3.5\text{ m})$ menghadap lurus ke bawah, resolusi $1000 \times 1000\text{ px}$, `hfov = 0.92 rad`, `15 Hz` |
| **Rute Waypoint (`route.csv`)** | 271 titik *waypoint* hasil interpolasi kurva *Catmull-Rom* (`spacing = 0.02 m` saat di-*resample* oleh kontroler) |

---

## 2. Arsitektur Sistem & Alur Data

Simulasi menghubungkan **Gazebo Harmonic**, **ROS 2 Jazzy** (melalui `ros_gz_bridge`), node **kontroler otonom**, dan **RViz2**:

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic (track_world)"]
        CAM["overhead_camera<br/>(1000x1000 @ 15 Hz)"]
        IMU["IMU Sensor<br/>(100 Hz)"]
        DIFF["DiffDrive Plugin<br/>(wheel_sep=0.084m, r=0.02m)"]
        VIS["Service /world/track_world/visual_config<br/>(LED Biru & Hijau)"]
    end

    subgraph BR["ros_gz_bridge (parameter_bridge)"]
        B1["/overhead/image_raw"]
        B2["/imu"]
        B3["/clock"]
        B4["/cmd_vel"]
    end

    subgraph CTL["Kontroler (aruco_route_follower_v7.py)"]
        DET["Deteksi ArUco ID 0<br/>(DICT_4X4_50) + Fusi IMU"]
        PP["Kalibrasi &<br/>Pure-Pursuit"]
        LED["LedController (latch=True)<br/>& ShotTrigger"]
    end

    subgraph VIZ["RViz2 (viz.launch.py)"]
        RSP["robot_state_publisher &<br/>joint_state_publisher"]
        SCN["rviz_scene.py<br/>(/arena_markers, /route_path)"]
        RV["RViz2<br/>(arena_light.rviz / arena.rviz)"]
    end

    CAM --> B1 --> DET
    IMU --> B2 --> DET
    GZ --> B3 --> CTL
    DET --> PP --> B4 --> DIFF
    DET --> LED --> VIS
    CTL -->|"/tf (map -> base_link)"| RV
    CTL -->|"/robot_trail & /led_markers"| RV
    RSP -->|"/robot_description"| RV
    SCN -->|"/arena_markers"| RV
    B1 -.->|"khusus arena.rviz (camera:=true)"| RV
```

### Arsitektur Robot (`robot_scaled_led2.urdf`)
Robot (`swarm_robot`) merupakan robot beroda *differential drive* yang diskalakan menggunakan `scale_urdf.py`:
- **`base_link`**: bodi utama (`body_black.obj`), dilengkapi plugin `gz::sim::systems::DiffDrive` (`wheel_separation = 0.084 m`, `wheel_radius = 0.02 m`, mendengarkan `/cmd_vel`).
- **`left_wheel` & `right_wheel`**: dua roda penggerak (`kiri_depan.obj` & `kanan_depan.obj`, joint `continuous`, $\mu_1 = \mu_2 = 100.0$).
- **`imu_link`**: sensor IMU (`100 Hz`, topik `/imu`) dengan *Gaussian noise* pada kecepatan sudut dan percepatan linier.
- **`aruco_bg_link` & `aruco_link`**: pelat putih ($9.5 \times 9.5\text{ cm}$) dan marker ArUco ID `0` ($8.0 \times 8.0\text{ cm}$, `aruco0.png`) di atas robot ($x = +0.023\text{ m},\; z = 0.081\text{ m}$ relatif terhadap `base_link`).
- **`led_green_link` & `led_blue_link`**: dua LED berbentuk bola ($r = 0.01\text{ m}$) di bagian belakang bodi ($x = -0.04539\text{ m},\; y = \pm 0.020176\text{ m},\; z = 0.072645\text{ m}$), dikendalikan secara dinamis melalui service Gazebo `/world/track_world/visual_config`.

---

## 3. Struktur Repository

```text
Project-1/
├── README.md                                  # Dokumentasi utama project
├── .gitignore                                 # Pengecualian file cache/sistem
└── sim_track/
    ├── meshes/                                # Asset 3D (.obj/.mtl) & tekstur marker ArUco
    │   ├── body_black.obj / .mtl              # Mesh bodi robot
    │   ├── kiri_depan.obj / .mtl              # Mesh roda kiri
    │   ├── kanan_depan.obj / .mtl             # Mesh roda kanan
    │   ├── ball.obj / .mtl                    # Mesh pendukung
    │   └── aruco/                             # Gambar marker ArUco (aruco0.png, dll.)
    ├── rviz/
    │   ├── arena_light.rviz                   # Konfigurasi RViz ringan (default viz.launch.py)
    │   └── arena.rviz                         # Konfigurasi RViz + panel Kamera Atas
    ├── screenshots/                           # Kumpulan bukti screenshot hasil simulasi
    │   ├── 20261023_215453_blue.png           # Bukti LED Biru menyala di samping balok biru
    │   ├── 20261023_215459_green.png          # Bukti LED Hijau menyala (mode latch) di samping balok hijau
    │   └── ...                                # Riwayat tangkapan layar uji coba & bukti marker hilang
    ├── scripts/
    │   ├── run_track.sh                       # Menjalankan Gazebo + memposisikan kamera GUI tepat di atas arena
    │   ├── viz.launch.py                      # Launch RViz + robot_state_publisher + rviz_scene.py
    │   ├── rviz_scene.py                      # Publisher MarkerArray arena (/arena_markers) & static TF
    │   ├── aruco_route_follower_v7.py         # Kontroler final (v7: pure-pursuit, IMU, LED latch, RViz, bukti otomatis)
    │   ├── aruco_route_follower*.py           # Riwayat iterasi kontroler (v1, _led, v2 s/d v6)
    │   ├── scale_urdf.py                      # Utilitas penskalaan URDF, penyesuaian ukuran marker, & penambahan LED
    │   ├── debug_overhead.py                  # Utilitas pengecekan gambar kamera atas & deteksi ArUco
    │   ├── test_led.py                        # Utilitas pengujian varian service visual_config LED
    │   └── led_color.py                       # Utilitas uji warna LED langsung di Gazebo
    ├── urdf/
    │   ├── robot_original.urdf                # Model URDF awal sebelum penskalaan
    │   ├── robot_scaled.urdf                  # Model URDF hasil skala
    │   ├── robot_scaled_led.urdf              # Model URDF dengan LED merah-hijau
    │   └── robot_scaled_led2.urdf             # Model URDF final dengan LED biru-hijau (dipakai di simulasi)
    └── worlds/
        ├── make_track_world.py                # Generator track.sdf, route.csv, zones.json, dan layout.json
        ├── track.sdf                          # File world Gazebo Harmonic
        ├── route.csv                          # Daftar waypoint rute (x, y, yaw)
        ├── zones.json                         # Koordinat pusat zona balok biru & hijau
        └── layout.json                        # Deskripsi lengkap objek arena untuk RViz
```

### Evolusi Kontroler (`scripts/aruco_route_follower*.py`)
| Versi | Fitur yang Ditambahkan |
| :--- | :--- |
| `aruco_route_follower.py` | Navigasi dasar kamera atas (ArUco) + IMU + kalibrasi otomatis + pure-pursuit |
| `aruco_route_follower_led.py` | Penambahan kontrol LED (merah/hijau) berdasarkan kedekatan ke zona balok |
| `aruco_route_follower_v2.py` | LED biru + hijau + penyimpanan screenshot otomatis saat melewati balok |
| `aruco_route_follower_v3.py` | Pembukaan otomatis gambar screenshot (`xdg-open` + `notify-send`) |
| `aruco_route_follower_v4.py` | Publikasi data RViz: TF `map -> base_link`, `/robot_trail`, dan `/led_markers` |
| `aruco_route_follower_v5.py` | Penyimpanan gambar bukti otomatis saat marker hilang |
| `aruco_route_follower_v6.py` | Filter jeda singkat: `lost_timeout = 1.0 s`, bukti disimpan hanya jika hilang `> 2.0 s` |
| **`aruco_route_follower_v7.py`** | **Final:** mode `led_latch:=true` (LED yang sudah menyala tetap menyala permanen sampai *finish*; atau `led_latch:=false` untuk mode bergantian) |

---

## 4. Cara Kerja Kontroler (`aruco_route_follower_v7.py`)

1. **Deteksi Posisi Global (Overhead ArUco)**
   - Mengonversi citra `/overhead/image_raw` ke *grayscale* dan mendeteksi marker ID `0` (`DICT_4X4_50`) dengan optimasi *Region of Interest* ($\pm 90\text{ px}$ di sekitar posisi terakhir) dan multi-skala (`scales = [2, 1, 3]`).
   - Mengubah koordinat piksel ke meter pada bidang arena dengan memperhitungkan tinggi marker (`marker_z = 0.131 m`), tinggi kamera (`3.5 m`), dan `hfov = 0.92 rad`.
2. **Fase Kalibrasi (~2 detik)**
   - Robot bergerak maju pelan ($v = 0.04\text{ m/s}$) selama $2\text{ detik}$ untuk mengukur arah gerak aktual terhadap orientasi marker ArUco, sehingga `offset` arah robot terhitung otomatis tanpa *hardcode*.
3. **Pelacakan Rute (*Pure-Pursuit*) & Fusi Orientasi**
   - Orientasi robot menggabungkan integrasi giroskop IMU (`/imu`) yang halus dengan koreksi berkala dari sudut marker kamera atas untuk mencegah *drift*.
   - Kecepatan linier maksimum `vmax = 0.05 m/s` (melambat otomatis dalam $10\text{ cm}$ terakhir hingga berhenti saat jarak ke titik akhir `< 0.02 m`).
4. **Indikator LED Permanen (`led_latch = True`) & Screenshot Otomatis**
   - Saat robot memasuki radius `led_radius = 0.20 m` dari `balok_biru`, LED Biru menyala permanen dan `ShotTrigger` menyimpan frame jarak terdekat ke `~/sim_track/screenshots/<waktu>_blue.png`.
   - Saat robot memasuki radius `0.20 m` dari `balok_hijau`, LED Hijau menyala permanen dan menyimpan `<waktu>_green.png`, sehingga kedua LED tetap menyala hingga robot mencapai garis *finish*.
5. **Pengaman Kehilangan Marker**
   - Jika marker tidak terdeteksi $> 1.0\text{ detik}$, robot berhenti. Jika berlanjut $> 2.0\text{ detik}$, skrip menyimpan bukti visual penuh (`hilang_<waktu>_penuh.png`) dan *zoom* 4× di sekitar posisi terakhir (`hilang_<waktu>_dekat.png`).

---

## 5. Prasyarat & Penyiapan Workspace

- **Sistem Operasi & Middleware:** Ubuntu 24.04 dengan **ROS 2 Jazzy** dan **Gazebo Harmonic (`gz sim`)**.
- **Paket Pendukung:** `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher`, `ros-jazzy-rviz2`, Python 3 (`numpy`, `opencv-python`).

Salin atau tautkan folder `sim_track` dari repository ini ke direktori home (`~/sim_track`) agar seluruh skrip launch berjalan sesuai path default:

```bash
git clone https://github.com/ifaniahmad706-beep/Project-1.git
cp -r Project-1/sim_track ~/sim_track
```

> **Catatan Path Mesh pada URDF:**  
> Di dalam `sim_track/urdf/robot_scaled_led2.urdf` (serta varian URDF lain), path mesh dan tekstur ArUco saat ini mengarah ke `/home/selvia/sim_track/meshes/...`. Jika dijalankan pada user Linux lain, sesuaikan path tersebut ke `$HOME` dengan perintah berikut:
> ```bash
> sed -i "s|/home/selvia|$HOME|g" ~/sim_track/urdf/*.urdf
> ```

---

## 6. Verifikasi Konfigurasi RViz (`arena.rviz` & `arena_light.rviz`)

Pada konfigurasi RViz terbaru (`arena_light.rviz` sebagai default ringan dan `arena.rviz` dengan panel kamera atas), tampilan **Rute (kuning)** dan label teks **START / FINISH** di atas balok start telah dihilangkan. Yang ditampilkan tersisa:
- **Arena** (`/arena_markers` — lantai, bola, balok, zona LED)
- **Jejak robot (ungu)** (`/robot_trail`)
- **Robot** (`/robot_description` via TF `map -> base_link`)
- **Status LED** (`/led_markers`)
- *(Opsional pada `arena.rviz`)* **Kamera atas** (`/overhead/image_raw`)

Pastikan konfigurasi RViz ringan maupun lengkap sudah bersih dari `"Rute (kuning)"`:

```bash
grep -c "Rute (kuning)" ~/sim_track/rviz/arena_light.rviz
grep -c "Rute (kuning)" ~/sim_track/rviz/arena.rviz
```
Keduanya harus menghasilkan **`0`**.

Untuk menjalankan **RViz dengan panel kamera atas (`arena.rviz`)** secara langsung:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/sim_track/scripts/viz.launch.py camera:=true
```
Atau mode **ringan (`arena_light.rviz`)** yang dipakai secara default:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/sim_track/scripts/viz.launch.py
```

---

## 7. Panduan Menjalankan Simulasi (Langkah demi Langkah)

Jika masih ada terminal simulasi sebelumnya yang berjalan, hentikan terlebih dahulu dengan `Ctrl+C`. Buka terminal baru (**`Ctrl+Alt+T`**) untuk setiap langkah berikut dan **jangan tutup** terminal yang sudah dibuka:

### Terminal A — Menjalankan Arena Gazebo
```bash
TINGGI=1.8 bash ~/sim_track/scripts/run_track.sh
```
*Tunggu sampai jendela Gazebo terbuka dan kamera GUI mengarah ke atas arena.*

### Terminal B — Spawn Model Robot (`robot_scaled_led2.urdf`)
*(Jalankan setelah arena tampil di Terminal A)*
```bash
ros2 run ros_gz_sim create -world track_world \
  -file ~/sim_track/urdf/robot_scaled_led2.urdf \
  -name robot -x 1.068 -y -1.052 -z 0.05 -Y 1.5708
```
*Tunggu sampai muncul output `Entity creation successful.`*

### Terminal C — Menjalankan ROS–Gazebo Bridge
```bash
ros2 run ros_gz_bridge parameter_bridge \
  /imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /overhead/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist
```
*Tunggu sekitar 5 detik agar seluruh bridge topik aktif.*

### Terminal E — Menjalankan Visualisasi RViz2
*(Default memakai `arena_light.rviz`; tambahkan `camera:=true` bila ingin memakai `arena.rviz`)*
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/sim_track/scripts/viz.launch.py
```
*Pastikan di RViz tidak ada garis kuning maupun tulisan START/FINISH—hanya arena, jejak ungu, robot, dan status LED.*

### Terminal D — Menjalankan Kontroler Otonom `v7`
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/sim_track/scripts/aruco_route_follower_v7.py --ros-args \
  -p route_csv:=$HOME/sim_track/worlds/route.csv \
  -p zones_json:=$HOME/sim_track/worlds/zones.json -p use_sim_time:=true
```

---

## 8. Dokumentasi Hasil Simulasi & Pengujian

Seluruh bukti tangkapan layar dari simulasi tersimpan di folder [`sim_track/screenshots/`](sim_track/screenshots/).

### A. Hasil Eksekusi Mode Final (`led_latch=True` — Kedua LED Menyala Hingga Finish)

1. **Robot Melewati Zona Balok Biru (`LED BIRU` Aktif)**  
   - **File bukti:** [`20261023_215453_blue.png`](sim_track/screenshots/20261023_215453_blue.png)  
   - **Telemetry terdeteksi:** `2026-10-23 21:54:53`, posisi robot `x=-1.02 y=-1.01 m`, jarak terdekat ke pusat balok biru **`14.7 cm`**.  
   - **Perilaku:** LED biru pada bagian belakang robot menyala terang saat berada di dalam radius zona balok biru.

   ![Bukti LED Biru Menyala di Samping Balok Biru](sim_track/screenshots/20261023_215453_blue.png)

2. **Robot Melewati Zona Balok Hijau (`LED HIJAU` Aktif + `LED BIRU` Tetap Menyala Permanen)**  
   - **File bukti:** [`20261023_215459_green.png`](sim_track/screenshots/20261023_215459_green.png)  
   - **Telemetry terdeteksi:** `2026-10-23 21:54:59`, posisi robot `x=-0.69 y=-1.04 m`, jarak terdekat ke pusat balok hijau **`13.0 cm`**.  
   - **Perilaku:** LED hijau menyala di samping balok hijau sementara LED biru tetap menyala (*latch*) menuju area *docking finish*.

   ![Bukti LED Hijau dan Biru Menyala Bersama](sim_track/screenshots/20261023_215459_green.png)

### B. Contoh Dokumentasi Debugging (Deteksi Marker Hilang)

Selama pengembangan kontroler (`v5`–`v7`), fitur penyimpanan bukti otomatis berhasil menangkap kasus ketika marker ArUco sempat tidak terbaca kamera atas lebih dari $2\text{ detik}$, lengkap dengan tampilan penuh dan potongan *zoom* 4× di posisi terakhir robot untuk analisis:

- **File bukti penuh:** [`hilang_20261017_230254_penuh.png`](sim_track/screenshots/hilang_20261017_230254_penuh.png)  
- **File bukti dekat:** [`hilang_20261017_230254_dekat.png`](sim_track/screenshots/hilang_20261017_230254_dekat.png)

![Bukti Pengujian Deteksi Marker Hilang](sim_track/screenshots/hilang_20261017_230254_penuh.png)

### C. Kriteria Verifikasi Saat Simulasi Berjalan
- **Saat robot mencapai *finish*:**  
  Periksa log Terminal D untuk baris `LED blue: MENYALA (permanen) ...`, `LED green: MENYALA (permanen) ...`, dan `FINISH: rute selesai`, serta pastikan pada jendela **RViz** dan **Gazebo** kedua indikator LED masih dalam kondisi menyala.
- **Jika robot berhenti di tengah jalan:**  
  **Jangan langsung menekan `Ctrl+C`** — tunggu beberapa detik hingga Terminal D mencetak baris:  
  `BUKTI marker hilang disimpan: ...hilang_<stamp>_penuh.png dan ...hilang_<stamp>_dekat.png`  
  lalu gunakan kedua gambar `hilang_...` tersebut bersama screenshot jendela Gazebo untuk diagnosa.

---

## 9. Penanganan Kendala (*Troubleshooting*)

| Gejala | Penyebab Umum | Solusi |
| :--- | :--- | :--- |
| Model robot tidak tampil / mesh putih | Path mesh di `robot_scaled_led2.urdf` masih mengarah ke `/home/selvia/...` | Jalankan `sed -i "s|/home/selvia|$HOME|g" ~/sim_track/urdf/*.urdf` |
| Error `Robot tidak bergerak saat kalibrasi` | Bridge `/cmd_vel` belum aktif atau robot belum di-spawn | Pastikan Terminal B (`Entity creation successful.`) & Terminal C sudah jalan sebelum Terminal D |
| Marker ArUco sulit terdeteksi | Resolusi/pencahayaan kamera atau variasi marker terbalik | Jalankan `python3 ~/sim_track/scripts/debug_overhead.py` saat simulasi & bridge aktif untuk memeriksa `/tmp/overhead.png` dan `/tmp/overhead_crop.png` |
| LED tidak menyala di Gazebo | Service `/world/track_world/visual_config` tidak merespons | Uji manual dengan `python3 ~/sim_track/scripts/led_color.py blue 0 0 1` atau `python3 ~/sim_track/scripts/test_led.py` |

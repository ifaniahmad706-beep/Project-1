#!/usr/bin/env python3
"""Robot mengikuti route.csv memakai kamera atas (ArUco) + IMU + LED.  ROS 2 Jazzy.

VERSI v7 (v6 + LED permanen: sekali menyala tetap menyala sampai akhir; opsi -p led_latch:=false untuk bergantian): LED biru + hijau, screenshot otomatis terbuka, dan data untuk RViz (TF map->base_link, jejak, status LED) (file terpisah dari versi LED merah/hijau yang berhasil).
LED BIRU menyala hanya saat di samping balok Biru, LED HIJAU hanya saat di samping balok Hijau
(tidak pernah dua LED sekaligus). Saat tepat di samping tiap balok, screenshot arena disimpan.

Alur:
  1. Fase KALIBRASI: robot maju pelan ~2 detik untuk mengukur selisih arah marker
     terhadap arah maju robot (otomatis, tidak perlu diatur manual).
  2. Fase JALAN: pure-pursuit ke titik di depan pada rute, berhenti di ujung rute.
Aman: kalau marker tidak terlihat > 0.5 detik, robot berhenti.

Jalankan (setelah simulasi dan bridge hidup):
  source /opt/ros/jazzy/setup.bash
  python3 aruco_route_follower.py --ros-args -p route_csv:=$HOME/sim_track/worlds/route.csv
"""
import csv
import datetime
import json
import math
import os
import subprocess
import time

import numpy as np

try:
    import cv2
except ImportError:  # biar bagian hitung bisa diuji tanpa OpenCV
    cv2 = None


# ---------------------------------------------------------------- fungsi murni
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def meters_per_pixel(width, hfov, cam_h, marker_z):
    return 2.0 * (cam_h - marker_z) * math.tan(hfov / 2.0) / width


def pixel_to_world(cx, cy, w, h, mpp):
    """Kamera menghadap ke bawah: atas gambar = +Y, kanan gambar = +X."""
    return (cx - w / 2.0) * mpp, (h / 2.0 - cy) * mpp


def make_detector(dict_name="DICT_4X4_50"):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return lambda g: det.detectMarkers(g)[:2]
    p = cv2.aruco.DetectorParameters_create()
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)[:2]


def marker_pose(gray, detect, marker_id, mpp, hint=None, roi=90, scales=(1,)):
    """-> (x, y, yaw_marker, (cx_px, cy_px)) dalam meter/radian (frame arena), atau None.

    hint   : posisi piksel marker terakhir -> deteksi hanya di potongan +-roi piksel (cepat)
    scales : faktor perbesaran yang dicoba berurutan (marker kecil/buram lebih mudah terbaca)
    """
    h, w = gray.shape[:2]
    x0 = y0 = 0
    sub = gray
    if hint is not None:
        x0, y0 = max(int(hint[0]) - roi, 0), max(int(hint[1]) - roi, 0)
        sub = gray[y0:min(int(hint[1]) + roi, h), x0:min(int(hint[0]) + roi, w)]
    for up in scales:
        img = sub if up == 1 else cv2.resize(sub, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC)
        corners, ids = detect(img)
        if ids is None:
            continue
        for c, i in zip(corners, ids.flatten()):
            if int(i) != marker_id:
                continue
            pts = (c.reshape(4, 2) + 0.5) / up - 0.5 + np.array([x0, y0])
            cx, cy = pts.mean(axis=0)
            e = pts[1] - pts[0]                   # sisi atas marker (kiri-atas -> kanan-atas)
            yaw = math.atan2(-e[1], e[0])         # sumbu y gambar ke bawah -> dibalik
            x, y = pixel_to_world(cx, cy, w, h, mpp)
            return x, y, yaw, (cx, cy)
    return None


class Route:
    def __init__(self, pts, spacing=0.02):
        """pts: [(x, y), ...]; di-resample tiap `spacing` meter."""
        out = [pts[0]]
        for a, b in zip(pts, pts[1:]):
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(seg / spacing))
            for k in range(1, n + 1):
                t = k / n
                out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
        self.p = out
        self.i = 0

    def update(self, x, y, window=40):
        hi = min(len(self.p), self.i + window)
        self.i = min(range(self.i, hi), key=lambda k: math.hypot(self.p[k][0] - x, self.p[k][1] - y))
        return self.i

    def lookahead(self, lookahead):
        s, k = 0.0, self.i
        while k + 1 < len(self.p) and s < lookahead:
            s += math.hypot(self.p[k + 1][0] - self.p[k][0], self.p[k + 1][1] - self.p[k][1])
            k += 1
        return self.p[k]

    def finished(self, x, y, tol):
        return self.i >= len(self.p) - 3 and math.hypot(self.p[-1][0] - x, self.p[-1][1] - y) < tol


def control(x, y, yaw, target, vmax, kw, wmax):
    err = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
    v = 0.0 if abs(err) > 0.8 else vmax * math.cos(err) ** 2
    w = max(-wmax, min(wmax, kw * err))
    return v, w


def load_route(path):
    with open(path) as f:
        r = csv.DictReader(f)
        return [(float(row["x"]), float(row["y"])) for row in r]


# ------------------------------------------------------------------- node ROS
# ------------------------------------------------------------------ LED robot
# Posisi balok (frame arena, m) untuk sisi kiri; dihitung dari make_track_world.py
DEFAULT_ZONES = {                      # dipakai jika zones.json tidak diberikan (tata letak 3 x 3 m)
    "blue": [(-0.9701, -0.8723)],      # balok Biru di samping rute -> LED biru
    "green": [(-0.7011, -1.1658)],     # balok Hijau di samping rute -> LED hijau
}
DEFAULT_ARENA = (3.0, 3.0)             # lebar (x) dan panjang (y) lapangan, meter
LED_ON = {"green": (0.0, 1.0, 0.0), "blue": (0.0, 0.0, 1.0)}
BLUE_OPT = {"glow": 1.0, "unlit": False}     # pendar (x) dan tanpa pencahayaan untuk LED biru
LED_OFF = {"green": (0.0, 0.25, 0.0), "blue": (0.0, 0.0, 0.3)}
LABEL = {"blue": "BALOK BIRU - LED BIRU", "green": "BALOK HIJAU - LED HIJAU"}
EMISSIVE_OFF = "{r: 0 g: 0 b: 0 a: 1}"


def led_request(led, on):
    """Isi permintaan service visual_config (varian D hasil uji: nama visual + nama link)."""
    r, g, b = (LED_ON if on else LED_OFF)[led]
    c = f"{{r: {r} g: {g} b: {b} a: 1}}"
    # emissive WAJIB diset di kedua keadaan: saat mati harus dikosongkan (hitam),
    # kalau tidak LED tetap bercahaya dari nyala sebelumnya
    em = EMISSIVE_OFF
    if on:
        k = BLUE_OPT["glow"] if led == "blue" else 1.0
        em = "{r: %s g: %s b: %s a: 1}" % (r * k, g * k, b * k)
    spec = " specular {r: 0 g: 0 b: 0 a: 1}" if led == "blue" else ""    # tanpa kilap putih agar biru tidak pucat
    lit = " lighting: false" if (led == "blue" and BLUE_OPT["unlit"]) else ""
    return (f'name: "led_{led}_link_visual" parent_name: "led_{led}_link" '
            f"material {{{lit} ambient {c} diffuse {c}{spec} emissive {em} }}")


def led_command(world, led, on):
    return ["gz", "service", "-s", f"/world/{world}/visual_config",
            "--reqtype", "gz.msgs.Visual", "--reptype", "gz.msgs.Boolean",
            "--timeout", "1500", "--req", led_request(led, on)]


class LedController:
    """LED menyala hanya saat robot di samping balok; tidak pernah dua LED sekaligus.

    Di luar semua zona, kedua LED mati. Jika robot masuk dua zona, hanya zona terdekat yang menyala.
    Perintah dikirim hanya saat status berubah.
    """

    def __init__(self, world, zones, radius, hyst=0.02, runner=None, log=print, latch=False):
        self.world, self.zones, self.radius, self.hyst = world, zones, radius, hyst
        self.latch = latch          # True: LED yang sudah menyala tetap menyala sampai akhir
        self.log = log

        def _run(cmd):
            try:
                return subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:              # mis. perintah `gz` tidak ada di PATH
                self.log(f"Gagal menjalankan gz untuk LED: {e}")
        self.run = runner or _run
        self.state = {led: None for led in zones}      # None = belum pernah dikirim

    def update(self, x, y):
        if self.latch:                       # tiap LED independen; sekali menyala tidak pernah mati
            for led, pts in self.zones.items():
                d = min(math.hypot(x - px, y - py) for px, py in pts)
                want = bool(self.state[led]) or d < self.radius
                if want != self.state[led]:
                    self.state[led] = want
                    self.log(f"LED {led}: {'MENYALA (permanen)' if want else 'mati'} (robot di x={x:.2f} y={y:.2f})")
                    self.run(led_command(self.world, led, want))
            return
        best, best_d = None, 1e9
        for led, pts in self.zones.items():
            d = min(math.hypot(x - px, y - py) for px, py in pts)
            thr = self.radius + (self.hyst if self.state[led] else 0.0)   # histeresis anti-kedip
            if d < thr and d < best_d:
                best, best_d = led, d
        for led in self.zones:
            want = (led == best)
            if want != self.state[led]:
                self.state[led] = want
                self.log(f"LED {led}: {'MENYALA' if want else 'mati'} (robot di x={x:.2f} y={y:.2f})")
                self.run(led_command(self.world, led, want))

    def all_off(self):
        for led in self.zones:
            try:
                subprocess.run(led_command(self.world, led, False), timeout=5,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, subprocess.TimeoutExpired):
                pass


def load_zones(path):
    """-> (zones {warna: [(x, y), ...]}, (lebar_x, panjang_y)) dari zones.json; cadangan: bawaan."""
    if not path:
        return DEFAULT_ZONES, DEFAULT_ARENA
    with open(os.path.expanduser(path)) as f:
        d = json.load(f)
    return ({k: [tuple(p) for p in v] for k, v in d["zones"].items()}, tuple(d["arena"]))


# ------------------------------------------------------------ screenshot arena
class ShotTrigger:
    """Ambil gambar saat robot TEPAT di samping balok (titik terdekat) sambil LED-nya menyala.

    Selama robot di dalam zona dan LED menyala, frame dengan jarak terkecil disimpan. Begitu jarak
    mulai membesar (> rise) atau robot keluar zona, frame terbaik itu disimpan sebagai screenshot.
    Satu kali per zona.
    """

    def __init__(self, zones, radius, save, rise=0.02):
        self.zones, self.radius, self.save, self.rise = zones, radius, save, rise
        self.st = {n: {"best_d": None, "best": None, "done": False} for n in zones}

    def _fire(self, name):
        st = self.st[name]
        st["done"] = True
        frame, x, y, px, d = st["best"]
        self.save(name, frame, x, y, px, d)

    def update(self, x, y, px, frame_fn, led_on):
        for name, pts in self.zones.items():
            st = self.st[name]
            if st["done"]:
                continue
            d = min(math.hypot(x - a, y - b) for a, b in pts)
            if d < self.radius and led_on(name):
                if st["best_d"] is None or d < st["best_d"]:
                    st["best_d"], st["best"] = d, (frame_fn(), x, y, px, d)
                elif d > st["best_d"] + self.rise:
                    self._fire(name)
            elif st["best"] is not None:
                self._fire(name)


def arena_view(frame_bgr, arena, hfov, cam_h, zone_xy, robot_px, label, info, margin=0.10):
    """Potong gambar kamera atas ke area lapangan + beri keterangan."""
    h, w = frame_bgr.shape[:2]
    mpp = 2.0 * cam_h * math.tan(hfov / 2.0) / w          # skala di lantai
    ax, ay = arena
    x0 = max(int(w / 2 + (-ax / 2 - margin) / mpp), 0)
    x1 = min(int(w / 2 + (ax / 2 + margin) / mpp), w)
    y0 = max(int(h / 2 - (ay / 2 + margin) / mpp), 0)
    y1 = min(int(h / 2 + (ay / 2 + margin) / mpp), h)
    img = frame_bgr.copy()
    zx, zy = int(w / 2 + zone_xy[0] / mpp), int(h / 2 - zone_xy[1] / mpp)
    cv2.circle(img, (zx, zy), 6, (0, 255, 255), 2)                      # pusat balok
    cv2.circle(img, (int(robot_px[0]), int(robot_px[1])), 8, (255, 0, 255), 2)   # posisi robot
    out = img[y0:y1, x0:x1].copy()
    cv2.rectangle(out, (0, 0), (out.shape[1], 46), (0, 0, 0), -1)
    cv2.putText(out, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(out, info, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    return out


# ------------------------------------------------------------ data untuk RViz
LED_POS = {"green": (-0.045, 0.020, 0.085), "blue": (-0.045, -0.020, 0.085)}   # frame base_link (m)


def quat_z(yaw):
    """Kuaternion (x, y, z, w) untuk putaran yaw saja."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def base_from_marker(x, y, yaw, off):
    """Posisi base_link dari posisi marker (marker berada `off` meter di depan base_link)."""
    return x - off * math.cos(yaw), y - off * math.sin(yaw)


def led_viz(state):
    """-> ([(id, (x, y, z), (r, g, b, a)), ...], teks) status LED untuk RViz (mati = abu-abu)."""
    specs = []
    for i, led in enumerate(("green", "blue")):
        on = bool(state.get(led))
        rgb = LED_ON[led] if on else (0.2, 0.2, 0.2)
        specs.append((i, LED_POS[led], (*rgb, 1.0)))
    text = " + ".join(t for t, k in (("LED BIRU", "blue"), ("LED HIJAU", "green")) if state.get(k))
    return specs, text


def crop_zoom(frame_bgr, center, half=100, zoom=4):
    """Potong sekitar `center` (piksel) sebesar 2*half, lalu perbesar `zoom` kali."""
    h, w = frame_bgr.shape[:2]
    cx, cy = (w // 2, h // 2) if center is None else (int(center[0]), int(center[1]))
    x0, y0 = max(cx - half, 0), max(cy - half, 0)
    x1, y1 = min(cx + half, w), min(cy + half, h)
    return cv2.resize(frame_bgr[y0:y1, x0:x1], None, fx=zoom, fy=zoom, interpolation=cv2.INTER_NEAREST)


def show_shot(path, title, runner=None, log=print):
    """Buka gambar di penampil gambar bawaan + notifikasi desktop, agar langsung terlihat."""
    run = runner or (lambda cmd: subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                                  stderr=subprocess.DEVNULL))
    for cmd in (["notify-send", "-t", "5000", "Screenshot arena diambil", title],
                ["xdg-open", path]):
        try:
            run(cmd)
        except OSError as e:                      # mis. xdg-open / notify-send tidak ada
            log(f"Tidak bisa menjalankan {cmd[0]}: {e}")


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    class Follower(Node):
        def __init__(self):
            super().__init__("aruco_route_follower")
            P = self.declare_parameter
            P("route_csv", "")
            P("marker_id", 0)
            P("scales", [2, 1, 3])      # perbesaran yang dicoba saat deteksi
            P("hfov", 0.92)             # harus sama dengan kamera di track.sdf
            P("cam_height", 3.5)
            P("marker_z", 0.131)        # tinggi marker di atas lantai (m)
            P("vmax", 0.05)
            P("lookahead", 0.06)
            P("kw", 2.0)
            P("wmax", 1.5)
            P("finish_tol", 0.02)
            P("world", "track_world")
            P("led_enabled", True)
            P("led_radius", 0.20)       # jarak (m) dari pusat balok agar LED menyala
            P("led_blue_rgb", [0.0, 0.0, 1.0])   # warna LED biru saat menyala (R, G, B: 0..1)
            P("led_blue_glow", 1.0)             # pendar LED biru (1 = normal, >1 lebih terang)
            P("led_blue_unlit", False)          # True: tanpa bayangan/pencahayaan
            P("zones_json", "")         # file zones.json dari make_track_world.py
            P("shot_enabled", True)     # ambil screenshot saat tepat di samping balok
            P("shot_dir", "~/sim_track/screenshots")
            P("shot_open", True)        # buka gambar otomatis begitu screenshot tersimpan
            P("lost_timeout", 1.0)       # detik tanpa marker sebelum robot berhenti
            P("lost_evidence_after", 2.0)  # simpan gambar bukti hanya jika hilang selama ini (detik)
            P("led_latch", True)         # True: LED yang sudah menyala tetap menyala sampai akhir
            P("viz_enabled", True)       # kirim data ke RViz (TF, jejak, status LED)
            P("marker_offset_x", 0.023)  # marker berada 2,3 cm di depan base_link
            P("shot_rise", 0.02)        # tanda robot sudah melewati titik terdekat (m)
            g = lambda n: self.get_parameter(n).value
            self.g = g
            self.route = Route(load_route(g("route_csv")))
            LED_ON["blue"] = tuple(float(v) for v in g("led_blue_rgb"))
            BLUE_OPT["glow"], BLUE_OPT["unlit"] = float(g("led_blue_glow")), bool(g("led_blue_unlit"))
            self.zones, self.arena = load_zones(g("zones_json"))
            self.shots = None
            self.leds = LedController(g("world"), self.zones, g("led_radius"),
                                      log=self.get_logger().info, latch=g("led_latch")) if g("led_enabled") else None
            if g("shot_enabled"):
                self.shots = ShotTrigger(self.zones, g("led_radius"), self.save_shot, g("shot_rise"))
            self.viz = None              # (x, y, yaw) terbaru untuk RViz
            self.last_raw = None         # (gambar, encoding) terbaru, untuk bukti saat marker hilang
            self.last_px = None          # posisi piksel marker terakhir yang terbaca
            self.lost_active = False
            self.lost_saved = 0
            self.trail = Path()
            self.trail.header.frame_id = "map"
            if g("viz_enabled"):
                self.tf_br = TransformBroadcaster(self)
                self.trail_pub = self.create_publisher(Path, "/robot_trail", 1)
                self.led_pub = self.create_publisher(MarkerArray, "/led_markers", 1)
                self.create_timer(0.05, self.publish_tf)
                self.create_timer(0.2, self.publish_viz)
            self.detect = make_detector()
            self.pose = None            # (x, y, yaw_marker) terbaru
            self.hint = None            # posisi piksel marker terakhir (untuk ROI)
            self.t_pose = 0.0
            self.yaw = None             # yaw robot terestimasi (kamera + IMU)
            self.offset = None          # yaw robot = yaw marker + offset
            self.calib = []             # sampel selama kalibrasi
            self.t_calib0 = None
            self.t_imu = None
            self.done = False
            self.n_frames = self.n_det = 0
            self.proc = 0.0
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_subscription(Image, "/overhead/image_raw", self.on_image, qos_profile_sensor_data)
            self.create_subscription(Imu, "/imu", self.on_imu, 50)
            self.create_timer(0.05, self.step)
            self.create_timer(3.0, self.report)
            self.get_logger().info("Menunggu marker terlihat di kamera atas...")

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_imu(self, m):
            t = self.now()
            if self.yaw is not None and self.t_imu is not None:
                self.yaw = wrap(self.yaw + m.angular_velocity.z * (t - self.t_imu))
            self.t_imu = t

        def publish_tf(self):
            if self.viz is None:
                return
            x, y, yaw = self.viz
            bx, by = base_from_marker(x, y, yaw, self.g("marker_offset_x"))
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = "map", "base_link"
            t.transform.translation.x, t.transform.translation.y = bx, by
            _, _, t.transform.rotation.z, t.transform.rotation.w = quat_z(yaw)
            self.tf_br.sendTransform(t)

        def publish_viz(self):
            now = self.get_clock().now().to_msg()
            specs, text = led_viz(self.leds.state if self.leds else {})
            arr = MarkerArray()
            for i, pos, rgba in specs:
                m = Marker()
                m.header.frame_id, m.header.stamp = "base_link", now
                m.ns, m.id, m.type, m.action = "led", i, Marker.SPHERE, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.03
                m.color.r, m.color.g, m.color.b, m.color.a = rgba
                arr.markers.append(m)
            lab = Marker()
            lab.header.frame_id, lab.header.stamp = "base_link", now
            lab.ns, lab.id, lab.type = "led_teks", 10, Marker.TEXT_VIEW_FACING
            lab.action = Marker.ADD if text else Marker.DELETE
            lab.pose.position.z = 0.22
            lab.pose.orientation.w = 1.0
            lab.scale.z = 0.07
            lab.color.r = lab.color.g = lab.color.b = lab.color.a = 1.0
            lab.text = text
            arr.markers.append(lab)
            self.led_pub.publish(arr)

            if self.viz is not None:                       # jejak robot (titik tiap >= 2 cm)
                x, y, yaw = self.viz
                bx, by = base_from_marker(x, y, yaw, self.g("marker_offset_x"))
                if not self.trail.poses or math.hypot(
                        bx - self.trail.poses[-1].pose.position.x,
                        by - self.trail.poses[-1].pose.position.y) > 0.02:
                    ps = PoseStamped()
                    ps.header.frame_id = "map"
                    ps.pose.position.x, ps.pose.position.y = bx, by
                    ps.pose.orientation.w = 1.0
                    self.trail.poses.append(ps)
                    self.trail.poses = self.trail.poses[-3000:]
                self.trail.header.stamp = now
                self.trail_pub.publish(self.trail)

        def save_lost_frame(self):
            """Simpan gambar kamera atas saat marker hilang (maks. 3 kali), sebagai bukti."""
            if self.lost_active or self.lost_saved >= 3 or self.last_raw is None:
                return
            if self.now() - self.t_pose < self.g("lost_evidence_after"):
                return                                  # putus sebentar saja, abaikan
            self.lost_active = True
            self.lost_saved += 1
            d_dir = os.path.expanduser(self.g("shot_dir"))
            os.makedirs(d_dir, exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            bgr = self.to_bgr(*self.last_raw)
            full = os.path.join(d_dir, f"hilang_{stamp}_penuh.png")
            near = os.path.join(d_dir, f"hilang_{stamp}_dekat.png")
            cv2.imwrite(full, bgr)
            cv2.imwrite(near, crop_zoom(bgr, self.last_px))
            last = self.viz if self.viz else (float("nan"),) * 3
            self.get_logger().error(
                f"BUKTI marker hilang disimpan: {full} dan {near} | posisi terakhir x={last[0]:.2f} "
                f"y={last[1]:.2f} yaw={math.degrees(last[2]):.0f} derajat")

        def report(self):
            n = max(self.n_frames, 1)
            self.get_logger().info(
                f"kamera: {self.n_frames / 3.0:.1f} frame/s | marker terlihat di "
                f"{100.0 * self.n_det / n:.0f}% frame | deteksi {1000.0 * self.proc / n:.0f} ms/frame")
            self.n_frames = self.n_det = 0
            self.proc = 0.0

        @staticmethod
        def to_bgr(img, enc):
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()

        def save_shot(self, name, frame, x, y, px, d):
            d_dir = os.path.expanduser(self.g("shot_dir"))
            os.makedirs(d_dir, exist_ok=True)
            now = datetime.datetime.now()
            info = f"{now:%Y-%m-%d %H:%M:%S}  robot x={x:.2f} y={y:.2f} m  jarak ke balok {d*100:.1f} cm"
            view = arena_view(frame, self.arena, self.g("hfov"), self.g("cam_height"),
                              self.zones[name][0], px, LABEL.get(name, name), info)
            path = os.path.join(d_dir, f"{now:%Y%m%d_%H%M%S}_{name}.png")
            cv2.imwrite(path, view)
            self.get_logger().info(f"SCREENSHOT ({LABEL.get(name, name)}): {path}")
            if self.g("shot_open"):
                show_shot(path, LABEL.get(name, name), log=self.get_logger().warn)

        def on_image(self, m):
            t0 = time.perf_counter()
            self.n_frames += 1
            if m.encoding not in ("rgb8", "bgr8"):
                self.get_logger().warn(f"encoding {m.encoding} tidak didukung", once=True)
                return
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            self.last_raw = (img, m.encoding)
            gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if m.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
            mpp = meters_per_pixel(m.width, self.g("hfov"), self.g("cam_height"), self.g("marker_z"))
            sc = tuple(int(v) for v in self.g("scales"))
            p = marker_pose(gray, self.detect, self.g("marker_id"), mpp, hint=self.hint, scales=sc)
            if p is None and self.hint is not None:      # hilang di ROI -> cari di seluruh gambar
                p = marker_pose(gray, self.detect, self.g("marker_id"), mpp, scales=sc[:2])
            self.proc += time.perf_counter() - t0
            if p is None:
                self.hint = None
                return
            self.n_det += 1
            self.hint = p[3]
            self.last_px = p[3]
            self.lost_active = False
            self.pose, self.t_pose = p[:3], self.now()
            if self.shots is not None:
                self.shots.update(p[0], p[1], p[3], lambda: self.to_bgr(img, m.encoding),
                                  lambda n: bool(self.leds and self.leds.state.get(n)))
            if self.offset is not None:
                yc = wrap(p[2] + self.offset)
                # gabung IMU (halus) dan kamera (tanpa drift)
                self.yaw = yc if self.yaw is None else wrap(self.yaw + 0.3 * wrap(yc - self.yaw))

        def send(self, v, w):
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.pub.publish(t)

        def step(self):
            if self.done:
                return
            if self.pose is None or self.now() - self.t_pose > self.g("lost_timeout"):
                self.send(0.0, 0.0)
                if self.pose is not None:
                    self.get_logger().warn(f"Marker hilang > {self.g('lost_timeout'):.1f} s, robot berhenti", throttle_duration_sec=2.0)
                    self.save_lost_frame()
                return
            x, y, ym = self.pose
            if self.leds is not None:
                self.leds.update(x, y)

            # --- fase kalibrasi: maju lurus pelan, ukur arah gerak ---
            if self.offset is None:
                if self.t_calib0 is None:
                    self.t_calib0 = self.now()
                    self.calib = [(x, y, ym)]
                    self.get_logger().info("Kalibrasi arah: robot maju pelan ~2 detik")
                self.calib.append((x, y, ym))
                if self.now() - self.t_calib0 < 2.0:
                    self.send(0.04, 0.0)
                    return
                self.send(0.0, 0.0)
                x0, y0, _ = self.calib[0]
                if math.hypot(x - x0, y - y0) < 0.02:
                    self.get_logger().error("Robot tidak bergerak saat kalibrasi; cek bridge /cmd_vel")
                    self.done = True
                    return
                move = math.atan2(y - y0, x - x0)
                sin = sum(math.sin(c[2]) for c in self.calib[-10:])
                cos = sum(math.cos(c[2]) for c in self.calib[-10:])
                self.offset = wrap(move - math.atan2(sin, cos))
                self.yaw = wrap(ym + self.offset)
                self.get_logger().info(f"offset arah marker->robot = {math.degrees(self.offset):.1f} derajat")
                return

            # --- fase jalan ---
            yaw = self.yaw if self.yaw is not None else wrap(ym + self.offset)
            self.viz = (x, y, yaw)
            self.route.update(x, y)
            if self.route.finished(x, y, self.g("finish_tol")):
                self.send(0.0, 0.0)
                self.done = True
                self.get_logger().info("FINISH: rute selesai")
                return
            dend = math.hypot(self.route.p[-1][0] - x, self.route.p[-1][1] - y)
            slow = min(1.0, max(0.35, dend / 0.10))        # melambat dalam 10 cm terakhir
            v, w = control(x, y, yaw, self.route.lookahead(self.g("lookahead")),
                           self.g("vmax") * slow, self.g("kw"), self.g("wmax"))
            self.send(v, w)

    rclpy.init()
    node = Follower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.send(0.0, 0.0)   # perintah berhenti terakhir
        except Exception:
            pass
        try:
            if node.leds is not None and not node.leds.latch:
                node.leds.all_off()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

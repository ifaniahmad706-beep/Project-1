#!/usr/bin/env python3
"""Generate track.sdf (Gazebo Harmonic) dari gambar rute.

Skala 1:10 -> angka 30 di gambar = 3.0 m. Jarak antar bola = 20 cm.
Kotak = balok, lingkaran = bola, garis = rute (hanya visual, robot tidak mendeteksinya).
Kamera eksternal dipasang di atas lapangan (topik: /overhead/image_raw).

Pakai:  python3 make_track_world.py  ->  track.sdf
"""
import json
import math

SIDE = "left"        # "left" atau "right" (right = cermin dari left)
UNIT = 0.1           # meter per satuan gambar (skala 1:10 -> 1 satuan = 10 cm)
FIELD = 30.0         # sisi lapangan (satuan gambar) -> 3 m
BALL_R = 0.03        # radius bola (m)  -- ASUMSI, sesuaikan
BLOCK_H = 0.10       # tinggi balok (m) -- ASUMSI, sesuaikan
DRAW_LINE = False    # robot tidak mendeteksi garis; rute hanya diekspor ke route.csv
ROBOT_HALF = 0.06   # setengah lebar robot (m) -- ASUMSI, ukur dari mesh
LINE_W = 0.02        # lebar garis (m)
CAM_RES = 1000      # resolusi kamera atas (piksel, persegi). Turunkan jika simulasi berat
CAM_H = 3.5          # tinggi kamera atas (m)

PX0, PY0, PX1, PY1 = 73, 88, 441, 457   # kotak lapangan kiri di gambar (piksel)
S = FIELD * UNIT / (PX1 - PX0)          # meter per piksel

RED, GREEN, BLUE, BLACK = (0.9, 0, 0), (0, 0.7, 0), (0, 0, 1), (0, 0, 0)

# Jalur (piksel), mulai dari START searah panah
PTS_PX = [
    (388, 402), (388, 370), (385, 337.5), (372, 297), (388.5, 261), (386, 228),
    (378, 205), (352, 182), (322, 175), (297, 173), (297 - 24.54, 173),
    (297 - 49.08, 173), (297 - 73.62, 173), (200, 177), (170, 190), (145, 210),
    (130.5, 232.5), (111.5, 272), (109, 309), (110, 345), (113, 375), (125, 394),
    (150, 400), (171, 400), (210, 408), (260, 420), (300, 426), (357, 428),
]

# Bola dibuat berpasangan di kiri-kanan rute, jarak antar pasangan TEPAT 20 cm.
# Aturan warna (asumsi): Hijau di sisi kanan arah jalan, Merah di sisi kiri (baris atas sesuai gambar).
# (mid_x, mid_y, arah dari bola Hijau ke bola Merah) -- piksel gambar, y ke bawah
GAP = 0.20                  # jarak antar bola di seberang rute (m)
STEP_TOP = GAP / S          # jarak antar pasangan di baris atas (piksel) = 20 cm
PAIRS = (
    [(385, 337.5, -22, -1), (372, 297, -1, 0), (388.5, 261, -21, -4)]          # sisi kanan, naik
    + [(297 - STEP_TOP * k, 173, 0, 1) for k in range(4)]                     # baris atas, ke barat
    + [(130.5, 232.5, 21, 5), (111.5, 272, 1, 0), (109, 309, 22, -4)]          # sisi kiri, turun
)


def pair_balls():
    out = []
    for mx_, my_, dx, dy in PAIRS:
        n = math.hypot(dx, dy)
        h = (GAP / 2) / S
        out.append((mx_ - dx / n * h, my_ - dy / n * h, GREEN))
        out.append((mx_ + dx / n * h, my_ + dy / n * h, RED))
    return out


# finish: 3 bola, di luar sisi kiri balok start (tepi kiri balok = 387 - 22/2 = 376 px)
BALLS_PX = pair_balls() + [(376 - BALL_R / S - 1, y, BLUE) for y in (418, 428, 439)]

# Balok (nama, piksel x, y, lebar px, dalam px, warna)
BLOCKS_PX = [
    ("balok_start", 387, 428, 22, 24, BLUE),
    ("balok_biru", 138, 380, 20, 9, BLUE),
    ("balok_hijau", 171, 416, 16, 8, GREEN),
]

START_PX = (388, 402)   # robot berdiri di depan balok start, hadap +Y


def mx(px):  # cermin untuk sisi kanan
    return px if SIDE == "left" else PX0 + PX1 - px


def w(px, py):
    return (mx(px) - PX0) * S - FIELD * UNIT / 2, (PY1 - py) * S - FIELD * UNIT / 2


def col(c):
    r, g, b = c
    return f"<ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"


def box(name, x, y, yaw, sx, sy, sz, c, z0=0.0, collide=True):
    cl = (f'<collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}'
          f'</size></box></geometry></collision>') if collide else ""
    return (f'<model name="{name}"><static>true</static>'
            f'<pose>{x:.4f} {y:.4f} {z0 + sz/2:.4f} 0 0 {yaw:.4f}</pose><link name="l">{cl}'
            f'<visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>'
            f'</geometry><material>{col(c)}</material></visual></link></model>')


def sphere(name, x, y, c):
    g = f"<geometry><sphere><radius>{BALL_R}</radius></sphere></geometry>"
    return (f'<model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {BALL_R:.4f} 0 0 0</pose>'
            f'<link name="l"><collision name="c">{g}</collision>'
            f'<visual name="v">{g}<material>{col(c)}</material></visual></link></model>')


def catmull(p0, p1, p2, p3, t):
    return tuple(0.5 * ((2 * b) + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t * t
                        + (-a + 3 * b - 3 * c + d) * t ** 3)
                 for a, b, c, d in zip(p0, p1, p2, p3))


def dense_open(pts, n=10):
    out = []
    for i in range(len(pts) - 1):
        p0, p1, p2, p3 = (pts[min(max(i + k, 0), len(pts) - 1)] for k in (-1, 0, 1, 2))
        out += [catmull(p0, p1, p2, p3, j / n) for j in range(n)]
    return out + [pts[-1]]


def main():
    parts = []
    for i, (px, py, c) in enumerate(BALLS_PX):
        x, y = w(px, py)
        parts.append(sphere(f"bola_{i}", x, y, c))
    for name, px, py, bw, bd, c in BLOCKS_PX:
        x, y = w(px, py)
        parts.append(box(name, x, y, 0, bw * S, bd * S, BLOCK_H, c))
    d = dense_open([w(*p) for p in PTS_PX])
    if DRAW_LINE:
        for i, (a, b) in enumerate(zip(d, d[1:])):
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            if L > 1e-6:
                parts.append(box(f"rute_{i}", (a[0] + b[0]) / 2, (a[1] + b[1]) / 2,
                                 math.atan2(b[1] - a[1], b[0] - a[0]), L * 1.05, LINE_W,
                                 0.001, BLACK, z0=0.0005, collide=False))

    # --- ekspor rute (waypoint) untuk kontroler robot ---
    with open("route.csv", "w") as f:
        f.write("x,y,yaw\n")
        for a, b in zip(d, d[1:] + [d[-1]]):
            yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if b != a else 0.0
            f.write(f"{a[0]:.4f},{a[1]:.4f},{yaw:.4f}\n")

    # --- ekspor posisi balok berwarna (untuk LED dan screenshot di kontroler) ---
    zone_of = {"balok_biru": "blue", "balok_hijau": "green"}
    zones = {zone_of[n]: [list(w(px, py))] for n, px, py, bw, bd, _ in BLOCKS_PX if n in zone_of}
    with open("zones.json", "w") as f:
        json.dump({"arena": [FIELD * UNIT, FIELD * UNIT], "zones": zones}, f, indent=1)

    # --- ekspor isi arena (untuk tampilan RViz) ---
    label_of = {"balok_start": "START / FINISH", "balok_biru": "BALOK BIRU", "balok_hijau": "BALOK HIJAU"}
    layout = {
        "arena": [FIELD * UNIT, FIELD * UNIT], "ball_r": BALL_R, "zones": zones,
        "start": list(w(*START_PX)),
        "balls": [{"x": w(px, py)[0], "y": w(px, py)[1], "color": list(c)} for px, py, c in BALLS_PX],
        "blocks": [{"name": n, "label": label_of.get(n, n), "x": w(px, py)[0], "y": w(px, py)[1],
                    "w": bw * S, "d": bd * S, "h": BLOCK_H, "color": list(c)}
                   for n, px, py, bw, bd, c in BLOCKS_PX],
    }
    with open("layout.json", "w") as f:
        json.dump(layout, f, indent=1)

    # --- cek jarak aman rute ke bola dan balok ---
    obs = [("ball", *w(px, py), BALL_R, 0, f"bola_{i}") for i, (px, py, _) in enumerate(BALLS_PX)]
    obs += [("box", *w(px, py), bw * S / 2, bd * S / 2, n) for n, px, py, bw, bd, _ in BLOCKS_PX]

    def clear(x, y, o):
        k, ox, oy, a1, b1, _ = o
        if k == "ball":
            return math.hypot(x - ox, y - oy) - a1
        return math.hypot(max(abs(x - ox) - a1, 0), max(abs(y - oy) - b1, 0))

    res = sorted((min(clear(x, y, o) for x, y in d), o[5]) for o in obs)
    print(f"jarak terdekat rute ke rintangan (butuh > setengah lebar robot = {ROBOT_HALF*100:.1f} cm):")
    for c, n in res[:5]:
        print(f"   {n}: {c*100:.1f} cm" + ("   <-- TERLALU DEKAT" if c < ROBOT_HALF else ""))

    sx, sy = w(*START_PX)
    side = FIELD * UNIT
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="track_world">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><specular>0.3 0.3 0.3 1</specular>
      <direction>-0.3 0.1 -0.9</direction></light>

    <model name="ground"><static>true</static><link name="l">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{side:.3f} {side:.3f}</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>{side:.3f} {side:.3f}</size></plane></geometry>
        <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>
    </link></model>

    <!-- Kamera eksternal dari atas: atas gambar = +Y, kanan gambar = +X -->
    <model name="overhead_camera"><static>true</static>
      <pose>0 0 {CAM_H} 0 1.5708 1.5708</pose>
      <link name="l"><sensor name="cam" type="camera">
        <always_on>true</always_on><update_rate>15</update_rate><topic>overhead/image_raw</topic>
        <camera><horizontal_fov>0.92</horizontal_fov>
          <image><width>{CAM_RES}</width><height>{CAM_RES}</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>10</far></clip></camera>
      </sensor></link></model>

    <!-- Start robot: x={sx:.3f} y={sy:.3f} yaw=1.5708 (hadap +Y, di depan balok start) -->
    {''.join(parts)}
  </world>
</sdf>
"""
    with open("track.sdf", "w") as f:
        f.write(sdf)
    print(f"track.sdf dibuat ({SIDE}). Start robot: x={sx:.3f} y={sy:.3f} yaw=1.5708")


if __name__ == "__main__":
    main()

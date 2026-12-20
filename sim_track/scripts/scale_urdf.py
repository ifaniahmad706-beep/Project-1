#!/usr/bin/env python3
"""Buat salinan URDF yang diskalakan seragam (file asli tidak diubah).

Pakai:
  python3 scale_urdf.py INPUT.urdf OUTPUT.urdf 0.1
  python3 scale_urdf.py INPUT.urdf OUTPUT.urdf 0.1 --marker 0.08 --bg 0.095
    --marker : sisi akhir marker ArUco (meter), link "aruco_link"
    --bg     : sisi akhir latar putih marker (meter), link "aruco_bg_link"
    --leds   : tambah 2 LED kecil (hijau di kiri, merah di kanan marker), mati secara default
    --leds-rear : LED dipasang di atas bodi hitam di BELAKANG marker (posisi dibaca dari mesh bodi)
    --led2 blue : LED kedua berwarna biru (default merah); LED pertama selalu hijau
    --led-x/--led-y/--led-z : atur posisi LED manual (meter, frame base_link); y = jarak ke tengah

Yang diskalakan dengan faktor k:
  - <origin xyz>, <pose> (3 angka pertama)       : k
  - mesh scale, cylinder/sphere radius, length, box size : k
  - <mass> : k^3,   <inertia> ixx..izz : k^5
  - plugin diff drive: wheel_separation, wheel_radius : k
"""
import sys
import xml.etree.ElementTree as ET


def fmt(v):
    return f"{v:.6g}"


def scale_nums(text, k, idx=None):
    vals = text.split()
    out = []
    for i, v in enumerate(vals):
        out.append(fmt(float(v) * k) if (idx is None or i in idx) else v)
    return " ".join(out)


def body_mesh(root):
    """Mesh bodi (visual pertama ber-mesh di base_link) dalam frame base_link setelah skala.
    -> (titik, segitiga) ; segitiga = [(A, B, C)] dengan A/B/C = (x, y, z). (None, None) jika gagal."""
    for link in root.iter("link"):
        if link.get("name") != "base_link":
            continue
        for vis in link.iter("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            path = mesh.get("filename", "").replace("file://", "")
            sc = [float(v) for v in mesh.get("scale", "1 1 1").split()]
            o = vis.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            try:
                verts, tris = [], []
                with open(path) as f:
                    for line in f:
                        if line.startswith("v "):
                            q = line.split()
                            verts.append((float(q[1]) * sc[0] + xyz[0], float(q[2]) * sc[1] + xyz[1],
                                          float(q[3]) * sc[2] + xyz[2]))
                        elif line.startswith("f "):
                            idx = []
                            for t in line.split()[1:]:
                                i = int(t.split("/")[0])
                                idx.append(len(verts) + i if i < 0 else i - 1)
                            for k in range(1, len(idx) - 1):          # kipas segitiga
                                tris.append((verts[idx[0]], verts[idx[k]], verts[idx[k + 1]]))
                return (verts, tris) if verts else (None, None)
            except (OSError, IndexError, ValueError):
                print(f"PERINGATAN: mesh bodi tidak bisa dibaca: {path}")
                return None, None
    return None, None


def make_top_z(tris):
    """Fungsi tinggi permukaan paling atas pada titik (x, y): sinar ke bawah terhadap segitiga mesh."""
    data = [(min(A[0], B[0], C[0]), max(A[0], B[0], C[0]), min(A[1], B[1], C[1]),
             max(A[1], B[1], C[1]), A, B, C) for A, B, C in tris]

    def top_z(x, y):
        best = None
        for x0, x1, y0, y1, A, B, C in data:
            if x < x0 or x > x1 or y < y0 or y > y1:
                continue
            d = (B[1] - C[1]) * (A[0] - C[0]) + (C[0] - B[0]) * (A[1] - C[1])
            if abs(d) < 1e-12:
                continue
            l1 = ((B[1] - C[1]) * (x - C[0]) + (C[0] - B[0]) * (y - C[1])) / d
            l2 = ((C[1] - A[1]) * (x - C[0]) + (A[0] - C[0]) * (y - C[1])) / d
            l3 = 1 - l1 - l2
            if l1 >= -1e-9 and l2 >= -1e-9 and l3 >= -1e-9:
                z = l1 * A[2] + l2 * B[2] + l3 * C[2]
                if best is None or z > best:
                    best = z
        return best

    return top_z


def add_leds(root, bg, rear=False, over=(None, None, None), second="red"):
    """Tambah 2 LED (bola kecil, visual saja), sebagai link terpisah.
    Default: di samping marker. rear=True: di atas bodi hitam di belakang marker."""
    ax, az = 0.0, 0.08
    for j in root.iter("joint"):
        if j.get("name") == "aruco_joint":
            o = j.find("origin")
            ax, az = float(o.get("xyz").split()[0]), float(o.get("xyz").split()[2])
    y = bg / 2 + 0.010
    lx, lz = ax, az + 0.002
    if rear:
        verts, tris = body_mesh(root)
        if verts:
            xs, ys = [v[0] for v in verts], [v[1] for v in verts]
            xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
            y = max(0.02, 0.25 * (ymax - ymin))
            limit = min(ax - bg / 2 - 0.012, xmax)       # harus di belakang pelat marker
            print(f"bodi: x {xmin*100:.1f}..{xmax*100:.1f} cm, y {ymin*100:.1f}..{ymax*100:.1f} cm, "
                  f"z maks {max(v[2] for v in verts)*100:.1f} cm")
            found = False
            if tris:
                top_z, r = make_top_z(tris), 0.008
                pts = [(dx, sy_ + dy) for sy_ in (+y, -y) for dx, dy in
                       ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r))]
                cx = xmin + 0.011                        # mulai dari ujung belakang, geser ke depan
                while cx <= limit and not found:
                    zs = [top_z(cx + dx, py) for dx, py in pts]
                    if all(z is not None for z in zs) and max(zs) - min(zs) < 0.002:
                        lx, lz, found = cx, sum(zs) / len(zs) + 0.009, True
                        print(f"permukaan bodi datar di x={cx*100:.1f} cm, tinggi {sum(zs)/len(zs)*100:.1f} cm")
                    cx += 0.002
            if not found:
                print("PERINGATAN: bagian datar tidak ketemu; pakai perkiraan dari titik mesh (atur --led-x/--led-z)")
                lx = max(min(xmin + 0.30 * (xmax - xmin), limit), xmin + 0.01)
                zs = [v[2] for v in verts if v[0] <= lx + 0.02]
                lz = (max(zs) if zs else max(v[2] for v in verts)) + 0.011
        else:
            print("PERINGATAN: mesh bodi tidak terbaca, LED dipasang di samping marker")
    if over[0] is not None:
        lx = over[0]
    if over[1] is not None:
        y = over[1]
    if over[2] is not None:
        lz = over[2]
    second_rgb = (0, 0, 0.3) if second == "blue" else (0.3, 0, 0)
    for name, sy, rgb in (("led_green", +y, (0, 0.25, 0)), (f"led_{second}", -y, second_rgb)):
        link = ET.SubElement(root, "link", name=f"{name}_link")
        ine = ET.SubElement(link, "inertial")
        ET.SubElement(ine, "origin", xyz="0 0 0")
        ET.SubElement(ine, "mass", value="1e-05")
        ET.SubElement(ine, "inertia", ixx="1e-09", ixy="0", ixz="0", iyy="1e-09", iyz="0", izz="1e-09")
        vis = ET.SubElement(link, "visual")
        ET.SubElement(vis, "origin", xyz="0 0 0")
        ET.SubElement(ET.SubElement(vis, "geometry"), "sphere", radius="0.01")
        mat = ET.SubElement(vis, "material", name=f"{name}_mat")
        ET.SubElement(mat, "color", rgba=f"{rgb[0]} {rgb[1]} {rgb[2]} 1")
        joint = ET.SubElement(root, "joint", name=f"{name}_joint", type="fixed")
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=f"{name}_link")
        ET.SubElement(joint, "origin", xyz=f"{lx:.5g} {sy:.5g} {lz:.5g}", rpy="0 0 0")
        gz = ET.SubElement(root, "gazebo", reference=f"{name}_joint")
        ET.SubElement(gz, "preserveFixedJoint").text = "true"
        print(f"{name}: dipasang di x={lx*100:.1f} y={sy*100:+.1f} z={lz*100:.1f} cm (frame base_link)")


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Skala URDF seragam")
    ap.add_argument("src"); ap.add_argument("dst"); ap.add_argument("k", type=float)
    ap.add_argument("--marker", type=float, default=None)
    ap.add_argument("--bg", type=float, default=None)
    ap.add_argument("--leds", action="store_true")
    ap.add_argument("--leds-rear", action="store_true")
    ap.add_argument("--led2", choices=["red", "blue"], default="red")
    ap.add_argument("--led-x", type=float, default=None)
    ap.add_argument("--led-y", type=float, default=None)
    ap.add_argument("--led-z", type=float, default=None)
    args = ap.parse_args()
    src, dst, k = args.src, args.dst, args.k
    tree = ET.parse(src)
    root = tree.getroot()

    # radius roda sebenarnya = radius cylinder collision pada link ber-nama "wheel"
    wheel_r = None
    for link in root.iter("link"):
        if "wheel" in link.get("name", ""):
            cyl = link.find("collision/geometry/cylinder")
            if cyl is not None and cyl.get("radius"):
                wheel_r = float(cyl.get("radius"))
                break

    for el in root.iter():
        tag = el.tag
        if tag == "wheel_radius" and el.text and wheel_r is not None:
            if abs(float(el.text) - wheel_r) > 1e-9:
                print(f"PERINGATAN: wheel_radius plugin {el.text} != radius roda {wheel_r}; "
                      f"dipakai {wheel_r}")
            el.text = fmt(wheel_r * k)
            print(f"{tag}: -> {el.text} m")
        elif tag == "origin" and el.get("xyz"):
            el.set("xyz", scale_nums(el.get("xyz"), k))
        elif tag == "pose" and el.text and el.text.strip():
            el.text = scale_nums(el.text, k, idx={0, 1, 2})
        elif tag == "mesh":
            el.set("scale", scale_nums(el.get("scale", "1 1 1"), k))
        elif tag == "cylinder":
            for a in ("radius", "length"):
                if el.get(a):
                    el.set(a, fmt(float(el.get(a)) * k))
        elif tag == "sphere" and el.get("radius"):
            el.set("radius", fmt(float(el.get("radius")) * k))
        elif tag == "box" and el.get("size"):
            el.set("size", scale_nums(el.get("size"), k))
        elif tag == "mass" and el.get("value"):
            el.set("value", fmt(float(el.get("value")) * k ** 3))
        elif tag == "inertia":
            for a in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                if el.get(a):
                    el.set(a, fmt(float(el.get(a)) * k ** 5))
        elif tag in ("wheel_separation", "wheel_radius") and el.text:
            el.text = fmt(float(el.text) * k)
            print(f"{tag}: -> {el.text} m")

    # ukuran marker/latar diatur langsung (meter, setelah skala); tebal tidak diubah
    for name, size in (("aruco_link", args.marker), ("aruco_bg_link", args.bg)):
        if size is None:
            continue
        for link in root.iter("link"):
            if link.get("name") == name:
                for box in link.iter("box"):
                    z = box.get("size").split()[2]
                    box.set("size", f"{size:.6g} {size:.6g} {z}")
                print(f"{name}: sisi -> {size*100:.1f} cm")

    if args.leds or args.leds_rear:
        add_leds(root, args.bg if args.bg else 0.095, args.leds_rear,
                 (args.led_x, args.led_y, args.led_z), args.led2)

    tree.write(dst, encoding="utf-8", xml_declaration=True)
    print(f"selesai: {dst} (k={k})")


if __name__ == "__main__":
    main()

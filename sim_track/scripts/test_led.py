#!/usr/bin/env python3
"""Uji menyalakan LED robot di Gazebo (simulasi harus sedang berjalan, robot sudah di-spawn).

Pakai:  python3 test_led.py
Skrip mencoba beberapa cara menyebut visual LED. Perhatikan jendela Gazebo, lalu jawab y/n.
Hasilnya menentukan cara yang dipakai kontroler.
"""
import subprocess
import sys

WORLD = "track_world"
MODEL = "robot"          # nama saat spawn (-name robot)
ON = {"green": (0.0, 1.0, 0.0), "red": (1.0, 0.0, 0.0)}
OFF = {"green": (0.0, 0.25, 0.0), "red": (0.3, 0.0, 0.0)}


def sh(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    return (r.stdout + r.stderr).strip()


def color_block(rgb, emissive):
    r, g, b = rgb
    c = f"{{r: {r} g: {g} b: {b} a: 1}}"
    e = f" emissive {c}" if emissive else ""
    return f"material {{ ambient {c} diffuse {c}{e} }}"


def call(req):
    return sh(["gz", "service", "-s", f"/world/{WORLD}/visual_config",
               "--reqtype", "gz.msgs.Visual", "--reptype", "gz.msgs.Boolean",
               "--timeout", "1500", "--req", req])


def variants(led):
    vis, link = f"led_{led}_link_visual", f"led_{led}_link"
    return [
        ("A  nama visual saja", f'name: "{vis}"'),
        ("B  nama lengkap (model::link::visual)", f'name: "{MODEL}::{link}::{vis}"'),
        ("C  nama + parent_name (model::link)", f'name: "{vis}" parent_name: "{MODEL}::{link}"'),
        ("D  nama + parent_name (link saja)", f'name: "{vis}" parent_name: "{link}"'),
    ]


def main():
    svc = sh(["gz", "service", "-l"])
    ada = [l for l in svc.splitlines() if "visual_config" in l]
    print("Service visual_config:", ada if ada else "TIDAK DITEMUKAN")
    if not ada:
        print("-> Gazebo-mu tidak punya service ini. Kabari saya, kita pakai cara lain.")
        sys.exit(1)
    cek = [l for l in svc.splitlines() if f"{MODEL}" in l and "led" in l]
    print("Catatan: pastikan di Entity Tree ada robot > led_green_link dan led_red_link.\n")

    led = (sys.argv[1] if len(sys.argv) > 1 else "green")
    ok_variants = []
    for label, ident in variants(led):
        print(f"--- Varian {label}")
        print("   respons NYALA :", call(f"{ident} {color_block(ON[led], True)}") or "(kosong)")
        ans = input(f"   Apakah LED {led} di robot MENYALA terang? (y/n): ").strip().lower()
        print("   respons MATI  :", call(f"{ident} {color_block(OFF[led], False)}") or "(kosong)")
        if ans == "y":
            ok_variants.append(label.split()[0])
            break
    print()
    if ok_variants:
        print(f"BERHASIL dengan varian {ok_variants[0]}. Kirim huruf itu ke saya.")
    else:
        print("Tidak ada varian yang menyalakan LED. Kirim keluaran di atas, dan lihat juga")
        print("terminal tempat `gz sim` berjalan: biasanya ada pesan error tentang visual.")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Coba warna LED langsung di Gazebo (simulasi jalan, robot berLED sudah di-spawn).

Contoh:
  python3 led_color.py blue 0 0.2 1       # LED biru menyala dengan warna R=0 G=0.2 B=1
  python3 led_color.py blue 0 0 1         # biru murni
  python3 led_color.py blue off           # matikan
  python3 led_color.py green 0 1 0
"""
import subprocess
import sys

WORLD = "track_world"
OFF_DIM = {"green": (0.0, 0.25, 0.0), "blue": (0.0, 0.0, 0.3)}


def req(led, rgb, on):
    c = "{r: %s g: %s b: %s a: 1}" % rgb
    em = c if on else "{r: 0 g: 0 b: 0 a: 1}"
    spec = " specular {r: 0 g: 0 b: 0 a: 1}" if led == "blue" else ""
    return (f'name: "led_{led}_link_visual" parent_name: "led_{led}_link" '
            f"material {{ ambient {c} diffuse {c}{spec} emissive {em} }}")


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in OFF_DIM:
        sys.exit(__doc__)
    led = sys.argv[1]
    if sys.argv[2] == "off":
        r = req(led, OFF_DIM[led], False)
    else:
        rgb = tuple(float(v) for v in sys.argv[2:5])
        r = req(led, rgb, True)
    out = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/visual_config",
                          "--reqtype", "gz.msgs.Visual", "--reptype", "gz.msgs.Boolean",
                          "--timeout", "1500", "--req", r], capture_output=True, text=True)
    print((out.stdout + out.stderr).strip() or "(kosong)")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Ambil satu gambar dari kamera atas, simpan, dan periksa apakah marker ArUco terlihat.

Pakai (simulasi + bridge sedang jalan):
  source /opt/ros/jazzy/setup.bash
  python3 debug_overhead.py
Hasil:
  /tmp/overhead.png        gambar penuh
  /tmp/overhead_crop.png   potongan di sekitar posisi start robot, diperbesar 4x
"""
import math
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HFOV, CAM_H, MARKER_Z = 0.92, 3.5, 0.131
START_X, START_Y = 1.068, -1.052          # posisi spawn robot (m)


class Grab(Node):
    def __init__(self):
        super().__init__("debug_overhead")
        self.create_subscription(Image, "/overhead/image_raw", self.cb, qos_profile_sensor_data)
        self.done = False

    def cb(self, m):
        if self.done:
            return
        self.done = True
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else img
        cv2.imwrite("/tmp/overhead.png", bgr)
        W, H = m.width, m.height
        mpp = 2 * (CAM_H - MARKER_Z) * math.tan(HFOV / 2) / W
        print(f"gambar {W}x{H}, encoding={m.encoding}, {mpp*1000:.2f} mm/piksel")

        px = int(W / 2 + START_X / mpp)
        py = int(H / 2 - START_Y / mpp)
        r = 100
        crop = bgr[max(py - r, 0):py + r, max(px - r, 0):px + r]
        cv2.imwrite("/tmp/overhead_crop.png",
                    cv2.resize(crop, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
        print(f"potongan sekitar piksel ({px},{py}) disimpan ke /tmp/overhead_crop.png")

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        for name in ("DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_5X5_50", "DICT_6X6_50"):
            d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
            if hasattr(cv2.aruco, "ArucoDetector"):
                corners, ids, rej = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
            else:
                corners, ids, rej = cv2.aruco.detectMarkers(gray, d)
            found = [] if ids is None else ids.flatten().tolist()
            sizes = [round(float(np.linalg.norm(c[0][0] - c[0][1])), 1) for c in corners]
            print(f"{name}: id terdeteksi={found} sisi(px)={sizes} kandidat ditolak={len(rej)}")

        # variasi: gambar dicerminkan / diperbesar (marker tercermin tidak dikenali OpenCV)
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        det = (cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers
               if hasattr(cv2.aruco, "ArucoDetector") else (lambda g: cv2.aruco.detectMarkers(g, d)))
        print("--- uji variasi (DICT_4X4_50) ---")
        variants = {
            "cermin kiri-kanan": cv2.flip(gray, 1),
            "cermin atas-bawah": cv2.flip(gray, 0),
            "cermin keduanya": cv2.flip(gray, -1),
            "diperbesar 2x": cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC),
            "dibalik hitam-putih": 255 - gray,
        }
        for label, g in variants.items():
            _, ids, _ = det(g)[:3]
            print(f"{label}: id terdeteksi={[] if ids is None else ids.flatten().tolist()}")


def main():
    rclpy.init()
    n = Grab()
    for _ in range(300):
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.done:
            break
    if not n.done:
        print("Tidak ada gambar masuk dari /overhead/image_raw (cek bridge)")
        sys.exit(1)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

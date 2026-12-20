#!/usr/bin/env python3
"""Isi arena untuk RViz: lantai, bola, balok, zona LED, dan jalur rute (statis).

Dibaca dari layout.json dan route.csv (dibuat oleh make_track_world.py).
Frame "map" = frame dunia Gazebo (x ke kanan, y ke depan).

Dijalankan oleh viz.launch.py, atau manual:
  python3 rviz_scene.py --ros-args -p layout_json:=~/sim_track/worlds/layout.json \
      -p route_csv:=~/sim_track/worlds/route.csv
"""
import csv
import json
import os


def scene_specs(layout, zone_radius=0.20):
    """Daftar spesifikasi marker (dict), tanpa bergantung pada ROS agar mudah diuji."""
    ax, ay = layout["arena"]
    r = layout["ball_r"]
    out = [dict(ns="lantai", id=0, type="CUBE", x=0.0, y=0.0, z=-0.004, sx=ax, sy=ay, sz=0.008,
                rgba=(0.93, 0.93, 0.93, 1.0))]
    for k, b in enumerate(layout["balls"]):
        out.append(dict(ns="bola", id=k, type="SPHERE", x=b["x"], y=b["y"], z=r,
                        sx=2 * r, sy=2 * r, sz=2 * r, rgba=(*b["color"], 1.0)))
    for k, b in enumerate(layout["blocks"]):
        out.append(dict(ns="balok", id=k, type="CUBE", x=b["x"], y=b["y"], z=b["h"] / 2,
                        sx=b["w"], sy=b["d"], sz=b["h"], rgba=(*b["color"], 1.0)))
        if b.get("name") == "balok_start":        # tanpa tulisan START / FINISH
            continue
        out.append(dict(ns="label", id=k, type="TEXT", x=b["x"], y=b["y"], z=b["h"] + 0.07,
                        sx=0.0, sy=0.0, sz=0.07, rgba=(0.0, 0.0, 0.0, 1.0), text=b["label"]))
    zone_rgba = {"blue": (0.0, 0.0, 1.0, 0.18), "green": (0.0, 0.7, 0.0, 0.18)}
    k = 0
    for name, pts in layout.get("zones", {}).items():
        for x, y in pts:
            out.append(dict(ns="zona_led", id=k, type="CYLINDER", x=x, y=y, z=0.001,
                            sx=2 * zone_radius, sy=2 * zone_radius, sz=0.002,
                            rgba=zone_rgba.get(name, (0.5, 0.5, 0.5, 0.18))))
            k += 1
    return out


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import StaticTransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    types = {"CUBE": Marker.CUBE, "SPHERE": Marker.SPHERE, "CYLINDER": Marker.CYLINDER,
             "TEXT": Marker.TEXT_VIEW_FACING}

    class Scene(Node):
        def __init__(self):
            super().__init__("rviz_scene")
            self.declare_parameter("layout_json", "~/sim_track/worlds/layout.json")
            self.declare_parameter("route_csv", "~/sim_track/worlds/route.csv")
            self.declare_parameter("zone_radius", 0.20)
            g = lambda n: self.get_parameter(n).value
            with open(os.path.expanduser(g("layout_json"))) as f:
                layout = json.load(f)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.mpub = self.create_publisher(MarkerArray, "/arena_markers", qos)
            self.ppub = self.create_publisher(Path, "/route_path", qos)

            self.markers = MarkerArray()
            for sp in scene_specs(layout, g("zone_radius")):
                m = Marker()
                m.header.frame_id = "map"
                m.ns, m.id, m.type, m.action = sp["ns"], sp["id"], types[sp["type"]], Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = sp["x"], sp["y"], sp["z"]
                m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = float(sp["sx"]), float(sp["sy"]), float(sp["sz"])
                m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in sp["rgba"])
                m.text = sp.get("text", "")
                self.markers.markers.append(m)

            self.path = Path()
            self.path.header.frame_id = "map"
            with open(os.path.expanduser(g("route_csv"))) as f:
                for row in csv.DictReader(f):
                    ps = PoseStamped()
                    ps.header.frame_id = "map"
                    ps.pose.position.x, ps.pose.position.y = float(row["x"]), float(row["y"])
                    ps.pose.orientation.w = 1.0
                    self.path.poses.append(ps)

            # frame "map" harus ada sejak awal, walau kontroler belum jalan
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = "map", "arena_origin"
            t.transform.rotation.w = 1.0
            self.static_tf = StaticTransformBroadcaster(self)
            self.static_tf.sendTransform(t)

            self.publish()
            self.create_timer(2.0, self.publish)       # kirim ulang untuk RViz yang dibuka belakangan
            self.get_logger().info(f"Arena: {len(self.markers.markers)} marker, rute {len(self.path.poses)} titik")

        def publish(self):
            self.mpub.publish(self.markers)
            self.ppub.publish(self.path)

    rclpy.init()
    node = Scene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

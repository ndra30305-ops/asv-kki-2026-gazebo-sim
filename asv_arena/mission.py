"""Node misi ASV: ikuti jalur, berhenti & foto di kotak hijau/biru, lalu docking."""
import math, os, struct, time, zlib
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from . import track as T
from .planner import PurePursuit


def write_png(path, arr):
    h, w, _ = arr.shape
    raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def color_ratio(img, kind):
    r, g, b = [img[..., i].astype(int) for i in range(3)]
    m = (g > 140) & (r < 110) & (b < 110) if kind == "surface" else (b > 170) & (r < 90) & (g < 130)
    return float(m.mean())


class Mission(Node):
    def __init__(self):
        super().__init__("asv_mission")
        self.declare_parameter("speed", 0.8)
        self.declare_parameter("lane", "left")
        self.declare_parameter("lookahead", 1.5)
        self.declare_parameter("photo_dir", os.path.expanduser("~/asv_photos"))
        self.v_max = self.get_parameter("speed").value
        self.photo_dir = self.get_parameter("photo_dir").value
        os.makedirs(self.photo_dir, exist_ok=True)

        self.mx = -1.0 if self.get_parameter("lane").value == "right" else 1.0
        path = T.smooth_path() * np.array([self.mx, 1.0])
        self.dock_target = (self.mx * T.DOCK_TARGET[0], T.DOCK_TARGET[1])
        self.pp = PurePursuit(path, self.get_parameter("lookahead").value, self.v_max)
        self.pose = None
        self.images = {}
        self.zones = [(n, (self.mx * c[0], c[1]), tp) for n, c, tp in T.PHOTO_ZONES]       # urut sesuai jalur
        self.state, self.t_state, self.t0 = "WAIT", 0.0, None
        self.results = {}

        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # ---- visualisasi RViz (frame "world") ----
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_plan = self.create_publisher(Path, "/planned_path", latched)
        self.pub_static = self.create_publisher(MarkerArray, "/arena_markers", latched)
        self.pub_trail = self.create_publisher(Path, "/traveled_path", 1)
        self.pub_boat = self.create_publisher(Marker, "/asv_marker", 1)
        self.trail = Path(); self.trail.header.frame_id = "world"
        self.publish_static()
        self.create_timer(0.2, self.publish_trail)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        for _, _, topic in T.PHOTO_ZONES:
            self.create_subscription(Image, topic, lambda m, t=topic: self.images.__setitem__(t, m), 1)
        self.create_timer(0.05, self.loop)
        self.get_logger().info("Mission siap, menunggu /odom ...")

    def _marker(self, mid, ns, kind, xyz, size, rgb, a=1.0):
        k = Marker()
        k.header.frame_id, k.ns, k.id, k.type = "world", ns, mid, kind
        k.pose.position.x, k.pose.position.y, k.pose.position.z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        k.pose.orientation.w = 1.0
        k.scale.x, k.scale.y, k.scale.z = [float(s) for s in size]
        k.color.r, k.color.g, k.color.b, k.color.a = rgb[0], rgb[1], rgb[2], a
        return k

    def publish_static(self):
        mx, arr, i = self.mx, MarkerArray(), 0
        P = lambda p, z=0.0: (mx * p[0], p[1], z)
        for p in T.GREEN_BUOYS:
            arr.markers.append(self._marker(i, "green_buoy", Marker.SPHERE, P(p), (0.3,) * 3, (0.1, 0.85, 0.2))); i += 1
        for p in T.RED_BUOYS:
            arr.markers.append(self._marker(i, "red_buoy", Marker.SPHERE, P(p), (0.3,) * 3, (1.0, 0.1, 0.1))); i += 1
        for p in T.DOCK_BALLS:
            arr.markers.append(self._marker(i, "dock_ball", Marker.SPHERE, P(p), (0.3,) * 3, (0.05, 0.25, 1.0))); i += 1
        arr.markers.append(self._marker(i, "dock", Marker.CUBE, P(T.DOCK_BOX), (*T.DOCK_SIZE, 0.2), (0.6, 0.6, 0.6))); i += 1
        arr.markers.append(self._marker(i, "surface_box", Marker.CUBE, P(T.SURFACE_BOX), (*T.BOX_SIZE, 0.05), (0.1, 0.85, 0.2), 0.8)); i += 1
        arr.markers.append(self._marker(i, "underwater_box", Marker.CUBE, P(T.UNDERWATER_BOX), (*T.BOX_SIZE, 0.05), (0.05, 0.25, 1.0), 0.8))
        self.pub_static.publish(arr)
        plan = Path(); plan.header.frame_id = "world"
        for x, y in self.pp.path[::5]:
            ps = PoseStamped(); ps.header.frame_id = "world"
            ps.pose.position.x, ps.pose.position.y, ps.pose.orientation.w = float(x), float(y), 1.0
            plan.poses.append(ps)
        self.pub_plan.publish(plan)

    def publish_trail(self):
        self.trail.header.stamp = self.get_clock().now().to_msg()
        self.pub_trail.publish(self.trail)

    def on_odom(self, m):
        ps = PoseStamped(); ps.header.frame_id = "world"; ps.pose = m.pose.pose
        if (not self.trail.poses or
                math.hypot(ps.pose.position.x - self.trail.poses[-1].pose.position.x,
                           ps.pose.position.y - self.trail.poses[-1].pose.position.y) > 0.2):
            self.trail.poses.append(ps)
        b = self._marker(0, "asv", Marker.CUBE, (0, 0, 0.1), (0.9, 0.5, 0.2), (1.0, 0.5, 0.0))
        b.pose = m.pose.pose
        self.pub_boat.publish(b)
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, w):
        t = Twist(); t.linear.x, t.angular.z = float(v), float(w); self.pub.publish(t)

    def capture(self, name, topic):
        msg = self.images.get(topic)
        if msg is None or msg.encoding not in ("rgb8", "RGB8"):
            self.get_logger().warn(f"[{name}] belum ada gambar rgb8"); return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        path = os.path.join(self.photo_dir, f"{name}_{int(time.time())}.png")
        write_png(path, img)
        ratio = color_ratio(img, name)
        self.results[name] = ratio
        self.get_logger().info(f"FOTO {name}: {path}  | piksel target={ratio*100:.1f}% "
                               f"({'OK' if ratio > 0.01 else 'KOTAK TIDAK TERLIHAT'})")

    def loop(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        t = self.now()
        if self.state == "WAIT":
            self.state, self.t0 = "RUN", t
            self.get_logger().info("START")
        if self.state == "RUN":
            if self.zones:
                name, c, topic = self.zones[0]
                if math.hypot(c[0] - x, c[1] - y) < 0.35:
                    self.state, self.t_state = "PHOTO", t
                    self.send(0, 0); return
            d_dock = math.hypot(self.dock_target[0] - x, self.dock_target[1] - y)
            scale = 1.0 if d_dock > 3.0 else max(0.35, d_dock / 3.0)
            if d_dock < 0.25 or self.pp.progress() > 0.995:
                self.state = "DONE"; self.send(0, 0)
                self.get_logger().info(f"SELESAI. Waktu tempuh NT = {t - self.t0:.1f} s, foto = {self.results}")
                return
            v, w = self.pp.step(x, y, yaw, scale)
            self.send(v, w)
        elif self.state == "PHOTO":
            self.send(0, 0)
            if t - self.t_state > 1.5:
                name, _, topic = self.zones.pop(0)
                self.capture(name, topic)
                self.state = "RUN"
        elif self.state == "DONE":
            self.send(0, 0)


def main():
    rclpy.init()
    rclpy.spin(Mission())


if __name__ == "__main__":
    main()

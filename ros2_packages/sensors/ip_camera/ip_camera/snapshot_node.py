#!/usr/bin/env python3
"""No ROS 2 que tira fotos periodicas de uma camera Axis pela API HTTP
(axis-cgi/jpg/image.cgi) e publica o JPEG direto como
sensor_msgs/CompressedImage, sem decodificar nem recomprimir.

Pensado para gravar bags: 1 foto/s em 1080p fica em ~160 KB/s, contra
~187 MB/s do stream RTSP decodificado a 30 Hz.
"""
import os
import math
import urllib.error
import urllib.parse
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage


def axis_password():
    """Senha da camera Axis: $AXIS_PASS > arquivo ($AXIS_PASS_FILE ou ~/ros2_ws/.axis_pass) > padrao."""
    if os.environ.get("AXIS_PASS"):
        return os.environ["AXIS_PASS"]
    path = os.environ.get("AXIS_PASS_FILE", os.path.expanduser("~/ros2_ws/.axis_pass"))
    try:
        with open(path) as f:
            pw = f.read().strip()
        if pw:
            return pw
    except OSError:
        pass
    return "scoutmini"


class AxisSnapshot(Node):
    def __init__(self):
        super().__init__("axis_snapshot")

        self.declare_parameter("host", "192.168.2.188")
        self.declare_parameter("user", "root")
        # Senha: $AXIS_PASS ou arquivo ~/ros2_ws/.axis_pass (= local_mount/.axis_pass no host).
        self.declare_parameter("password", axis_password())
        self.declare_parameter("period", 1.0)          # segundos entre fotos
        self.declare_parameter("resolution", "1920x1080")
        # 0-100 (maior = mais compressao/menor arquivo); -1 = padrao da camera
        self.declare_parameter("compression", -1)
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("topic", "image_raw/compressed")
        self.declare_parameter("timeout", 2.0)
        # CameraInfo aproximado (pinhole, sem distorcao) publicado junto de cada foto,
        # para projetar a imagem no 3D (Lichtblick/RViz). "" = nao publica.
        # hfov_deg: campo de visao horizontal; AXIS M5075 = 71 graus no zoom minimo.
        self.declare_parameter("camera_info_topic", "")
        self.declare_parameter("hfov_deg", 71.0)

        host = self.get_parameter("host").value
        user = self.get_parameter("user").value
        password = self.get_parameter("password").value
        period = float(self.get_parameter("period").value)
        resolution = self.get_parameter("resolution").value
        compression = int(self.get_parameter("compression").value)
        self.frame_id = self.get_parameter("frame_id").value
        topic = self.get_parameter("topic").value
        self.timeout = float(self.get_parameter("timeout").value)

        if not password:
            self.get_logger().warn("Senha vazia (preencha ~/ros2_ws/.axis_pass); a camera deve recusar.")

        query = {"resolution": resolution}
        if compression >= 0:
            query["compression"] = str(compression)
        self.url = (f"http://{host}/axis-cgi/jpg/image.cgi?"
                    + urllib.parse.urlencode(query))

        # A Axis usa autenticacao Digest (aceita Basic em alguns firmwares).
        mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        mgr.add_password(None, f"http://{host}/", user, password)
        self.opener = urllib.request.build_opener(
            urllib.request.HTTPDigestAuthHandler(mgr),
            urllib.request.HTTPBasicAuthHandler(mgr))

        self.pub = self.create_publisher(CompressedImage, topic, 10)
        self.info = None
        info_topic = self.get_parameter("camera_info_topic").value
        if info_topic:
            w, h = (int(v) for v in resolution.lower().split("x"))
            f = (w / 2.0) / math.tan(math.radians(float(self.get_parameter("hfov_deg").value)) / 2.0)
            cx, cy = w / 2.0, h / 2.0
            self.info = CameraInfo(width=w, height=h, distortion_model="plumb_bob",
                                   d=[0.0] * 5,
                                   k=[f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0],
                                   r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                                   p=[f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
            self.info_pub = self.create_publisher(CameraInfo, info_topic, 10)
        self.failures = 0
        self.get_logger().info(
            f"Snapshot de {self.url} a cada {period:.2f}s -> {self.pub.topic_name}")
        self.timer = self.create_timer(period, self._tick)
        self._tick()

    def _tick(self):
        # Carimbo = instante do pedido: a camera captura o quadro ao receber.
        stamp = self.get_clock().now().to_msg()
        try:
            with self.opener.open(self.url, timeout=self.timeout) as resp:
                data = resp.read()
        except (urllib.error.URLError, OSError) as e:
            self.failures += 1
            self.get_logger().warn(f"Falha ao pegar foto ({self.failures}x): {e}",
                                   throttle_duration_sec=10.0)
            return

        if not data.startswith(b"\xff\xd8"):
            self.get_logger().warn("Resposta nao e JPEG; ignorando.",
                                   throttle_duration_sec=10.0)
            return

        if self.failures:
            self.get_logger().info(f"Camera voltou apos {self.failures} falha(s).")
            self.failures = 0

        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = "jpeg"
        msg.data = data
        self.pub.publish(msg)
        if self.info is not None:
            self.info.header = msg.header
            self.info_pub.publish(self.info)


def main():
    rclpy.init()
    node = AxisSnapshot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C costuma chegar duas vezes (terminal + launch); ignora o segundo.
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

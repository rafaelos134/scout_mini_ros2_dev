#!/usr/bin/env python3
"""No ROS 2 que le um stream RTSP (ex.: camera Axis) via OpenCV/FFMPEG
e publica como sensor_msgs/Image. Reconecta sozinho se o stream cair."""
import os
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class RtspCamera(Node):
    def __init__(self):
        super().__init__("rtsp_camera")

        # Parametros
        self.declare_parameter("rtsp_url", "")
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("topic", "image_raw")
        self.declare_parameter("reconnect_delay", 2.0)
        # RTSP sobre TCP e mais confiavel que UDP (menos perda/corrupcao)
        self.declare_parameter("rtsp_transport", "tcp")

        self.rtsp_url = self.get_parameter("rtsp_url").value
        self.frame_id = self.get_parameter("frame_id").value
        topic = self.get_parameter("topic").value
        self.reconnect_delay = self.get_parameter("reconnect_delay").value
        transport = self.get_parameter("rtsp_transport").value

        if not self.rtsp_url:
            self.get_logger().error("Parametro 'rtsp_url' vazio. Ex.: "
                                     "rtsp://user:senha@192.168.2.188/axis-media/media.amp")
            raise SystemExit(1)

        # Opcoes do FFMPEG para o OpenCV (transporte e timeout de 5s)
        os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
            f"rtsp_transport;{transport}|stimeout;5000000"
        )

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, topic, 10)
        self.cap = None
        self._open()

        # Puxa quadros o mais rapido possivel; o proprio stream dita a taxa
        self.timer = self.create_timer(0.005, self._tick)

    def _open(self):
        safe = self.rtsp_url
        if "@" in safe:  # nao vaza a senha no log
            safe = "rtsp://***@" + safe.split("@", 1)[1]
        self.get_logger().info(f"Conectando em {safe}")
        self.cap = cv2.VideoCapture(self.rtsp_url, cv2.CAP_FFMPEG)
        if self.cap.isOpened():
            self.get_logger().info("Stream aberto.")
        else:
            self.get_logger().warn("Falha ao abrir; vou tentar reconectar.")

    def _tick(self):
        if self.cap is None or not self.cap.isOpened():
            time.sleep(self.reconnect_delay)
            self._open()
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warn("Quadro perdido; reconectando.")
            self.cap.release()
            self.cap = None
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = RtspCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

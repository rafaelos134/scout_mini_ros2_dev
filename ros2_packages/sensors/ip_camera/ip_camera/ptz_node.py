#!/usr/bin/env python3
"""No ROS 2 de PTZ para camera Axis (API VAPIX /axis-cgi/com/ptz.cgi).

- Ao iniciar, leva a camera para pan/tilt/zoom dos parametros (tenta de novo ate a camera responder).
- Mudanca em tempo de execucao:  ros2 param set /axis_ptz tilt -20.0
- Publica a posicao REAL em /axis/ptz (sensor_msgs/JointState):
  name=[pan, tilt, zoom]; pan e tilt em radianos, zoom na escala da camera (1..9999).
- Publica a TF dinamica axis_mount -> axis_camera_link (yaw = pan, pitch = -tilt),
  so quando a camera responde. Pan 0 = frente do robo; tilt negativo = para baixo.
  Sem comunicacao nao publica nada (a TF fica velha e quem consultar recebe erro).
"""
import math
import urllib.error
import urllib.parse
import urllib.request

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from ip_camera.snapshot_node import axis_password

# limites aceitos nos parametros; pan e tilt sao ainda cortados para o limite mecanico
LIMITS = {"pan": (-180.0, 180.0), "tilt": (-90.0, 0.0), "zoom": (1.0, 9999.0)}
PAN_MECH = 179.0


class AxisPtz(Node):
    def __init__(self):
        super().__init__("axis_ptz")
        host = self.declare_parameter("host", "192.168.2.188").value
        user = self.declare_parameter("user", "root").value
        password = self.declare_parameter("password", axis_password()).value
        self.target = {
            "pan": float(self.declare_parameter("pan", 180.0).value),
            "tilt": float(self.declare_parameter("tilt", -15.0).value),
            "zoom": float(self.declare_parameter("zoom", 1.0).value),
        }
        rate = float(self.declare_parameter("rate", 5.0).value)
        self.parent_frame = self.declare_parameter("parent_frame", "axis_mount").value
        self.camera_frame = self.declare_parameter("camera_frame", "axis_camera_link").value
        self.url = f"http://{host}/axis-cgi/com/ptz.cgi"
        passwords = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        passwords.add_password(None, f"http://{host}/", user, password)
        self.http = urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(passwords))
        self.pending = True
        self.add_on_set_parameters_callback(self.on_params)
        self.pub = self.create_publisher(JointState, "/axis/ptz", 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(1.0 / rate, self.tick)

    def on_params(self, params):
        new = {}
        for p in params:
            if p.name not in LIMITS:
                continue
            low, high = LIMITS[p.name]
            if not isinstance(p.value, (int, float)) or not low <= p.value <= high:
                return SetParametersResult(successful=False, reason=f"{p.name} fora de [{low}, {high}]")
            new[p.name] = float(p.value)
        if new:
            self.target.update(new)
            self.pending = True
        return SetParametersResult(successful=True)

    def request(self, **query):
        url = self.url + "?" + urllib.parse.urlencode({"camera": 1, **query})
        with self.http.open(url, timeout=0.5) as resp:
            return resp.read().decode(errors="replace")

    def tick(self):
        try:
            if self.pending:
                pan = max(-PAN_MECH, min(PAN_MECH, self.target["pan"]))
                self.request(pan=pan, tilt=self.target["tilt"], zoom=int(self.target["zoom"]))
                self.pending = False
                self.get_logger().info(
                    f"PTZ enviado: pan={pan} tilt={self.target['tilt']} zoom={int(self.target['zoom'])}")
            pos = dict(line.strip().split("=", 1)
                       for line in self.request(query="position").splitlines() if "=" in line)
            pan, tilt = math.radians(float(pos["pan"])), math.radians(float(pos["tilt"]))
            stamp = self.get_clock().now().to_msg()
            msg = JointState()
            msg.header.stamp = stamp
            msg.header.frame_id = self.camera_frame
            msg.name = ["pan", "tilt", "zoom"]
            msg.position = [pan, tilt, float(pos["zoom"])]
            self.pub.publish(msg)
            # rotacao: yaw = pan (em z), depois pitch = -tilt (em y); tilt<0 olha para baixo
            yaw, pitch = pan, -tilt
            cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.parent_frame
            tf.child_frame_id = self.camera_frame
            q = tf.transform.rotation
            q.w, q.x, q.y, q.z = cy * cp, -sy * sp, cy * sp, sy * cp
            self.tf.sendTransform(tf)
        except (urllib.error.URLError, OSError, KeyError, ValueError) as e:
            self.get_logger().warn(f"camera PTZ: {e}", throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = AxisPtz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

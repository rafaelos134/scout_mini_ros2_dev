"""Publica o estado do controle de rádio do Scout (CAN 0x241, AGX_V2) em sensor_msgs/Joy.

Somente leitura: não envia nenhum quadro CAN, não comanda o robô.
Layout (ugv_sdk/src/protocol_v2, RcStateFrame):
  byte0 chaves (2 bits cada: SWA, SWB, SWC, SWD) | byte1..4 sticks int8 | byte5 var_a int8 | byte7 contador

Joy:
  axes    = [right_h, right_v, left_v, left_h, var_a]   normalizados para -1.0 .. 1.0
  buttons = [SWA, SWB, SWC, SWD]   código bruto: 2 = cima, 1 = meio, 3 = baixo
"""
import socket
import struct
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy

RC_STATE_ID = 0x241
CAN_FRAME = struct.Struct('=IB3x8s')   # struct can_frame do Linux (16 bytes)


def decode_rc(data):
    """data: 8 bytes do quadro 0x241 -> (axes, buttons)."""
    sws = data[0]
    sticks = struct.unpack('5b', data[1:6])
    axes = [max(-1.0, min(1.0, v / 100.0)) for v in sticks]
    buttons = [(sws >> shift) & 0b11 for shift in (0, 2, 4, 6)]
    return axes, buttons


class RcDecoder(Node):
    def __init__(self):
        super().__init__('scout_rc_decoder')
        self.interface = self.declare_parameter('can_interface', 'can0').value
        topic = self.declare_parameter('topic', '/scout/rc').value
        self.frame_id = self.declare_parameter('frame_id', 'base_link').value
        self.pub = self.create_publisher(Joy, topic, 50)
        self.running = True
        self.thread = threading.Thread(target=self.read_can, daemon=True)
        self.thread.start()
        self.get_logger().info(f'{self.interface} (0x{RC_STATE_ID:x}) -> {topic}')

    def open_socket(self):
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # filtro no kernel: só o quadro do rádio chega a este processo
        mask = socket.CAN_SFF_MASK | socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                        struct.pack('=II', RC_STATE_ID, mask))
        sock.settimeout(0.5)
        sock.bind((self.interface,))
        return sock

    def read_can(self):
        sock = None
        silent_since = time.monotonic()
        while self.running and rclpy.ok():
            try:
                if sock is None:
                    sock = self.open_socket()
                frame = sock.recv(CAN_FRAME.size)
            except socket.timeout:
                if time.monotonic() - silent_since > 5.0:
                    self.get_logger().warn(f'sem quadros 0x241 em {self.interface} (robô desligado?)',
                                           throttle_duration_sec=10.0)
                continue
            except OSError as e:
                self.get_logger().warn(f'{self.interface}: {e}; tentando de novo',
                                       throttle_duration_sec=10.0)
                if sock is not None:
                    sock.close()
                    sock = None
                time.sleep(1.0)
                continue
            _, length, data = CAN_FRAME.unpack(frame)
            if length < 8:
                continue
            silent_since = time.monotonic()
            msg = Joy()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.axes, msg.buttons = decode_rc(data)
            if self.running and rclpy.ok():
                self.pub.publish(msg)
        if sock is not None:
            sock.close()

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)


def main():
    rclpy.init()
    node = RcDecoder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

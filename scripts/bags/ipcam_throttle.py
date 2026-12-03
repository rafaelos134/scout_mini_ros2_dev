#!/usr/bin/env python3
"""Republica um tópico (qualquer tipo) a no máximo N Hz, sem decodificar a mensagem.
Uso: ipcam_throttle.py <in_topic> <hz> <out_topic>
Não depende de topic_tools. Usa o relógio do sistema (a 1ª mensagem passa na hora)."""
import sys, time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

class Throttle(Node):
    def __init__(self, tin, hz, tout):
        super().__init__("ipcam_throttle")
        self.period = 1.0 / hz
        self.last = 0.0
        self.n_in = self.n_out = 0
        typ = None
        for _ in range(100):                       # espera o publisher aparecer (até ~10 s)
            for name, types in self.get_topic_names_and_types():
                if name == tin and types:
                    typ = types[0]
            if typ: break
            rclpy.spin_once(self, timeout_sec=0.1)
        if not typ:
            self.get_logger().error(f"tópico {tin} não encontrado"); sys.exit(1)
        msg_t = get_message(typ)
        self.pub = self.create_publisher(
            msg_t, tout, QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self.sub = self.create_subscription(
            msg_t, tin, self.cb,
            QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT),
            raw=True)                              # raw=True: bytes CDR, publish direto
        self.create_timer(10.0, lambda: self.get_logger().info(f"in={self.n_in} out={self.n_out}"))
        self.get_logger().info(f"{tin} [{typ}] -> {tout} @ {hz} Hz")

    def cb(self, data):
        self.n_in += 1
        now = time.monotonic()
        if now - self.last >= 0.9 * self.period:   # 0.9: tolera jitter se a fonte já é ~1 Hz
            self.last = now
            self.pub.publish(data)
            self.n_out += 1
            if self.n_out == 1:                    # o record_bag espera esta linha no log
                self.get_logger().info(f"primeira mensagem publicada em {self.pub.topic_name}")

def main():
    tin, hz, tout = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    rclpy.init()
    node = Throttle(tin, hz, tout)
    try: rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: node.destroy_node(); rclpy.try_shutdown()

if __name__ == "__main__":
    main()

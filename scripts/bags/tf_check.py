#!/usr/bin/env python3
"""Escuta /tf e /tf_static por N s e reprova se algum frame tiver mais de um pai (árvore TF inválida).
Uso: tf_check.py [segundos=5]   Saída: código 0 = OK, 1 = conflito."""
import sys, time, collections
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
rclpy.init(); n = Node("tf_check")
parents = collections.defaultdict(lambda: collections.Counter())
def cb(m):
    for t in m.transforms: parents[t.child_frame_id][t.header.frame_id] += 1
n.create_subscription(TFMessage, "/tf", cb, QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
n.create_subscription(TFMessage, "/tf_static", cb,
    QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
end = time.time() + secs
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
bad = {c: p for c, p in parents.items() if len(p) > 1}
if not parents: print("tf_check: nenhum TF recebido"); sys.exit(1)
if bad:
    for c, p in bad.items(): print(f"CONFLITO TF: '{c}' tem {len(p)} pais: {dict(p)}")
    sys.exit(1)
roots = {p for ps in parents.values() for p in ps} - set(parents)
print(f"TF ok: {len(parents)} frames, sem pai duplicado; raízes: {sorted(roots)}")

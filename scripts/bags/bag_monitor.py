#!/usr/bin/env python3
"""Feedback ao vivo durante a gravação: tamanho/velocidade da bag e frequência de cada tópico.
Uso: bag_monitor.py <pasta_da_bag> --required /a /b ... --optional /c ...
Só assina os tópicos (raw, sem decodificar). Os Hz são os recebidos por este monitor."""
import argparse, os, signal, sys, time
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

ap = argparse.ArgumentParser()
ap.add_argument("bag"); ap.add_argument("--required", nargs="*", default=[])
ap.add_argument("--optional", nargs="*", default=[]); ap.add_argument("--period", type=float, default=3.0)
a = ap.parse_args()
LATCHED = {"/tf_static", "/robot_description"}          # publicados uma vez: não contam como mudos
topics = [t for t in dict.fromkeys(a.required + a.optional) if t not in LATCHED]
R, G, Y, N = "\033[31m", "\033[32m", "\033[33m", "\033[0m"

stop = False
def on_signal(*_):
    global stop; stop = True
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
signal.signal(signal.SIGTERM, on_signal)
signal.signal(signal.SIGINT, signal.SIG_IGN)            # o Ctrl-C é do gravador; quem encerra o monitor é o script
node = rclpy.create_node("bag_monitor")
count = {t: 0 for t in topics}; subs = {}
def counter(t):
    def cb(_): count[t] += 1
    return cb
def subscribe():
    types = dict(node.get_topic_names_and_types())
    for t in topics:
        if t not in subs and t in types:
            subs[t] = node.create_subscription(
                get_message(types[t][0]), t, counter(t),
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)

def bag_size():
    try: return sum(e.stat().st_size for e in os.scandir(a.bag)), sum(e.name.endswith(".mcap") for e in os.scandir(a.bag))
    except OSError: return 0, 0

t0 = last = time.monotonic(); last_size = 0
PARENT = os.getppid()   # se o record_bag morrer, quem adota o monitor nem sempre é o PID 1 (o container usa
                        # o pid do host): sai quando o pai muda, para não ficar órfão
while not stop and os.getppid() == PARENT:
    subscribe()
    rclpy.spin_once(node, timeout_sec=0.05)
    now = time.monotonic()
    if now - last < a.period: continue
    dt, last = now - last, now
    size, files = bag_size(); speed = (size - last_size) / dt / 1e6; last_size = size
    el = int(now - t0)
    ok = speed > 0
    head = f"{G}● GRAVANDO{N}" if ok else f"{R}✗✗ A BAG NÃO ESTÁ CRESCENDO — pare e verifique!{N}"
    print(f"\n{head}  {el//60:02d}:{el%60:02d}  {size/1e9:.2f} GB  {speed:.1f} MB/s  arquivos: {files}")
    mute = []
    for t in topics:
        hz = count[t] / dt; count[t] = 0
        if hz > 0: print(f"   {G}✓{N} {t:48s} {hz:7.1f} Hz")
        elif t in a.required: mute.append(t); print(f"   {R}✗ {t:48s}  SEM DADOS{N}")
        else: print(f"   {Y}-{N} {t:48s}  sem dados (opcional)")
    if mute: print(f"{R}ATENÇÃO: {len(mute)} tópico(s) obrigatório(s) mudo(s){N}")
    sys.stdout.flush()
node.destroy_node(); rclpy.try_shutdown()

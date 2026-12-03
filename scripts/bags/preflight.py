#!/usr/bin/env python3
"""Preflight do record_bag: checa todos os tópicos e a árvore TF de uma vez, com um nó só e em paralelo
(antes era um `ros2 topic echo` por tópico, em sequência, mais o tf_check).

Uso: preflight.py --required /a /b ... --optional /c ... [--latched /tf_static ...] [--topics-out arquivo]
Saída: código 0 = tudo obrigatório OK, 1 = falhou. --topics-out grava "nome tipo" de cada tópico visto."""
import argparse, collections, sys, time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

ap = argparse.ArgumentParser()
ap.add_argument("--required", nargs="*", default=[])
ap.add_argument("--optional", nargs="*", default=[])
ap.add_argument("--latched", nargs="*", default=["/tf_static", "/robot_description"],
                help="publicados 1x (transient_local): pede a mensagem guardada")
ap.add_argument("--discovery", type=float, default=5.0, help="s esperando tópicos ausentes aparecerem")
ap.add_argument("--timeout", type=float, default=6.0, help="s esperando a 1ª mensagem de cada tópico")
ap.add_argument("--latched-timeout", type=float, default=8.0)
ap.add_argument("--tf-secs", type=float, default=5.0, help="s ouvindo /tf e /tf_static atrás de pai duplicado")
ap.add_argument("--topics-out", help="arquivo onde gravar 'nome tipo' de todos os tópicos vistos")
a = ap.parse_args()

R, G, Y, N = "\033[31m", "\033[32m", "\033[33m", "\033[0m"
req = list(dict.fromkeys(a.required))
opt = [t for t in dict.fromkeys(a.optional) if t not in req]
topics = req + opt
latched = set(a.latched)
TF_TOPICS = ("/tf", "/tf_static")

BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RELIABLE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

rclpy.init()
node = rclpy.create_node("record_bag_preflight")
found = {}                 # tópico -> instante em que apareceu na descoberta
got = set()                # tópicos que já mandaram mensagem
no_type = set()            # tipo de mensagem não instalado (não dá para assinar)
subs = {}
types = {}

# TF: as duas assinaturas ficam abertas a janela toda, para montar a árvore (quem é pai de quem)
parents = collections.defaultdict(collections.Counter)
TFMessage = get_message("tf2_msgs/msg/TFMessage")
def on_tf(topic):
    def cb(m):
        got.add(topic)
        for t in m.transforms:
            parents[t.child_frame_id][t.header.frame_id] += 1
    return cb
node.create_subscription(TFMessage, "/tf", on_tf("/tf"),
                         QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
node.create_subscription(TFMessage, "/tf_static", on_tf("/tf_static"),
                         QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                    reliability=ReliabilityPolicy.RELIABLE))

def on_msg(topic):
    def cb(_):
        got.add(topic)
    return cb

def deadline(t):
    return found[t] + (a.latched_timeout if t in latched else a.timeout)

t0 = time.monotonic()
try:
    while True:
        now = time.monotonic()
        for name, ty in node.get_topic_names_and_types():
            types[name] = ty
            if name in topics and name not in found and ty:
                found[name] = now
                if name in TF_TOPICS:
                    continue
                try:
                    msg_t = get_message(ty[0])
                except Exception:
                    no_type.add(name); continue
                # mesma confiabilidade do publicador: mensagem grande (/Laser_map ~77 MB) em best effort
                # chega em pedaços e se perde, e o tópico pareceria mudo
                pubs = node.get_publishers_info_by_topic(name)
                reliable = bool(pubs) and all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
                qos = LATCH if name in latched else (RELIABLE if reliable else BEST_EFFORT)
                # raw=True: só conta a chegada, sem desserializar
                subs[name] = node.create_subscription(msg_t, name, on_msg(name), qos, raw=True)
        rclpy.spin_once(node, timeout_sec=0.05)
        for t in [t for t in subs if t in got]:     # já chegou: para de receber (economiza banda)
            node.destroy_subscription(subs.pop(t))
        now = time.monotonic()
        discovering = now - t0 < a.discovery and len(found) < len(topics)
        waiting = any(t not in got and t not in no_type and now < deadline(t) for t in found)
        tf_listening = now - t0 < a.tf_secs
        if not (discovering or waiting or tf_listening):
            break
except KeyboardInterrupt:
    sys.exit(130)

ok = True
def bad(required, msg_req, msg_opt):
    global ok
    if required:
        ok = False; print(f"{R}✗ {msg_req}{N}")
    else:
        print(f"{Y}• {msg_opt}{N}")

for t in topics:
    is_req = t in req
    if t not in found:
        bad(is_req, f"{t} não existe", f"opcional ausente: {t}")
    elif t in got:
        print(f"{G}✓ {t}{' (latched)' if t in latched else ''}{N}")
    elif t in no_type:
        bad(is_req, f"{t} tem tipo {types[t][0]} não instalado neste ambiente",
            f"opcional com tipo não instalado: {t}")
    elif t in latched:
        bad(is_req, f"{t} sem publisher/mensagem", f"opcional sem dados: {t}")
    else:
        bad(is_req, f"{t} existe mas NÃO está enviando mensagens", f"opcional sem dados: {t}")

# nenhum frame pode ter 2 pais (ex.: base + BIEVR brigando por base_link)
print("== TF ==")
dup = {c: p for c, p in parents.items() if len(p) > 1}
if not parents:
    ok = False; print(f"{R}✗ nenhum TF recebido{N}")
elif dup:
    ok = False
    for c, p in dup.items():
        print(f"{R}✗ CONFLITO TF: '{c}' tem {len(p)} pais: {dict(p)}{N}")
else:
    roots = {p for ps in parents.values() for p in ps} - set(parents)
    print(f"{G}✓ TF ok: {len(parents)} frames, sem pai duplicado; raízes: {sorted(roots)}{N}")
print(f"(preflight em {time.monotonic() - t0:.1f} s)")

if a.topics_out:
    with open(a.topics_out, "w") as f:
        for name, ty in sorted(types.items()):
            if ty:
                f.write(f"{name} {ty[0]}\n")

node.destroy_node(); rclpy.try_shutdown()
sys.exit(0 if ok else 1)

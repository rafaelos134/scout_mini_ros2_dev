#!/usr/bin/env python3
"""Verifica rosbag2 mcap: taxa/gaps por tópico + sanidade (TF, IMU, LiDARs, imagem). Uso: check_mcap.py <pasta_da_bag>"""
import sys, glob, os, collections, math
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
files = sorted(glob.glob(os.path.join(sys.argv[1], "*.mcap")))
fac = DecoderFactory()
ts = collections.defaultdict(list); typ = {}
dec = {}; samples = collections.defaultdict(list); skew = collections.defaultdict(list)
tfpairs = collections.Counter(); tfstatic = set(); nsamp = collections.Counter()
SAMPLE_EVERY = {"/livox/lidar":50, "/rslidar_points":50, "/image_raw/compressed":10, "/livox/imu":500}
for f in files:
    with open(f, "rb") as fh:
        r = make_reader(fh)
        for schema, ch, msg in r.iter_messages():
            t = ch.topic; ts[t].append(msg.log_time); typ[t] = schema.name if schema else "?"
            n = len(ts[t]); every = SAMPLE_EVERY.get(t, 1 if t in ("/tf","/tf_static","/robot_description") else 0)
            if every and (n-1) % every == 0:
                if t not in dec: dec[t] = fac.decoder_for(ch.message_encoding, schema)
                m = dec[t](msg.data)
                if t in ("/tf","/tf_static"):
                    for tr in m.transforms:
                        (tfstatic if t=="/tf_static" else tfpairs).update([(tr.header.frame_id, tr.child_frame_id)]) if t=="/tf" else tfstatic.add((tr.header.frame_id, tr.child_frame_id))
                elif t == "/robot_description": samples[t].append(len(m.data))
                else:
                    h = m.header; st = h.stamp.sec*1e9 + h.stamp.nanosec
                    skew[t].append((msg.log_time - st)/1e9)
                    if t == "/livox/lidar": samples[t].append(m.point_num)
                    elif t == "/rslidar_points": samples[t].append(m.width*m.height)
                    elif t == "/image_raw/compressed": samples[t].append((m.format, len(m.data)))
                    elif t == "/livox/imu": samples[t].append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.z))
t0 = min(v[0] for v in ts.values())
print(f"{'topico':28s} {'tipo':36s} {'n':>7s} {'Hz':>7s} {'maxgap':>7s} {'ini':>6s} {'fim':>6s}")
for t,v in sorted(ts.items()):
    v.sort(); dur=(v[-1]-v[0])/1e9; gap=max((b-a for a,b in zip(v,v[1:])),default=0)/1e9
    print(f"{t:28s} {typ[t]:36s} {len(v):7d} {len(v)/max(dur,1e-9):7.2f} {gap:7.2f} {(v[0]-t0)/1e9:6.1f} {(v[-1]-t0)/1e9:6.1f}")
print("\n--- gaps > 1 s (exceto 1 Hz da câmera) ---")
for t,v in ts.items():
    thr = 3.0 if t=="/image_raw/compressed" else 0.5
    for a,b in zip(v,v[1:]):
        if (b-a)/1e9 > thr: print(f"{t}: {(a-t0)/1e9:.1f}s -> {(b-t0)/1e9:.1f}s ({(b-a)/1e9:.2f}s)")
print("\n--- TF dinâmico (pai -> filho: msgs amostradas) ---")
for k,c in tfpairs.items(): print(f"  {k[0]} -> {k[1]}  ({c})")
print("--- TF estático ---");  [print(f"  {a} -> {b}") for a,b in sorted(tfstatic)]
print("\n--- Sanidade ---")
for t in ("/livox/lidar","/rslidar_points"):
    s=samples[t]; print(f"{t}: pontos/scan min={min(s)} med={sorted(s)[len(s)//2]} max={max(s)}")
s=samples["/image_raw/compressed"]; print(f"/image_raw/compressed: formato={s[0][0]} tamanho médio={sum(x[1] for x in s)/len(s)/1e3:.0f} kB")
s=samples["/livox/imu"]; print("/livox/imu amostras:", [tuple(round(x,3) for x in a) for a in s[:3]])
for t,v in skew.items():
    print(f"{t}: log_time - header.stamp  min={min(v):.3f}s max={max(v):.3f}s")
print("/robot_description bytes:", samples["/robot_description"])

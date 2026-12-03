#!/usr/bin/env python3
"""Verifica um rosbag2 sqlite3 (sem ROS, sem numpy): contagem, taxa, gaps e sanidade."""
import sqlite3, sys, glob, os, struct, math
bagdir = sys.argv[1]
dbs = sorted(glob.glob(os.path.join(bagdir, "*.db3")))
cons = [sqlite3.connect(f"file:{d}?mode=ro&immutable=1", uri=True) for d in dbs]
con = cons[0]
topics = {i:(n,t) for i,n,t in con.execute("select id,name,type from topics")}
byname = {n:i for i,(n,t) in topics.items()}
print(f"{'topico':46s} {'n':>7s} {'dur(s)':>8s} {'Hz':>7s} {'maxgap(s)':>9s} {'1o(s)':>7s} {'ult(s)':>7s}", flush=True)
rows = {}
t0 = None
for tid,(n,t) in topics.items():
    ts = []
    for c in cons:
        m = {n2:i2 for i2,n2 in c.execute("select id,name from topics")}
        if n in m: ts += [r[0] for r in c.execute("select timestamp from messages where topic_id=? order by timestamp",(m[n],))]
    ts.sort()
    rows[n]=ts
    if ts and (t0 is None or ts[0]<t0): t0=ts[0]
for n,ts in rows.items():
    if not ts: print(f"{n:46s} VAZIO"); continue
    gap = max((b-a for a,b in zip(ts,ts[1:])), default=0)/1e9
    dur=(ts[-1]-ts[0])/1e9
    print(f"{n:46s} {len(ts):7d} {dur:8.1f} {len(ts)/max(dur,1e-9):7.2f} {gap:9.2f} {(ts[0]-t0)/1e9:7.1f} {(ts[-1]-t0)/1e9:7.1f}", flush=True)
def fl(tid):
    n = topics[tid][0]
    q="select data from messages where topic_id=? order by timestamp %s limit 1"
    out=[]
    for o,c in (("asc",cons[0]),("desc",cons[-1])):
        m = {n2:i2 for i2,n2 in c.execute("select id,name from topics")}
        out.append(c.execute(q%o,(m[n],)).fetchone()[0])
    return out
def odom(b):
    o=4+8; l=struct.unpack_from('<I',b,o)[0]; fid=b[o+4:o+3+l].decode(); o+=4+l; o=4+(((o-4)+3)&~3)
    l=struct.unpack_from('<I',b,o)[0]; o+=4+l; o=4+(((o-4)+7)&~7)
    return fid, struct.unpack_from('<3d',b,o)
print("\n--- Odometria: primeira vs ultima posicao ---")
for n in ("/odom","/Odometry"):
    if n in byname and rows[n]:
        a,b=fl(byname[n]); fa,pa=odom(a); _,pb=odom(b)
        print(f"{n}: frame={fa} first={[round(x,3) for x in pa]} last={[round(x,3) for x in pb]} desloc={math.dist(pa,pb):.2f} m")
if "/theter_odometry" in byname and rows["/theter_odometry"]:
    a,b=fl(byname["/theter_odometry"])
    print("/theter_odometry first/last:",[round(x,3) for x in struct.unpack_from('<3d',a,4)],[round(x,3) for x in struct.unpack_from('<3d',b,4)])
print("\n--- Laser_map (PointCloud2) ---")
if "/Laser_map" in byname and rows["/Laser_map"]:
    for lbl,b in zip(("primeira","ultima"),fl(byname["/Laser_map"])):
        o=12; l=struct.unpack_from('<I',b,o)[0]; o+=4+l; o=4+(((o-4)+3)&~3)
        h,w=struct.unpack_from('<II',b,o); print(f"{lbl}: {w*h} pontos ({len(b)/1e6:.1f} MB)")

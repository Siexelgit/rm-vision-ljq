import bisect
import sqlite3
import struct
import sys

DB = sys.argv[1] if len(sys.argv) > 1 else "/home/siexel-luo/move_translate_bag/plain.db3"

con = sqlite3.connect(f"file:{DB}?mode=ro", uri=True)
topics = dict(con.execute("SELECT id, name FROM topics"))
rows = list(con.execute(
    "SELECT topic_id, timestamp, substr(data,1,12) FROM messages ORDER BY timestamp"))

img = []
imu = []
for tid, ts, head in rows:
    name = topics[tid]
    if name == "/image_raw":
        sec, nsec = struct.unpack_from("<iI", head, 4)
        img.append((ts * 1e-9, sec + nsec * 1e-9))
    elif name == "/imu/quaternion":
        imu.append(ts * 1e-9)

print(f"messages: total={len(rows)} image={len(img)} imu={len(imu)}")

def stats(values, label):
    v = sorted(values)
    if len(v) < 2:
        print(f"{label}: n={len(v)}")
        return
    d = sorted(b - a for a, b in zip(v, v[1:]))
    n = len(d)
    print(f"{label}: n={n + 1} span={v[-1] - v[0]:.3f}s "
          f"dt mean={sum(d) / n * 1e3:.2f}ms median={d[n // 2] * 1e3:.2f}ms "
          f"min={d[0] * 1e3:.2f}ms max={d[-1] * 1e3:.2f}ms")

stats([b for b, _ in img], "image bucket")
stats(imu, "imu   bucket")

lags = sorted(b - h for b, h in img)
n = len(lags)
print(f"image stamp lag (bag_ts - header): mean={sum(lags) / n * 1e3:.2f}ms "
      f"median={lags[n // 2] * 1e3:.2f}ms min={lags[0] * 1e3:.2f}ms "
      f"max={lags[-1] * 1e3:.2f}ms")

imu_sorted = sorted(imu)
dts = []
for b, _ in img:
    i = bisect.bisect_left(imu_sorted, b)
    candidates = imu_sorted[max(0, i - 1):i + 1]
    dts.append(min(candidates, key=lambda t: abs(t - b)) - b)
ad = sorted(abs(x) for x in dts)
print(f"nearest imu dt: mean={sum(dts) / len(dts) * 1e3:.2f}ms "
      f"abs mean={sum(ad) / len(ad) * 1e3:.2f}ms "
      f"abs median={ad[len(ad) // 2] * 1e3:.2f}ms max={ad[-1] * 1e3:.2f}ms")

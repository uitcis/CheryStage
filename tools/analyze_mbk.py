# SPDX-License-Identifier: GPL-3.0-or-later
"""分析 mmdbake 输出的 .mbk：按 README 方法量化逐帧抖动。

抖动定义（与 README 1.0.10 一致）：对每根物理骨取相对父骨的旋转
    q_rel = q_parent^-1 * q_child
转成旋转向量后取时间第二差分，单位度。父骨的输入动作在该量中抵消，
剩下的是该骨在自己父骨上的哆嗦。

用法:
    python tools/analyze_mbk.py <a.mbk> [b.mbk ...]
"""
import math
import struct
import sys


def read_mbk(path):
    with open(path, "rb") as f:
        d = f.read()
    p = 0

    def u32():
        nonlocal p
        v = struct.unpack_from("<I", d, p)[0]
        p += 4
        return v

    def i32():
        nonlocal p
        v = struct.unpack_from("<i", d, p)[0]
        p += 4
        return v

    def f32(n):
        nonlocal p
        v = struct.unpack_from("<" + "f" * n, d, p)
        p += 4 * n
        return v

    assert d[:8] == b"MMDBAKE1", "not mbk"
    p = 8
    version, nbones, nframes, first = u32(), u32(), u32(), i32()
    bones = []
    for _ in range(nbones):
        nlen = u32()
        name = d[p:p + nlen].decode("utf-8", "replace")
        p += nlen
        phys = d[p]
        p += 1
        parent = i32()
        rest = f32(3)
        bones.append((name, phys, parent, rest))

    # frames[frame][bone] = (qx,qy,qz,qw,tx,ty,tz)  注意写出顺序是 qw,qx,qy,qz,tx,ty,tz
    frames = []
    stride = nbones * 7 * 4
    for _ in range(nframes):
        vals = struct.unpack_from("<" + "f" * (nbones * 7), d, p)
        p += stride
        frames.append(vals)

    return {
        "version": version, "nbones": nbones, "nframes": nframes,
        "first": first, "bones": bones, "frames": frames, "path": path,
    }


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_inv(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_hemisphere(q, reference):
    """q 与 -q 表示同一旋转；统一到与 reference 同半球，避免 rotvec 在 ±180° 跳变。"""
    dot = sum(q[k] * reference[k] for k in range(4))
    return q if dot >= 0 else tuple(-v for v in q)


def quat_to_rotvec(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    # 取最短弧
    if w < 0:
        n = -n
        x, y, z = -x, -y, -z
    ang = 2.0 * math.atan2(n, w)
    s = ang / n
    return (x * s, y * s, z * s)


def jitter_stats(mbk, phys_only=True, limit_bones=None):
    bones = mbk["bones"]
    frames = mbk["frames"]
    nb, nf = mbk["nbones"], mbk["nframes"]
    if nf < 3:
        return None

    # 选物理骨 (phys != 0)
    targets = [i for i, (_, phys, _, _) in enumerate(bones)
               if (not phys_only or phys != 0)]
    if limit_bones:
        targets = targets[:limit_bones]

    all_d2 = []
    per_bone_max = []
    for bi in targets:
        parent = bones[bi][2]
        rel_prev2 = None
        rel_prev = None
        rel_prev_quat = None
        bone_max = 0.0
        for fi in range(nf):
            row = frames[fi]
            # 写出顺序 o[0..6] = (qw, qx, qy, qz, tx, ty, tz) -> 内部用 (x,y,z,w)
            q = (row[bi * 7 + 1], row[bi * 7 + 2], row[bi * 7 + 3], row[bi * 7 + 0])
            if parent >= 0 and parent < nb:
                pq = (row[parent * 7 + 1], row[parent * 7 + 2],
                      row[parent * 7 + 3], row[parent * 7 + 0])
                rel = quat_mul(quat_inv(pq), q)
            else:
                rel = q
            if rel_prev_quat is not None:
                rel = quat_hemisphere(rel, rel_prev_quat)
            rv = quat_to_rotvec(rel)
            if rel_prev is not None and rel_prev2 is not None:
                d2 = [rv[k] - 2.0 * rel_prev[k] + rel_prev2[k] for k in range(3)]
                mag = math.sqrt(sum(v * v for v in d2)) * 180.0 / math.pi
                all_d2.append(mag)
                if mag > bone_max:
                    bone_max = mag
            rel_prev2, rel_prev = rel_prev, rv
            rel_prev_quat = rel

    if not all_d2:
        return None
    s = sorted(all_d2)

    def pct(q):
        idx = min(len(s) - 1, int(q * len(s)))
        return s[idx]

    return {
        "bones": len(targets),
        "samples": len(all_d2),
        "mean": sum(all_d2) / len(all_d2),
        "p50": pct(0.50),
        "p95": pct(0.95),
        "p99": pct(0.99),
        "max": s[-1],
    }


def main():
    paths = sys.argv[1:]
    if not paths:
        print("usage: python analyze_mbk.py <a.mbk> [b.mbk ...]")
        return 2
    for path in paths:
        mbk = read_mbk(path)
        st = jitter_stats(mbk)
        print(f"\n=== {path} ===")
        print(f"frames={mbk['nframes']} bones={mbk['nbones']} first={mbk['first']}")
        if st:
            print(f"物理骨抖动(相对父骨旋转第二差分, 度): bones={st['bones']} samples={st['samples']}")
            print(f"  mean={st['mean']:.4f}  p50={st['p50']:.4f}  "
                  f"p95={st['p95']:.4f}  p99={st['p99']:.4f}  max={st['max']:.4f}")
        else:
            print("  帧数不足，无法计算抖动")
    return 0


if __name__ == "__main__":
    sys.exit(main())

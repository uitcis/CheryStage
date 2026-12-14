# SPDX-License-Identifier: GPL-3.0-or-later
"""对比"原路径"与"IR 路径"的构造性能与产物一致性（在 Blender 后台运行）。

用法:
    blender -b --python tools/bench_switch.py -- <model.pmx>

测量:
  烘焙: scene_model.write_model()  vs  physics_ir_build.from_scene()+write_model_from_ir()
  实时: pmx_data_reader.read_model()  vs  IR.to_native_descs()
  校验: 两条路径产出的 PMX 逐字节一致；native desc 字段一致。
"""
import hashlib
import os
import statistics
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
ADDON_ROOT = os.path.dirname(HERE)


def log(*a):
    print("[BENCH]", *a, flush=True)


def load_modules():
    parent = os.path.dirname(ADDON_ROOT)
    if parent not in sys.path:
        sys.path.insert(0, parent)
    pkg = os.path.basename(ADDON_ROOT)
    ir = __import__(pkg + ".shared.physics_ir", fromlist=["x"])
    build = __import__(pkg + ".shared.physics_ir_build", fromlist=["x"])
    scene_model = __import__(pkg + ".workflow.mmd_bake.scene_model", fromlist=["x"])
    pmx_data_reader = __import__(pkg + ".realtime.physics.pmx_data_reader", fromlist=["x"])
    return ir, build, scene_model, pmx_data_reader


def bench(fn, n=7, warmup=2):
    for _ in range(warmup):
        fn()
    ts = []
    for _ in range(n):
        t = time.perf_counter()
        r = fn()
        ts.append(time.perf_counter() - t)
    return statistics.median(ts), min(ts), max(ts), r


def digest(b):
    return hashlib.sha256(b).hexdigest()[:16]


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if not argv:
        log("ERROR: 缺少 PMX 路径")
        return 2
    pmx_path = os.path.abspath(argv[0])
    if not os.path.isfile(pmx_path):
        log("ERROR: 文件不存在", pmx_path)
        return 2

    from bl_ext.blender_org.mmd_tools.core.pmx import importer as imp
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    imp.PMXImporter().execute(
        filepath=pmx_path,
        types={"MESH", "ARMATURE", "PHYSICS", "MORPHS", "DISPLAY"},
        scale=1.0, clean_model=False, remove_doubles=False,
    )
    roots = [o for o in bpy.context.scene.objects if getattr(o, "mmd_type", "") == "ROOT"]
    root = roots[0]
    arm = next((c for c in root.children if c.type == "ARMATURE"), None)
    log(f"模型 {root.name}: 刚体 {sum(1 for o in root.children_recursive if getattr(o,'mmd_type','')=='RIGID_BODY')}")

    ir, build, scene_model, reader = load_modules()
    tmp = os.path.join(os.environ.get("TEMP", "/tmp"), "bench_switch")

    # ---- 烘焙路径 ----
    def old_bake():
        scene_model.write_model(root, arm, tmp + "_old.pmx")
        with open(tmp + "_old.pmx", "rb") as f:
            return f.read()

    def new_bake():
        model = build.from_scene(root)
        scene_model.write_model_from_ir(model, tmp + "_new.pmx")
        with open(tmp + "_new.pmx", "rb") as f:
            return f.read()

    def fast_bake():
        model = build.from_scene_bake(root, arm)
        scene_model.write_model_from_ir(model, tmp + "_fast.pmx")
        with open(tmp + "_fast.pmx", "rb") as f:
            return f.read()

    old_t = bench(old_bake)
    new_t = bench(new_bake)
    fast_t = bench(fast_bake)
    log(f"烘焙 原 write_model:        median={old_t[0]*1000:.2f}ms  min={old_t[1]*1000:.2f} max={old_t[2]*1000:.2f}")
    log(f"烘焙 完整 IR from_scene:   median={new_t[0]*1000:.2f}ms  min={new_t[1]*1000:.2f} max={new_t[2]*1000:.2f}")
    log(f"烘焙 快速 BakeModel:       median={fast_t[0]*1000:.2f}ms  min={fast_t[1]*1000:.2f} max={fast_t[2]*1000:.2f}")
    log(f"烘焙 产物: old {len(old_t[3])}B digest={digest(old_t[3])} | IR {len(new_t[3])}B digest={digest(new_t[3])} "
        f"| fast {len(fast_t[3])}B digest={digest(fast_t[3])} "
        f"| {'全部一致' if old_t[3]==new_t[3]==fast_t[3] else '不一致 ✗'}")

    # ---- 实时路径：read_model / from_scene / to_native_descs ----
    rd = bench(lambda: reader.read_model(root))
    fs = bench(lambda: build.from_scene(root))
    log(f"实时 read_model:           median={rd[0]*1000:.2f}ms  min={rd[1]*1000:.2f} max={rd[2]*1000:.2f}")
    log(f"实时 from_scene(含read):   median={fs[0]*1000:.2f}ms  min={fs[1]*1000:.2f} max={fs[2]*1000:.2f}")
    log(f"    IR 构造净增 ≈ {(fs[0]-rd[0])*1000:.2f}ms")

    ir_model = fs[3]
    nd = bench(lambda: ir_model.to_native_descs())
    log(f"实时 IR.to_native_descs:   median={nd[0]*1000:.3f}ms")

    # native desc 字段一致性：IR 导出 vs 手工循环（bullet_native 现写法）
    rigid_descs, _joint_descs = ir_model.to_native_descs()
    old_model = rd[3]
    mism = 0
    for a, b in zip(rigid_descs, old_model.rigid_bodies):
        exp_group = (1 << b.collision_group_number) & 0xFFFF
        exp_mask = 0xFFFF & ~b.no_collision_mask
        if a["collision_group"] != exp_group or a["collision_mask"] != exp_mask or a["mode"] != b.mode:
            mism += 1
    log(f"   native desc 字段不一致 {mism}/{len(rigid_descs)} "
        f"(0 表示 IR 导出与原装配等价)")

    for f in (tmp + "_old.pmx", tmp + "_new.pmx", tmp + "_fast.pmx"):
        try:
            os.remove(f)
        except OSError:
            pass
    log("DONE")
    return 0


if __name__ == "__main__":
    sys.exit(main())

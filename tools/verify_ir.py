# SPDX-License-Identifier: GPL-3.0-or-later
"""在 Blender 后台验证物理 IR：导入 PMX，对比旧路径与 IR 路径的 PMX 字节。

用法（Blender 5.0+，需已装 mmd_tools 扩展）：
    blender -b --factory-startup --python tools/verify_ir.py -- <model.pmx>

脚本会：
  1. 启用 mmd_tools 并导入模型（含刚体/关节）
  2. 用适配层 from_scene() 构造 IR，做完整性检查与 digest
  3. 分别用旧 write_model() 和 IR write_model_from_ir() 写 PMX，逐字节对比
  4. 序列化往返验证（JSON / 二进制 digest 一致）
"""

import os
import sys
import time

import bpy
import addon_utils

HERE = os.path.dirname(os.path.abspath(__file__))
ADDON_ROOT = os.path.dirname(HERE)


def log(*args):
    print("[IR-VERIFY]", *args, flush=True)


def load_addon_modules():
    """把扩展包作为顶层包注入 sys.path，使相对导入生效。"""
    # 扩展包名可能是 mmd_studio（本地）或 mmdphysic（上游）：把它的父目录加入 sys.path，
    # 以 <包名>.* 导入，这样 shared/realtime/workflow 之间的相对导入才成立。
    parent = os.path.dirname(ADDON_ROOT)
    if parent not in sys.path:
        sys.path.insert(0, parent)


def package_name():
    """返回扩展包的导入名（目录名），用于 importlib。"""
    return os.path.basename(ADDON_ROOT)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if not argv:
        log("ERROR: 缺少 PMX 路径。用法: blender -b --python verify_ir.py -- <model.pmx>")
        return 2
    pmx_path = os.path.abspath(argv[0])
    if not os.path.isfile(pmx_path):
        log(f"ERROR: 文件不存在: {pmx_path}")
        return 2

    # 1) 确保 mmd_tools 可用（用户配置通常已启用；factory-startup 下需手动启用）
    try:
        from bl_ext.blender_org.mmd_tools.core.pmx import importer as _pmx_importer  # noqa: F401
    except Exception as exc:
        log("ERROR: mmd_tools 不可用:", repr(exc))
        return 2
    log("mmd_tools 可用")

    # 2) 导入 PMX
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    t0 = time.time()
    try:
        # 直接调 importer API，绕开算子注册（后台模式下 bpy.ops 注册不可靠）
        from bl_ext.blender_org.mmd_tools.core.pmx import importer as pmx_importer
        pmx_importer.PMXImporter().execute(
            filepath=pmx_path,
            types={"MESH", "ARMATURE", "PHYSICS", "MORPHS", "DISPLAY"},
            scale=1.0,
            clean_model=False,
            remove_doubles=False,
        )
    except Exception as exc:
        log("ERROR: PMX 导入失败:", repr(exc))
        import traceback
        traceback.print_exc()
        return 2
    log(f"PMX 导入完成，耗时 {time.time() - t0:.1f}s")

    roots = [o for o in bpy.context.scene.objects if getattr(o, "mmd_type", "") == "ROOT"]
    if not roots:
        log("ERROR: 场景里没有 mmd_tools ROOT 对象")
        return 2
    root = roots[0]
    arm = next((c for c in root.children if c.type == "ARMATURE"), None)
    rigids = [o for o in root.children_recursive
              if getattr(o, "mmd_type", "") == "RIGID_BODY" and o.rigid_body is not None]
    joints = [o for o in root.children_recursive
              if getattr(o, "mmd_type", "") == "JOINT" and o.rigid_body_constraint is not None]
    log(f"模型: {root.name} | 骨骼 {len(arm.pose.bones) if arm else 0} | 刚体 {len(rigids)} | 关节 {len(joints)}")

    # 3) 加载 IR 模块并构造
    load_addon_modules()
    pkg = package_name()
    try:
        mod = __import__(pkg + ".shared", fromlist=["physics_ir_build"])
        build = __import__(pkg + ".shared.physics_ir_build", fromlist=["x"])
        ir = __import__(pkg + ".shared.physics_ir", fromlist=["x"])
        scene_model = __import__(pkg + ".workflow.mmd_bake.scene_model", fromlist=["x"])
    except ImportError as exc:
        log("ERROR: 无法导入扩展包模块:", repr(exc))
        return 2

    if not scene_model.has_physics(root):
        log("ERROR: 模型没有物理刚体，无法验证")
        return 2

    t0 = time.time()
    model = build.from_scene(root)
    log(f"IR 构造完成，耗时 {time.time() - t0:.1f}s")
    log(f"IR 规模: bones={len(model.bones)} rigids={len(model.rigids)} joints={len(model.joints)} "
        f"pairs={len(model.non_collision_pairs)} digest={model.digest()[:16]}")

    # 4) 序列化往返
    try:
        j_ok = ir.PhysicsModel.from_json(model.to_json()).digest() == model.digest()
        b_ok = ir.PhysicsModel.from_binary(model.to_binary()).digest() == model.digest()
        log(f"序列化往返: JSON {'OK' if j_ok else 'FAIL'} | 二进制 {'OK' if b_ok else 'FAIL'}")
    except Exception as exc:
        log("序列化往返异常:", repr(exc))
        j_ok = b_ok = False

    # 5) 字节对比
    prefix = os.path.join(os.environ.get("TEMP", "/tmp"), "mmd_ir_verify")
    same, old_len, new_len, diff = scene_model.compare_with_ir(root, arm, prefix)
    if same:
        log(f"字节对比: 一致 ✓ (旧 {old_len} 字节 = IR {new_len} 字节)")
    else:
        log(f"字节对比: 不一致 ✗ (旧 {old_len} 字节, IR {new_len} 字节, 首个差异 @{diff})")

    # 生产烘焙现在走 from_scene_bake()，必须与旧路径也逐字节一致。
    t0 = time.perf_counter()
    fast_same, fast_old_len, fast_len, fast_diff = scene_model.compare_with_bake(root, arm, prefix)
    fast_ms = (time.perf_counter() - t0) * 1000
    if fast_same:
        log(f"快速烘焙字节对比: 一致 ✓ (旧 {fast_old_len} 字节 = BakeModel {fast_len} 字节, 含两次写出 {fast_ms:.1f}ms)")
    else:
        log(f"快速烘焙字节对比: 不一致 ✗ (旧 {fast_old_len} 字节, BakeModel {fast_len} 字节, 首个差异 @{fast_diff})")
    same = same and fast_same

    # 5.5) 碰撞掩码语义一致性（关键回归：两条路径必须对同一刚体得出相同的"不碰撞位"）
    mask_mismatch = [r.name for r in model.rigids
                     if r.collision_mask != r.pmx_collision_mask]
    all_no_collide = sum(1 for r in model.rigids if r.collision_mask == 0xFFFF)
    log(f"碰撞掩码: 实时/烘焙不一致 {len(mask_mismatch)}/{len(model.rigids)} "
        f"| mask=0xffff(不与任何组碰撞) {all_no_collide} 个"
        + (f" | 首个不一致 {mask_mismatch[0]}" if mask_mismatch else ""))
    if mask_mismatch:
        log("ERROR: 碰撞掩码语义漂移——实时侧与烘焙侧理解不同，物理结果会分歧")
        same = False

    # 5.6) mode 差异是【设计性差异】，不是 bug：
    # 实时侧为避免动态父链中 type2(Physics+Bone) 的循环依赖，降级为 type1；
    # 烘焙侧用原始 type2，忠于模型作者设定。IR 用 mode / pmx_mode 两套字段显式保留。
    mode_diff = sum(1 for r in model.rigids if r.mode != r.pmx_mode)
    log(f"刚体 mode: 实时/烘焙不同 {mode_diff}/{len(model.rigids)} "
        f"(设计性差异: 实时降级 type2→1 求稳定, 烘焙保留原值忠于模型)")

    # 6) 真实数值抽样：对比刚体投影字段
    log("--- 刚体投影抽样（前 3 个）---")
    for rigid in model.rigids[:3]:
        log(f"  {rigid.name}: size={tuple(round(x,4) for x in rigid.pmx_size())} "
            f"pos={tuple(round(x,4) for x in rigid.pmx_translation(model.import_scale))} "
            f"rot={tuple(round(x,4) for x in rigid.pmx_euler())}")

    ok = j_ok and b_ok and same
    log("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

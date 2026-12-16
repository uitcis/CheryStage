# SPDX-License-Identifier: GPL-3.0-or-later
"""Blender 场景 -> Physics IR 的适配层。

这是唯一读取 mmd_tools 场景对象的转换入口。所有坐标/缩放换算都在这里完成：

  * 实时路径用 root-local 矩阵（和 pmx_data_reader 一致），换算成
    Rigid.position / Rigid.rotation（四元数 xyzw）。
  * 烘焙路径用 to_arm @ _to_ancestor() 矩阵（和 scene_model.write_model 一致），
    换算成 pmx_* 字段（Y-up、MMD 单位）。

两份投影都存进同一份 IR，于是下游两条路径只做"填字段"，不再各自换算——
这正是消除"预览/烘焙结果漂移"的关键。

本模块依赖 bpy/mathutils，只在 Blender 内导入。
"""

import re
from typing import Any, Optional

import bpy
from mathutils import Matrix, Vector

from . import physics_ir as ir
from .hair_collision_policy import apply_hair_self_collision_policy
try:
    from ..realtime.physics import pmx_data_reader
except ImportError:
    # 作为顶层模块加载时（验证脚本），用绝对导入
    from realtime.physics import pmx_data_reader


def _to_ancestor(ob, root):
    """场景里存储的 root-local 变换（不用 matrix_world，避免约束与失效缓存）。"""
    m = Matrix.Identity(4)
    while ob is not None and ob != root:
        m = ob.matrix_parent_inverse @ ob.matrix_basis @ m
        ob = ob.parent
    return m


def _decompose(matrix):
    loc, rot, scale = matrix.decompose()
    return (
        (float(loc.x), float(loc.y), float(loc.z)),
        (float(rot.x), float(rot.y), float(rot.z), float(rot.w)),
        (float(scale.x), float(scale.y), float(scale.z)),
    )


def _pmx_rotation(rot_euler_yxz):
    """旧 scene_model 的旋转写法：Vector(euler('YXZ')).xzy * -1.0。

    必须用 mathutils.Vector 的 xzy/* -1 运算，而不是手写 -x/-z/-y：
    mathutils 在零值上会产生 IEEE 负零，手写取负对 -0.0 会得到 +0.0，
    导致 PMX 字节里 0x80000000 与 0x00000000 不一致。
    """
    v = Vector(rot_euler_yxz).xzy * -1.0
    return (float(v.x), float(v.y), float(v.z))


def from_scene(context_or_object, root=None, *, include_zone_rules=True,
               for_bake=False, model=None) -> ir.PhysicsModel:
    """读取场景里的 mmd_tools 刚体/关节，构造统一 IR。

    for_bake=False（默认，实时路径）：调用完整 read_model()，带入 zone rule、
      父子链修正、non-collision pairs 等实时"编辑意图"。
    for_bake=True（烘焙路径）：跳过实时专用的 pairs/zone/parent-chain 计算
      ——烘焙只写刚体/关节原始参数到精简 PMX，PMX 格式里没有这些概念，
      生成字节与旧 write_model() 完全一致，但省去 ~130ms 的无用工作。
    model=：直接复用已构造的 PmxModelData（实时世界已读过一次），避免重复 read_model。
    """
    if model is None:
        model = pmx_data_reader.read_model(
            context_or_object, root=root,
            include_pairs=not for_bake,
            apply_parent_chain=not for_bake,
            apply_zone_rules=not for_bake,
        )
    scene_root = model.root
    armature = model.armature
    k = 1.0 / ir_import_scale(scene_root)
    to_arm = _to_ancestor(armature, scene_root).inverted() if armature is not None else Matrix.Identity(4)

    # ---- 骨骼（去掉 append 辅助骨，顺序与 scene_model 一致） ----
    pbs = [p for p in armature.pose.bones
           if not getattr(p, "is_mmd_shadow_bone", False)] if armature is not None else []
    pbs.sort(key=lambda p: (p.mmd_bone.bone_id if p.mmd_bone.bone_id >= 0 else 1 << 30, p.name))
    bone_index = {p.name: i for i, p in enumerate(pbs)}
    bones = []
    for i, p in enumerate(pbs):
        parent = p.bone.parent
        while parent is not None and parent.name not in bone_index:
            parent = parent.parent
        head = p.bone.head_local
        bones.append(ir.Bone(
            index=i,
            name=p.mmd_bone.name_j or p.name,
            parent_index=bone_index[parent.name] if parent is not None else -1,
            head=(float(head.x), float(head.y), float(head.z)),
            pmx_head=(float(head.x) * k, float(head.z) * k, float(head.y) * k),
        ))

    # ---- 刚体 ----
    rigids = []
    for rigid in model.rigid_bodies:
        obj = rigid.obj
        # 实时投影：root-local
        pos, quat, scale = _decompose(rigid.local_matrix)
        offset = None
        if rigid.bone_offset_matrix is not None:
            offset = tuple(float(v) for row in rigid.bone_offset_matrix for v in row)
        # 烘焙投影：arm-local（必须走 decompose().to_euler()，与 scene_model 的
        # `t, r, s = matrix.decompose(); r.to_euler('YXZ')` 数值路径完全一致；
        # 直接 matrix.to_euler() 在浮点末位和负零上会产生字节差异）
        arm_matrix = to_arm @ _to_ancestor(obj, scene_root)
        t, quat_arm, s = arm_matrix.decompose()
        r = quat_arm.to_euler("YXZ")
        k_size = sum(s) / 3.0 * k
        # 必须走 Vector * scalar（旧 scene_model 的写法），逐分量 float()*k_size
        # 在 mathutils 内部 float32/float64 转换路径上会有末位差异
        size = Vector(list(rigid.size)) * k_size
        pmx_size = (float(size.x), float(size.y), float(size.z))
        if rigid.shape == ir_SHAPE_BOX:
            pmx_size = (pmx_size[0], pmx_size[2], pmx_size[1])
        pmx_pos = (float(t[0]) * k, float(t[2]) * k, float(t[1]) * k)
        rigids.append(ir.Rigid(
            index=rigid.index,
            name=rigid.name,
            shape=rigid.shape,
            mode=rigid.mode,
            size=tuple(float(x) for x in rigid.size),
            mass=rigid.mass, friction=rigid.friction, restitution=rigid.restitution,
            linear_damping=rigid.linear_damping, angular_damping=rigid.angular_damping,
            collision_group=rigid.collision_group_number,
            # 两条路径的掩码在修复 _bool_mask_to_bits 后语义已统一：bit=1 表示不与第 i 组碰撞。
            # 显式同时保留，便于断言二者一致（若再次漂移会立刻暴露）。
            collision_mask=rigid.no_collision_mask,
            pmx_collision_mask=sum(1 << i for i, v in enumerate(obj.mmd_rigid.collision_group_mask) if not v),
            pmx_mode=int(obj.mmd_rigid.type),  # 旧烘焙用原始 type，不应用实时侧的父子链修正
            bone_index=bone_index.get(rigid.bone_name, -1),
            position=pos, rotation=quat, scale=scale,
            bone_offset_matrix=offset,
            pmx_rotation=_pmx_rotation((r.x, r.y, r.z)),
            pmx_position=pmx_pos,
            pmx_size_scale=pmx_size,
        ))

    # ---- 关节 ----
    joints = []
    for joint in model.joints:
        obj = joint.obj
        pos, quat, _ = _decompose(joint.local_matrix)
        arm_matrix = to_arm @ _to_ancestor(obj, scene_root)
        t, quat_arm, s = arm_matrix.decompose()
        r = quat_arm.to_euler("YXZ")
        ls = k * sum(s) / 3.0
        # 规范字段存实时侧原值；PMX 投影（xzy 重排 + 缩放 + 角限位交换取反）单独存。
        def xzy(v):
            return (v[0], v[2], v[1])

        def scaled(v):
            """必须走 Vector * scalar，与旧 scene_model 的 Vector(...)*ls 数值路径一致。"""
            out = Vector(list(v)) * ls
            return (float(out.x), float(out.y), float(out.z))

        def negated(v):
            """角限位：旧 scene_model 用 Vector(...)*-1.0。"""
            out = Vector(list(v)) * -1.0
            return (float(out.x), float(out.y), float(out.z))

        joints.append(ir.Joint(
            index=joint.index, name=joint.name,
            rigid_a=joint.rigid_a_index, rigid_b=joint.rigid_b_index,
            position=pos, rotation=quat,
            linear_lower=joint.linear_lower, linear_upper=joint.linear_upper,
            angular_lower=joint.angular_lower, angular_upper=joint.angular_upper,
            spring_linear=joint.spring_linear, spring_linear_damping=joint.spring_linear_damping,
            spring_angular=joint.spring_angular, spring_angular_damping=joint.spring_angular_damping,
            disable_collisions=joint.disable_collisions,
            joint_stop_erp=joint.joint_stop_erp, joint_stop_cfm=joint.joint_stop_cfm,
            locked_joint_stop_erp=joint.locked_joint_stop_erp,
            locked_joint_stop_cfm=joint.locked_joint_stop_cfm,
            zone_rule=joint.zone_rule if include_zone_rules else "",
            pmx_rotation=_pmx_rotation((r.x, r.y, r.z)),
            pmx_position=(float(t[0]) * k, float(t[2]) * k, float(t[1]) * k),
            pmx_linear_lower=scaled(xzy(joint.linear_lower)),
            pmx_linear_upper=scaled(xzy(joint.linear_upper)),
            pmx_angular_lower=negated(xzy(joint.angular_upper)),
            pmx_angular_upper=negated(xzy(joint.angular_lower)),
            pmx_spring_linear=xzy(joint.spring_linear),
            pmx_spring_angular=xzy(joint.spring_angular),
        ))

    out = ir.PhysicsModel(
        version=ir.IR_VERSION,
        name=scene_root.mmd_root.name or scene_root.name,
        import_scale=ir_import_scale(scene_root),
        pose_source=ir.POSE_SOURCE_SCENE,
        bones=bones, rigids=rigids, joints=joints,
        non_collision_pairs=[(int(a), int(b)) for a, b in model.non_collision_pairs],
        meta={
            "zone_rules": list(getattr(model, "zone_rules", [])),
            "parent_chain_corrections": int(getattr(model, "parent_chain_corrections", 0)),
        },
    )
    out.check()
    return out


BAKE_SHAPES = {"SPHERE": 0, "BOX": 1, "CAPSULE": 2}


def _bake_order(ob):
    """与 workflow.scene_model._order 相同的 mmd_tools 编号排序。"""
    m = re.match(r"(\d+)_", ob.name)
    return (int(m.group(1)) if m else 1 << 30, ob.name)


def from_scene_bake(root, arm=None) -> ir.BakeModel:
    """烘焙专用快速路径：场景 -> 只含 PMX 字段的轻量 BakeModel。

    与 from_scene(for_bake=True) 的数值结果必须逐字节相同，但跳过：
      * read_model() 的实时结构（bone offset、local matrix、pairs、zone rule）
      * 完整 IR dataclass 的构造、float32 量化与 check()
    矩阵/Vector 运算沿用旧 scene_model.write_model() 的路径，
    序列化共用 physics_ir._write_pmx_records()，所以不会漂移出第二套规则。
    """
    if arm is None:
        arm = pmx_data_reader._find_armature(root)
    k = 1.0 / ir_import_scale(root)
    to_arm = _to_ancestor(arm, root).inverted() if arm is not None else Matrix.Identity(4)

    # ---- 骨骼（与 scene_model.write_model 完全相同的筛选与排序） ----
    pbs = [p for p in arm.pose.bones
           if not getattr(p, "is_mmd_shadow_bone", False)] if arm is not None else []
    pbs.sort(key=lambda p: (p.mmd_bone.bone_id if p.mmd_bone.bone_id >= 0 else 1 << 30, p.name))
    bone_index = {p.name: i for i, p in enumerate(pbs)}
    bones = []
    for p in pbs:
        parent = p.bone.parent
        while parent is not None and parent.name not in bone_index:
            parent = parent.parent
        head = p.bone.head_local.xzy * k
        bones.append(ir.BakeBone(
            name=p.mmd_bone.name_j or p.name,
            parent_index=bone_index[parent.name] if parent is not None else -1,
            head=(float(head.x), float(head.y), float(head.z)),
        ))

    # ---- 一次遍历收集刚体与关节，再各自按 mmd_tools 编号排序 ----
    by_type = pmx_data_reader._iter_by_mmd_types(root, ("RIGID_BODY", "JOINT"))
    rigid_objects = sorted(
        (ob for ob in by_type["RIGID_BODY"] if ob.rigid_body is not None),
        key=_bake_order,
    )
    joint_objects = sorted(
        (ob for ob in by_type["JOINT"] if ob.rigid_body_constraint is not None),
        key=_bake_order,
    )

    rigid_index = {ob: i for i, ob in enumerate(rigid_objects)}
    # 与实时/PMX 导出同口径：默认关掉头发-头发自碰撞（否则静止发梢 1.5~2 Hz 自激）
    settings = getattr(getattr(bpy.context, "scene", None), "pmx_physics", None)
    hair_entries = []
    for ob in rigid_objects:
        mr = ob.mmd_rigid
        hair_entries.append({
            "name": mr.name_j or ob.name,
            "group": int(mr.collision_group_number),
            "mask": sum(1 << i for i, v in enumerate(mr.collision_group_mask) if not v) & 0xFFFF,
        })
    apply_hair_self_collision_policy(
        hair_entries,
        hair_self_collision=bool(getattr(settings, "hair_self_collision", False)) if settings is not None else False,
        mask_is_collide=True,
    )
    rigids = []
    for ob, entry in zip(rigid_objects, hair_entries):
        t, r, s = (to_arm @ _to_ancestor(ob, root)).decompose()
        mr, rb = ob.mmd_rigid, ob.rigid_body
        shape = BAKE_SHAPES.get(str(mr.shape), 0)
        size = Vector(mr.size) * (sum(s) / 3.0 * k)
        if shape == 1:                      # BOX 在 PMX 里 xzy
            size = size.xzy
        rot = Vector(r.to_euler("YXZ")).xzy * -1.0
        rigids.append(ir.BakeRigid(
            name=mr.name_j or ob.name,
            bone_index=bone_index.get(mr.bone, -1),
            collision_group=int(entry["group"]),
            collision_mask=int(entry["mask"]) & 0xFFFF,
            shape=shape,
            size=(float(size.x), float(size.y), float(size.z)),
            position=(float(t.x) * k, float(t.z) * k, float(t.y) * k),
            rotation=(float(rot.x), float(rot.y), float(rot.z)),
            mass=float(rb.mass),
            linear_damping=float(rb.linear_damping),
            angular_damping=float(rb.angular_damping),
            restitution=float(rb.restitution),
            friction=float(rb.friction),
            mode=int(mr.type),
        ))

    joints = []
    for ob in joint_objects:
        c, mj = ob.rigid_body_constraint, ob.mmd_joint
        if c.object1 not in rigid_index or c.object2 not in rigid_index:
            continue
        t, r, s = (to_arm @ _to_ancestor(ob, root)).decompose()
        ls = k * sum(s) / 3.0
        rot = Vector(r.to_euler("YXZ")).xzy * -1.0
        lin_lo = Vector((c.limit_lin_x_lower, c.limit_lin_z_lower, c.limit_lin_y_lower)) * ls
        lin_hi = Vector((c.limit_lin_x_upper, c.limit_lin_z_upper, c.limit_lin_y_upper)) * ls
        ang_lo = Vector((c.limit_ang_x_upper, c.limit_ang_z_upper, c.limit_ang_y_upper)) * -1.0
        ang_hi = Vector((c.limit_ang_x_lower, c.limit_ang_z_lower, c.limit_ang_y_lower)) * -1.0
        spr_lin = Vector(mj.spring_linear).xzy
        spr_ang = Vector(mj.spring_angular).xzy
        joints.append(ir.BakeJoint(
            name=mj.name_j or ob.name,
            rigid_a=rigid_index[c.object1],
            rigid_b=rigid_index[c.object2],
            position=(float(t.x) * k, float(t.z) * k, float(t.y) * k),
            rotation=(float(rot.x), float(rot.y), float(rot.z)),
            linear_lower=(float(lin_lo.x), float(lin_lo.y), float(lin_lo.z)),
            linear_upper=(float(lin_hi.x), float(lin_hi.y), float(lin_hi.z)),
            angular_lower=(float(ang_lo.x), float(ang_lo.y), float(ang_lo.z)),
            angular_upper=(float(ang_hi.x), float(ang_hi.y), float(ang_hi.z)),
            spring_linear=(float(spr_lin.x), float(spr_lin.y), float(spr_lin.z)),
            spring_angular=(float(spr_ang.x), float(spr_ang.y), float(spr_ang.z)),
        ))

    return ir.BakeModel(
        name=root.mmd_root.name or root.name,
        bones=bones, rigids=rigids, joints=joints,
    )


def ir_import_scale(root) -> float:
    """与 scene_model.import_scale 完全一致。"""
    v = float(getattr(root, "empty_display_size", 0.0)) * 0.2
    return v if 0.001 <= v <= 10.0 else 0.08


ir_SHAPE_BOX = 1

# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the model for mmdbake from the MMD Tools objects in the scene (no PMX file needed).

The physics only uses bones, rigid bodies and joints, and MMD Tools keeps all of those in the scene.
They are written as a small PMX 2.0 file without any mesh. Only good for pose input (Blender action):
IK and append transforms are not written, the sampled pose already contains their result.
"""

import re
import struct

import bpy
from mathutils import Matrix, Vector

from ...shared import hair_collision_policy as hair_policy

SHAPES = {"SPHERE": 0, "BOX": 1, "CAPSULE": 2}


def import_scale(root):
    """Blender units per MMD unit. MMD Tools keeps its import scale in the root empty's display size."""
    v = float(getattr(root, "empty_display_size", 0.0)) * 0.2
    return v if 0.001 <= v <= 10.0 else 0.08


def rigid_objects(root):
    return [o for o in root.children_recursive
            if getattr(o, "mmd_type", "") == "RIGID_BODY" and o.rigid_body is not None]


def joint_objects(root):
    return [o for o in root.children_recursive
            if getattr(o, "mmd_type", "") == "JOINT" and o.rigid_body_constraint is not None]


def has_physics(root):
    """The scene has everything needed to simulate this model."""
    return root is not None and any(o.mmd_rigid.type != "0" for o in rigid_objects(root))


def _order(ob):
    """MMD Tools numbers rigid bodies / joints: '000_name' (plain text order breaks past 999)."""
    m = re.match(r"(\d+)_", ob.name)
    return (int(m.group(1)) if m else 1 << 30, ob.name)


def _to_ancestor(ob, root):
    """Transform of ob in root space from the stored transforms. matrix_world is not used: it is stale for
    objects outside the view layer and includes constraints."""
    m = Matrix.Identity(4)
    while ob is not None and ob != root:
        m = ob.matrix_parent_inverse @ ob.matrix_basis @ m
        ob = ob.parent
    return m


class _Out:
    def __init__(self):
        self.b = bytearray()

    def pack(self, fmt, *v):
        self.b += struct.pack("<" + fmt, *v)

    def text(self, s):
        raw = s.encode("utf-8")
        self.pack("i", len(raw))
        self.b += raw


def _hair_self_collision_policy(rigids):
    """把刚体的 (name, group, mask) 交给共用的头发碰撞策略处理。

    与实时侧 pmx_data_reader 用同一个函数，保证烘焙（导出 PMX 给 mmdbake）和实时
    的碰撞图完全一致，两者结果才对得上。
    """
    settings = getattr(getattr(bpy.context, "scene", None), "pmx_physics", None)
    enabled = bool(getattr(settings, "hair_self_collision", False)) if settings is not None else False
    entries = []
    for ob in rigids:
        mr = ob.mmd_rigid
        entries.append({
            "name": mr.name_j or ob.name,
            "group": int(mr.collision_group_number),
            "mask": sum(1 << i for i, v in enumerate(mr.collision_group_mask) if not v) & 0xFFFF,
        })
    hair_policy.apply_hair_self_collision_policy(entries, hair_self_collision=enabled, mask_is_collide=True)
    return {id(ob): entry for ob, entry in zip(rigids, entries)}


def write_model(root, arm, path):
    """Returns (bones, rigid bodies, joints) written."""
    k = 1.0 / import_scale(root)
    to_arm = _to_ancestor(arm, root).inverted()
    o = _Out()
    o.b += b"PMX "
    o.pack("f", 2.0)
    o.pack("B8B", 8, 1, 0, 4, 4, 4, 4, 4, 4)      # utf-8, no extra uv, 4 byte indices
    for s in (root.mmd_root.name or root.name, "", "", ""):
        o.text(s)
    o.pack("4i", 0, 0, 0, 0)                        # vertices, faces, textures, materials

    # ---- bones (helper bones MMD Tools adds for append transforms are not part of the model) ----
    pbs = [p for p in arm.pose.bones if not getattr(p, "is_mmd_shadow_bone", False)]
    pbs.sort(key=lambda p: (p.mmd_bone.bone_id if p.mmd_bone.bone_id >= 0 else 1 << 30, p.name))
    idx = {p.name: i for i, p in enumerate(pbs)}
    o.pack("i", len(pbs))
    for p in pbs:
        parent = p.bone.parent
        while parent is not None and parent.name not in idx:
            parent = parent.parent
        o.text(p.mmd_bone.name_j or p.name)
        o.text("")
        o.pack("3f", *(p.bone.head_local.xzy * k))
        o.pack("iiH3f", idx[parent.name] if parent is not None else -1, 0, 0x001E, 0.0, 0.0, 0.0)
    o.pack("2i", 0, 0)                              # morphs, display frames

    # ---- rigid bodies ----
    rigids = sorted(rigid_objects(root), key=_order)
    rid = {ob: i for i, ob in enumerate(rigids)}
    hair_entries = _hair_self_collision_policy(rigids)
    o.pack("i", len(rigids))
    for ob in rigids:
        t, r, s = (to_arm @ _to_ancestor(ob, root)).decompose()
        mr, rb = ob.mmd_rigid, ob.rigid_body
        shape = SHAPES[mr.shape]
        size = Vector(mr.size) * (sum(s) / 3.0 * k)
        if shape == 1:
            size = size.xzy
        entry = hair_entries[id(ob)]
        o.text(mr.name_j or ob.name)
        o.text("")
        o.pack("iBHB", idx.get(mr.bone, -1), int(entry["group"]), int(entry["mask"]) & 0xFFFF, shape)
        o.pack("3f", *size)
        o.pack("3f", *(t.xzy * k))
        o.pack("3f", *(Vector(r.to_euler("YXZ")).xzy * -1.0))
        o.pack("5fB", rb.mass, rb.linear_damping, rb.angular_damping, rb.restitution, rb.friction, int(mr.type))

    # ---- joints ----
    joints = sorted((j for j in joint_objects(root)
                     if j.rigid_body_constraint.object1 in rid and j.rigid_body_constraint.object2 in rid), key=_order)
    o.pack("i", len(joints))
    for ob in joints:
        c, mj = ob.rigid_body_constraint, ob.mmd_joint
        t, r, s = (to_arm @ _to_ancestor(ob, root)).decompose()
        ls = k * sum(s) / 3.0
        o.text(mj.name_j or ob.name)
        o.text("")
        o.pack("Bii", 0, rid[c.object1], rid[c.object2])
        o.pack("3f", *(t.xzy * k))
        o.pack("3f", *(Vector(r.to_euler("YXZ")).xzy * -1.0))
        o.pack("3f", *(Vector((c.limit_lin_x_lower, c.limit_lin_z_lower, c.limit_lin_y_lower)) * ls))
        o.pack("3f", *(Vector((c.limit_lin_x_upper, c.limit_lin_z_upper, c.limit_lin_y_upper)) * ls))
        # rotations change sign between the two systems, so lower and upper swap
        o.pack("3f", *(Vector((c.limit_ang_x_upper, c.limit_ang_z_upper, c.limit_ang_y_upper)) * -1.0))
        o.pack("3f", *(Vector((c.limit_ang_x_lower, c.limit_ang_z_lower, c.limit_ang_y_lower)) * -1.0))
        o.pack("3f", *Vector(mj.spring_linear).xzy)
        o.pack("3f", *Vector(mj.spring_angular).xzy)
    with open(path, "wb") as f:
        f.write(o.b)
    return len(pbs), len(rigids), len(joints)


def write_model_from_ir(model, path):
    """把统一物理 IR 写成 mmdbake 用的精简 PMX 2.0。

    与 write_model() 产出的字节应当逐位相同（同一份坐标换算，只是收敛到 IR 一处）。
    model 由 shared.physics_ir_build.from_scene() 构造。
    """
    with open(path, "wb") as f:
        f.write(model.to_pmx_bytes())
    return len(model.bones), len(model.rigids), len(model.joints)


def compare_with_ir(root, arm, tmp_prefix):
    """在 Blender 内核对旧路径与 IR 路径的 PMX 字节是否一致。

    返回 (相同与否, 旧字节数, IR 字节数, 首个差异偏移或 None)。
    这是切换到 IR 前的回归关卡；不一致时不要替换 _model_file 的调用。
    """
    import os
    try:
        from ...shared import physics_ir_build
    except ImportError:
        from shared import physics_ir_build

    old_path = tmp_prefix + "_legacy.pmx"
    ir_path = tmp_prefix + "_ir.pmx"
    write_model(root, arm, old_path)
    ir_model = physics_ir_build.from_scene(root)
    write_model_from_ir(ir_model, ir_path)
    with open(old_path, "rb") as f:
        old = f.read()
    with open(ir_path, "rb") as f:
        new = f.read()
    for path in (old_path, ir_path):
        try:
            os.remove(path)
        except OSError:
            pass
    diff = next((i for i, (a, b) in enumerate(zip(old, new)) if a != b), None)
    if len(old) != len(new) and diff is None:
        diff = min(len(old), len(new))
    return old == new, len(old), len(new), diff


def compare_with_bake(root, arm, tmp_prefix):
    """核对生产快速路径 from_scene_bake() 与旧 write_model() 的字节一致性。

    返回 (相同与否, 旧字节数, 快速路径字节数, 首个差异偏移或 None)。
    """
    import os
    try:
        from ...shared import physics_ir_build
    except ImportError:
        from shared import physics_ir_build

    old_path = tmp_prefix + "_legacy.pmx"
    fast_path = tmp_prefix + "_fast.pmx"
    write_model(root, arm, old_path)
    bake_model = physics_ir_build.from_scene_bake(root, arm)
    write_model_from_ir(bake_model, fast_path)
    with open(old_path, "rb") as f:
        old = f.read()
    with open(fast_path, "rb") as f:
        new = f.read()
    for path in (old_path, fast_path):
        try:
            os.remove(path)
        except OSError:
            pass
    diff = next((i for i, (a, b) in enumerate(zip(old, new)) if a != b), None)
    if len(old) != len(new) and diff is None:
        diff = min(len(old), len(new))
    return old == new, len(old), len(new), diff

# SPDX-License-Identifier: GPL-3.0-or-later
"""CheryStage - MMD Physics Bake module

Runs the bundled mmdbake.exe (saba + Bullet, MMD-style physics) on an MMD Tools model
(read from the scene) and its motion, then writes the simulated physics bones as plain
keyframes. Blender's own rigid body system is not used.
"""

import os
import struct
import subprocess
import tempfile
import time

import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty, StringProperty

from . import layers
from . import paths
from . import pose_input
from . import progress_hud
from . import scene_model
from ...shared import backend as shared_backend
from ...shared import native as shared_native

ADDON_DIR = os.path.dirname(os.path.abspath(__file__))
#: 烘焙器位置由 shared.native 按平台解析；缺失时为空串，由调用方降级而非在导入期崩溃。
EXE_PATH = shared_native.find_baker()


def missing_baker_message():
    """烘焙器缺失时的用户可读原因（含当前平台的构建提示）。"""
    if EXE_PATH:
        return f"找不到 {EXE_PATH}"
    return shared_native.missing_baker_hint()


# --------------------------------------------------------------------------- #
# .mbk reader
# --------------------------------------------------------------------------- #
class BakeData:
    def __init__(self, path):
        with open(path, "rb") as f:
            if f.read(8) != b"MMDBAKE1":
                raise RuntimeError("不是 mmdbake 输出文件")
            version, nb, nf, first = struct.unpack("<IIIi", f.read(16))
            if version != 1:
                raise RuntimeError(f"不支持的 mbk 版本 {version}")
            self.names = []
            self.phys = np.zeros(nb, dtype=np.uint8)
            self.parent = np.zeros(nb, dtype=np.int32)
            self.rest = np.zeros((nb, 3), dtype=np.float64)
            for i in range(nb):
                (n,) = struct.unpack("<I", f.read(4))
                self.names.append(f.read(n).decode("utf-8", "replace"))
                self.phys[i] = f.read(1)[0]
                (self.parent[i],) = struct.unpack("<i", f.read(4))
                self.rest[i] = struct.unpack("<3f", f.read(12))
            data = np.frombuffer(f.read(), dtype=np.float32)
        if data.size != nb * nf * 7:
            raise RuntimeError("mbk 文件不完整")
        self.frames = data.reshape(nf, nb, 7).astype(np.float64)
        self.first_frame = first
        self.index = {n: i for i, n in enumerate(self.names)}


# --------------------------------------------------------------------------- #
# vectorised math helpers
# --------------------------------------------------------------------------- #
def quat_to_mat(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    m = np.empty(q.shape[:-1] + (3, 3))
    m[..., 0, 0] = 1 - 2 * (y * y + z * z)
    m[..., 0, 1] = 2 * (x * y - z * w)
    m[..., 0, 2] = 2 * (x * z + y * w)
    m[..., 1, 0] = 2 * (x * y + z * w)
    m[..., 1, 1] = 1 - 2 * (x * x + z * z)
    m[..., 1, 2] = 2 * (y * z - x * w)
    m[..., 2, 0] = 2 * (x * z - y * w)
    m[..., 2, 1] = 2 * (y * z + x * w)
    m[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return m


def mat_to_quat(m):
    m00, m01, m02 = m[..., 0, 0], m[..., 0, 1], m[..., 0, 2]
    m10, m11, m12 = m[..., 1, 0], m[..., 1, 1], m[..., 1, 2]
    m20, m21, m22 = m[..., 2, 0], m[..., 2, 1], m[..., 2, 2]
    tr = m00 + m11 + m22

    def safe(v):
        return np.sqrt(np.maximum(v, 1e-12)) * 2.0

    s0 = safe(tr + 1.0)
    q0 = np.stack([0.25 * s0, (m21 - m12) / s0, (m02 - m20) / s0, (m10 - m01) / s0], -1)
    s1 = safe(1.0 + m00 - m11 - m22)
    q1 = np.stack([(m21 - m12) / s1, 0.25 * s1, (m01 + m10) / s1, (m02 + m20) / s1], -1)
    s2 = safe(1.0 + m11 - m00 - m22)
    q2 = np.stack([(m02 - m20) / s2, (m01 + m10) / s2, 0.25 * s2, (m12 + m21) / s2], -1)
    s3 = safe(1.0 + m22 - m00 - m11)
    q3 = np.stack([(m10 - m01) / s3, (m02 + m20) / s3, (m12 + m21) / s3, 0.25 * s3], -1)

    c0 = tr > 0
    c1 = (~c0) & (m00 > m11) & (m00 > m22)
    c2 = (~c0) & (~c1) & (m11 > m22)
    q = np.where(c0[..., None], q0, np.where(c1[..., None], q1, np.where(c2[..., None], q2, q3)))
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def make_continuous(q):
    """q: (F, K, 4). Flip signs so consecutive frames stay on the same hemisphere."""
    for f in range(1, q.shape[0]):
        d = np.sum(q[f] * q[f - 1], axis=-1)
        q[f][d < 0] *= -1
    return q


def rigid_inv(m):
    """Inverse of rigid transforms (rotation + translation, no scale): much cheaper than np.linalg.inv."""
    out = np.zeros_like(m)
    rt = np.swapaxes(m[..., :3, :3], -1, -2)
    out[..., :3, :3] = rt
    out[..., :3, 3] = -np.einsum("...ij,...j->...i", rt, m[..., :3, 3])
    out[..., 3, 3] = 1.0
    return out


def to_np(mat):
    return np.array([list(row) for row in mat], dtype=np.float64)


# --------------------------------------------------------------------------- #
# action helpers (Blender 4.4+ slotted actions)
# --------------------------------------------------------------------------- #
def get_channelbag(arm):
    from bpy_extras import anim_utils

    ad = arm.animation_data or arm.animation_data_create()
    action = ad.action
    if action is None:
        action = bpy.data.actions.new(arm.name)
        ad.action = action
    slot = ad.action_slot
    if slot is None:
        slot = action.slots.new(id_type="OBJECT", name=arm.name)
        ad.action_slot = slot
    return anim_utils.action_ensure_channelbag_for_slot(action, slot)


def write_curve(cb, data_path, index, group, xs, ys):
    fc = cb.fcurves.find(data_path, index=index)
    if fc is not None:
        cb.fcurves.remove(fc)
    fc = cb.fcurves.new(data_path, index=index)
    fc.group = group
    n = len(xs)
    fc.keyframe_points.add(n)
    co = np.empty(n * 2, dtype=np.float32)
    co[0::2] = xs
    co[1::2] = ys
    fc.keyframe_points.foreach_set("co", co)
    # Keys are left as Bezier (Blender's default): with one key per frame the curve passes
    # through every sample, and sub-frames (time-stretched 60fps renders) come out smoother
    # than linear. Skipping the per-key interpolation pass also saves ~15% write time.
    fc.update()


def write_curve_range(cb, data_path, index, group, xs, ys):
    """Like write_curve, but keys outside [xs[0], xs[-1]] already on the curve are kept
    (writing into the motion action: hand-keyed frames before / after the bake stay)."""
    fc = cb.fcurves.find(data_path, index=index)
    if fc is None or not len(fc.keyframe_points):
        write_curve(cb, data_path, index, group, xs, ys)
        return
    kp = fc.keyframe_points
    n, m = len(kp), len(xs)
    old_x = np.empty(n * 2, dtype=np.float32)
    kp.foreach_get("co", old_x)
    old_x = old_x[0::2]
    keep = (old_x < xs[0] - 1e-3) | (old_x > xs[-1] + 1e-3)
    k = int(keep.sum())
    # (attribute, numbers per key, type, value for new keys)
    attrs = (("co", 2, np.float32, None), ("handle_left", 2, np.float32, None), ("handle_right", 2, np.float32, None),
             ("interpolation", 1, np.int32, BEZIER_ID), ("handle_left_type", 1, np.int32, AUTO_CLAMPED_ID),
             ("handle_right_type", 1, np.int32, AUTO_CLAMPED_ID), ("easing", 1, np.int32, EASING_ID),
             ("amplitude", 1, np.float32, 0.0), ("period", 1, np.float32, 0.0), ("back", 1, np.float32, 1.70158))
    new_co = np.column_stack([xs, ys]).astype(np.float32)
    data = []
    for name, w, t, value in attrs:
        a = np.empty(n * w, dtype=t)
        kp.foreach_get(name, a)
        new = new_co if value is None else np.full((m, 1), value, dtype=t)
        data.append((name, np.concatenate([a.reshape(n, w)[keep], new])))
    o = np.argsort(data[0][1][:, 0], kind="stable")
    kp.clear()
    kp.add(k + m)
    for name, a in data:
        kp.foreach_set(name, a[o].ravel())
    fc.mute = False   # the physics lives here now
    fc.update()


def _enum_id(prop, item):
    return bpy.types.Keyframe.bl_rna.properties[prop].enum_items[item].value


AUTO_CLAMPED_ID = _enum_id("handle_left_type", "AUTO_CLAMPED")
EASING_ID = _enum_id("easing", "AUTO")
BEZIER_ID = _enum_id("interpolation", "BEZIER")


# --------------------------------------------------------------------------- #
# model helpers
# --------------------------------------------------------------------------- #
def find_mmd_root(obj):
    while obj is not None and getattr(obj, "mmd_type", "") != "ROOT":
        obj = obj.parent
    return obj


def scene_models(scene):
    """(root, armature) of every MMD Tools model in the scene."""
    out = []
    for ob in scene.objects:
        if getattr(ob, "mmd_type", "") != "ROOT":
            continue
        arm = next((c for c in ob.children if c.type == "ARMATURE"), None)
        if arm is not None:
            out.append((ob, arm))
    return out


def find_armature(context):
    obj = context.active_object
    if obj is None:
        return None, None
    if obj.type == "ARMATURE":
        return find_mmd_root(obj), obj
    root = find_mmd_root(obj)
    if root is not None:
        for c in root.children:
            if c.type == "ARMATURE":
                return root, c
    if obj.parent is not None and obj.parent.type == "ARMATURE":
        return find_mmd_root(obj.parent), obj.parent
    return None, None


def mmd_name(pb):
    mb = getattr(pb, "mmd_bone", None)
    nj = getattr(mb, "name_j", "") if mb is not None else ""
    return nj or pb.name


def detect_frame_offset(arm, scene):
    ad = arm.animation_data
    action = ad.action if ad else None
    if action is not None:
        try:
            lo, _ = action.frame_range
            return int(round(lo))
        except Exception:
            pass
    return scene.frame_current


# --------------------------------------------------------------------------- #
# core: apply baked data
# --------------------------------------------------------------------------- #
def apply_bake(arm, data, frame_offset, report, pose_path=None, to_action=False, step=1):
    """pose_path: the pose file sampled from Blender for this bake (Blender action input), used for
    parent bones that exist only in Blender (e.g. bones added for a control rig).
    to_action: write the keys into the motion action instead of the NLA physics layer.
    step: one key every `step` frames (the last frame is always keyed)."""
    pbones = arm.pose.bones
    bones = arm.data.bones

    # map Blender bones -> mbk indices
    bl2idx = {}
    for pb in pbones:
        i = data.index.get(mmd_name(pb))
        if i is None:
            i = data.index.get(pb.name)
        if i is not None:
            bl2idx[pb.name] = i
    if not bl2idx:
        raise RuntimeError("骨骼名一个都对不上，PMX 是不是选错了？")

    # scale (Blender units per MMD unit), least squares on rest heads
    names = list(bl2idx.keys())
    b = np.array([tuple(bones[n].head_local) for n in names])
    m = data.rest[[bl2idx[n] for n in names]]
    bc, mc = b - b.mean(0), m - m.mean(0)
    denom = float(np.sum(mc * mc))
    scale = float(np.sum(bc * mc) / denom) if denom > 0 else 0.08
    resid = float(np.sqrt(np.mean(np.sum((bc - mc * scale) ** 2, axis=1)))) / max(abs(scale), 1e-9)
    if scale <= 0 or resid > 0.5:
        report({"WARNING"}, f"模型和 PMX 的骨骼位置不太吻合（比例 {scale:.4f}，误差 {resid:.2f}），结果可能不对")

    targets = [n for n in names if data.phys[bl2idx[n]] != 0]
    if not targets:
        raise RuntimeError("这个模型没有物理骨骼")

    nf = data.frames.shape[0]
    xs = (np.arange(nf) + data.first_frame + frame_offset).astype(np.float32)

    # bones whose pose we need: targets + their Blender parents
    need = set(targets)
    for n in targets:
        p = bones[n].parent
        if p is not None:
            need.add(p.name)
    need = sorted(need)
    col = {n: k for k, n in enumerate(need)}

    def pmx_pose(i, rest_m):
        S = np.zeros((nf, 4, 4))
        S[:, :3, :3] = quat_to_mat(data.frames[:, i, 0:4])
        S[:, :3, 3] = data.frames[:, i, 4:7] * scale
        S[:, 3, 3] = 1.0
        return S @ rest_m

    rest = np.stack([to_np(bones[n].matrix_local) for n in need])  # (K,4,4)
    pose = np.empty((nf, len(need), 4, 4))
    extra = []   # parents that are not in the PMX
    for k, n in enumerate(need):
        if k % 25 == 0:
            yield ("prep", k, len(need) * 2)
        i = bl2idx.get(n)
        if i is None:
            extra.append(k)
            continue
        pose[:, k] = pmx_pose(i, rest[k])

    if extra:
        # 1) the pose sampled from Blender has every bone, these included
        sampled = {}
        if pose_path:
            try:
                sampled = pose_input.read_pose_bones(pose_path, [mmd_name(pbones[need[k]]) for k in extra],
                                                     data.first_frame, nf)
            except Exception as e:
                print("[CheryStage mmd_bake] pose file:", e)
        for k in extra:
            n = need[k]
            S = sampled.get(mmd_name(pbones[n]))
            if S is not None:
                pose[:, k] = S @ rest[k]
                continue
            # 2) follow the nearest ancestor that is in the PMX, keeping the rest offset to it
            a = bones[n].parent
            while a is not None and a.name not in bl2idx:
                a = a.parent
            if a is None:
                pose[:, k] = rest[k]
                continue
            rest_a = to_np(a.matrix_local)
            pose[:, k] = pmx_pose(bl2idx[a.name], rest_a) @ (rigid_inv(rest_a) @ rest[k])

    tk = np.array([col[n] for n in targets])
    pose_t = pose[:, tk]  # (F,T,4,4)
    basis = np.empty_like(pose_t)
    rest_inv = rigid_inv(rest)
    pose_inv = {}
    for j, n in enumerate(targets):
        if j % 25 == 0:
            yield ("prep", len(need) + j * len(need) // max(1, len(targets)), len(need) * 2)
        p = bones[n].parent
        if p is None:
            basis[:, j] = rest_inv[col[n]] @ pose_t[:, j]
        else:
            pk = col[p.name]
            if pk not in pose_inv:
                pose_inv[pk] = rigid_inv(pose[:, pk])
            rel_inv = rest_inv[col[n]] @ rest[pk]          # (rest_p^-1 rest_n)^-1
            basis[:, j] = rel_inv @ pose_inv[pk] @ pose_t[:, j]
    del pose, pose_inv

    loc = basis[..., :3, 3]
    quat = make_continuous(mat_to_quat(basis[..., :3, :3]))
    del basis

    if step > 1:   # sparser keys: every step-th frame plus the last one
        sel = np.arange(0, nf, step)
        if sel[-1] != nf - 1:
            sel = np.append(sel, nf - 1)
        xs, loc, quat = xs[sel], loc[sel], quat[sel]

    layers.exit_tweak(arm)   # strips cannot change while a layer is being edited
    if to_action:
        # straight into the motion action; a physics layer would sit on top of it, so it goes
        if layers.find_track(arm) is not None:
            layers.delete_physics_layer(arm)
        cb = get_channelbag(arm)
        write = write_curve_range
    else:
        # physics goes to its own NLA layer; the motion action is never modified
        act, slot, cb = layers.prepare_physics_action(arm)
        write = write_curve
    for j, n in enumerate(targets):
        if j % 4 == 0:
            yield ("write", j, len(targets))
        pb = pbones[n]
        if pb.rotation_mode != "QUATERNION":
            pb.rotation_mode = "QUATERNION"
        grp = cb.groups.get(n) if hasattr(cb.groups, "get") else None
        if grp is None:
            grp = next((g for g in cb.groups if g.name == n), None) or cb.groups.new(n)
        # drop stale euler/axis-angle curves for this bone
        for dp in (f'pose.bones["{n}"].rotation_euler', f'pose.bones["{n}"].rotation_axis_angle'):
            for ax in range(4):
                fc = cb.fcurves.find(dp, index=ax)
                if fc is not None:
                    cb.fcurves.remove(fc)
        for ax in range(3):
            write(cb, f'pose.bones["{n}"].location', ax, grp, xs, loc[:, j, ax])
        for ax in range(4):
            write(cb, f'pose.bones["{n}"].rotation_quaternion', ax, grp, xs, quat[:, j, ax])

    muted = 0 if to_action else layers.finish_physics_layer(arm, act, slot, set(targets))
    yield ("done", (len(targets), scale, int(xs[0]), int(xs[-1]), muted), None)


# --------------------------------------------------------------------------- #
# UI / operator
# --------------------------------------------------------------------------- #
class CheryMMDBakeSettings(bpy.types.PropertyGroup):
    tab: EnumProperty(
        name="页签",
        items=[("SINGLE", "单人", "单个模型的物理烘焙", "USER", 0),
               ("SCENE", "场景", "多个模型、场景碰撞体一起烘焙", "SCENE_DATA", 1)],
        default="SINGLE")
    quality: EnumProperty(
        name="质量",
        items=[("CLASSIC", "经典", "纯 MMD 式物理，与 1.9.0 及更早版本的默认一致：摆动最大，动作很快时容易穿模、甩飞"),
               ("STANDARD", "标准", "适合大多数动作"),
               ("INTENSE", "高烈度", "动作很快、很剧烈时用：穿模和甩飞更少，烘焙时间更长（实测约 2.5 倍）"),
               ("CUSTOM", "自定义", "自己调整物理步频、平滑、跟随和迭代")],
        default="STANDARD")
    inter_model: BoolProperty(name="模型之间碰撞", default=False,
                              description="不同模型的刚体互相碰撞（双人舞身体贴近时可能把头发、裙子挤爆，默认关闭）")
    use_ground: BoolProperty(name="默认地面", default=True,
                             description="在 Blender 世界 Z=0 处放一个无限大的地面")
    source: EnumProperty(
        name="动作来源",
        items=[("BLENDER", "Blender 动作", "按 Blender 里当前的动作烘焙（包括手 K 的修改、IK、约束）"),
               ("VMD", "VMD 文件", "按原始 VMD 文件烘焙（更快，但看不到 Blender 里的修改）")],
        default="BLENDER")
    auto_offset: BoolProperty(name="自动对齐帧", default=True,
                              description="按骨架现有动作的起始帧对齐；没有动作时用当前帧")
    frame_offset: IntProperty(name="帧偏移", default=0,
                              description="Blender 帧 = VMD 帧 + 偏移")
    warmup: IntProperty(name="预热过渡帧", default=60, min=1, max=600,
                        description="从初始姿势过渡到第一帧姿势所用的帧数")
    settle: IntProperty(name="预热静置帧", default=60, min=0, max=600,
                        description="过渡后保持第一帧姿势让布料稳定的帧数")
    fps: FloatProperty(name="物理步频", default=120.0, min=30.0, max=1000.0,
                       description="物理内部每秒步数，越高越稳越慢")
    write_mode: EnumProperty(
        name="写入",
        items=[("LAYER", "物理层", "写入独立的 NLA 物理层，原动作不变，可开关、可删除、可加调整层"),
               ("ACTION", "动作", "直接写成原动作里的关键帧（替换烘焙范围内物理骨骼的关键帧，范围外的保留）")],
        default="LAYER")
    key_step: IntProperty(name="帧步长", default=1, min=1, max=30,
                          description="每隔几帧打一个关键帧（1 = 每帧；最后一帧总会打）。"
                                      "步长越大越方便手调，但快速摆动的细节会被抹平")
    follow: FloatProperty(
        name="跟随身体", default=0.5, min=0.0, max=1.0, subtype="FACTOR",
        description="头发、裙子等物理链每个子步直接跟随它所挂的身体部位移动的比例。"
                    "快速转身、跳跃时更不容易被甩飞、拧成一团；越大越稳但摆动越少，0 = 不跟随")
    iterations: IntProperty(
        name="求解迭代", default=20, min=5, max=200,
        description="关节求解的迭代次数，越高关节越不容易被拉过角度限制，烘焙越慢（Bullet 默认 10）")
    smooth_motion: BoolProperty(
        name="高速动作平滑", default=True,
        description="跟随骨骼的刚体在每帧的物理子步之间平滑移动，而不是在帧开始时一步跳到位。"
                    "动作很快时可减少裙子、头发穿进身体")
    smooth_weight: FloatProperty(
        name="去抖", default=0.6, min=0.0, max=0.85, subtype="FACTOR",
        description="烘焙完成后对物理骨做时域低通，压掉逐帧抖动（头发、裙摆的高频颤动）。"
                    "不占解算时间。实测 0.5：抖动 p99 降 73%、轨迹均值偏移 1.2 mm；"
                    "0 = 关闭（要历史原样时选它）")
    joint_boost: IntProperty(
        name="关节迭代", default=20, min=0, max=60,
        description="每个关节额外求解的次数。MMD 的 6DOF 关节靠这个才收敛——实测 0→20："
                    "角度超限 17.1°→7.7°、抖动 p99 降 33%，烘焙慢 12%；"
                    "再往上（30/40/60）收益递减而耗时近似线性。0 = 旧版行为")
    threads: IntProperty(name="物理线程数", default=4, min=1, max=4,
                         description="4 = 默认，实测快 1.7 倍（1.70→1.00 s），且每帧抖动更低（p99 52→35 mm）；"
                                     "1 = 与旧版逐位一致（想要历史完全复现时选它）。"
                                     "多线程会改变 island 分批，轨迹与单线程不同（均值约 3 cm）；8 线程反而更慢，已上限 4")
    use_range: BoolProperty(name="指定帧范围", default=False,
                            description="Blender 动作：默认用场景帧范围；VMD：默认用整个 VMD")
    start: IntProperty(name="起始帧", default=0, min=0)
    end: IntProperty(name="结束帧", default=1000, min=0)
    keep_mbk: BoolProperty(name="保留中间文件", default=False)
    use_fields: BoolProperty(name="力场", default=True,
                             description="场景里的力场（风、力、涡流、湍流）作用于物理刚体；"
                                         "刚体世界的效果器权重同样生效")
    field_strength: FloatProperty(name="力场强度", default=1.0, min=0.0, soft_max=10.0,
                                  description="所有力场的强度倍率（1 = 按 Blender 中设置的强度）")


# quality -> (physics rate, smooth motion, follow, solver iterations)
QUALITY = {"CLASSIC": (120.0, False, 0.0, 10), "STANDARD": (120.0, True, 0.5, 20), "INTENSE": (480.0, True, 0.5, 20)}


def physics_params(s):
    return QUALITY.get(s.quality) or (s.fps, s.smooth_motion, s.follow, s.iterations)


def _migrate(scene):
    """Files saved before the quality presets: keep the physics settings the user had chosen."""
    s = getattr(scene, "chery_mmd_bake", None)
    if s is None or scene.library is not None:
        return
    if s.is_property_set("tab") and s.tab not in ("SINGLE", "SCENE"):   # the old settings tab
        s.tab = "SINGLE"
    if s.is_property_set("quality") or not any(
            s.is_property_set(p) for p in ("fps", "smooth_motion", "follow", "iterations")):
        return
    now = (s.fps, s.smooth_motion, s.follow, s.iterations)
    s.quality = next((q for q, v in QUALITY.items()
                      if v[1] == now[1] and all(abs(v[i] - now[i]) < 1e-4 for i in (0, 2, 3))), "CUSTOM")


@bpy.app.handlers.persistent
def _migrate_all(*_args):
    for sc in bpy.data.scenes:
        try:
            _migrate(sc)
        except Exception as e:
            print("[CheryStage mmd_bake] settings:", e)
    return None


class _Job:
    """State of the running bake (one at a time)."""
    running = False
    factor = 0.0
    text = ""
    last = None   # timings of the last finished bake, shown in the panel


def _fmt_s(sec):
    return f"{sec:.1f} s" if sec < 60 else f"{int(sec // 60)} 分 {sec % 60:.0f} 秒"


def _redraw_ui():
    wm = bpy.context.window_manager
    for win in wm.windows:
        for area in win.screen.areas:
            if area.type in {"VIEW_3D", "STATUSBAR"}:
                area.tag_redraw()


class CHERY_OT_mmd_bake(bpy.types.Operator):
    bl_idname = "chery.mmd_bake"
    bl_label = "烘焙物理"
    bl_description = "用外置 MMD 物理引擎烘焙，并把物理骨骼写成关键帧（Esc 取消）"
    bl_options = {"REGISTER", "UNDO"}

    scene_mode: BoolProperty(name="场景模式", default=False, options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        if _Job.running:
            return False
        return find_armature(context)[1] is not None or bool(scene_models(context.scene))

    # ---- progress helpers ----
    def _set(self, context, factor, text, phase=None, pv=0.0):
        """factor: overall 0..1 (status bar / cursor); phase + pv: HUD phase and its 0..1 progress."""
        _Job.factor = max(0.0, min(1.0, factor))
        _Job.text = text
        try:
            context.workspace.status_text_set(f"MMD 物理烘焙：{text}（{_Job.factor * 100:.0f}%）  Esc 取消")
        except Exception:
            pass
        context.window_manager.progress_update(int(_Job.factor * 1000))
        if phase is not None:
            progress_hud.set_phase(phase, text)
            progress_hud.update(pv, text)
        _redraw_ui()

    def _finish(self, context, cancelled=False, msg=None):
        progress_hud.finish(ok=not cancelled, text=msg or ("已取消" if cancelled else "完成"))
        wm = context.window_manager
        if self._timer is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None
        if self._proc is not None and self._proc.poll() is None:
            self._proc.kill()
        wm.progress_end()
        try:
            context.workspace.status_text_set(None)
        except Exception:
            pass
        if self._sampler is not None:
            self._sampler.close()   # restores modifiers / rigid body world / current frame
            self._sampler = None
        if self._fields is not None:
            self._fields.close()
            self._fields = None
        self._remove_tmp()
        shared_backend.release_bake(context)
        _Job.running = False
        _Job.text = ""
        _redraw_ui()
        return {"CANCELLED"} if cancelled else {"FINISHED"}

    def _remove_tmp(self):
        if self._settings.keep_mbk:
            return
        for f in [self._out, self._pose] + list(self._tmp):
            if f and os.path.isfile(f):
                try:
                    os.remove(f)
                except OSError:
                    pass

    def _reader(self):
        for raw in iter(self._proc.stdout.readline, b""):
            line = raw.decode("utf-8", "replace").strip()
            if line:
                if self._t_bake_start is None and line.startswith("PROGRESS "):
                    self._t_bake_start = time.time()   # warm-up done, per-frame physics starts
                self._lines.append(line)

    # ---- start ----
    def invoke(self, context, event):
        return self.execute(context)

    def _clean_rig(self, context, root):
        """Built MMD Tools physics would fight the bake (and moves the rigid bodies): clean it first.
        Returns False if it is still built."""
        if root is None or not getattr(root.mmd_root, "is_built", False):
            return True
        vl = context.view_layer
        active, selected, hidden = vl.objects.active, list(context.selected_objects), root.hide_get()
        mode = context.mode
        try:
            if active is not None and mode != "OBJECT":
                bpy.ops.object.mode_set(mode="OBJECT")
            for o in selected:
                o.select_set(False)
            root.hide_set(False)
            root.select_set(True)
            vl.objects.active = root      # MMD Tools works on the real active object
            bpy.ops.mmd_tools.clean_rig()
        except Exception as e:
            print("[CheryStage mmd_bake] clean_rig:", e)
        finally:
            try:
                root.select_set(False)
                root.hide_set(hidden)
                for o in selected:
                    o.select_set(True)
                vl.objects.active = active
                if active is not None and mode == "POSE":
                    bpy.ops.object.mode_set(mode="POSE")
            except Exception:
                pass
        if root.mmd_root.is_built:
            self.report({"ERROR"}, f"{root.name}：自动 Clean 物理失败，请先在 MMD Tools 里手动点 Clean")
            return False
        return True

    def _model_file(self, root, arm, path):
        """The model for mmdbake (Blender action input): built from the scene, or the PMX file if the
        scene has no rigid bodies for it. None (and an error) if there is neither.

        模型写出优先走烘焙专用快速 IR 投影（from_scene_bake -> write_model_from_ir），
        只保留 PMX 字段，不做完整 IR 的量化/校验；产物与旧 write_model() 逐字节一致。
        若快速路径失败，依次回退完整 IR、旧 write_model()，保证插件可用。
        """
        if scene_model.has_physics(root):
            written = False
            try:
                from ...shared import physics_ir_build as _ir_build
                _bake_model = _ir_build.from_scene_bake(root, arm)
                scene_model.write_model_from_ir(_bake_model, path)
                written = True
            except Exception as _fast_exc:
                import traceback
                traceback.print_exc()
                print("[mmd_bake] 快速 IR 烘焙模型失败，尝试完整 IR:", repr(_fast_exc))
            if not written:
                try:
                    from ...shared import physics_ir_build as _ir_build
                    _ir_model = _ir_build.from_scene(root, for_bake=True)
                    scene_model.write_model_from_ir(_ir_model, path)
                    written = True
                except Exception as _ir_exc:
                    traceback.print_exc()
                    print("[mmd_bake] IR 模型写入失败，回退旧 write_model:", repr(_ir_exc))
            if not written:
                scene_model.write_model(root, arm, path)
            self._tmp.append(path)
            return path
        pmx, _ = paths.autofill(root, arm)
        pmx = bpy.path.abspath(pmx) if pmx else ""
        if os.path.isfile(pmx):
            return pmx
        name = root.name if root is not None else arm.name
        self.report({"ERROR"}, f"{name}：场景里没有这个模型的物理刚体（导入时要勾选物理），也没找到 PMX 文件")
        return None

    def _common_args(self, s):
        fps, smooth, follow, iterations = physics_params(s)
        args = ["--warmup", str(s.warmup), "--settle", str(s.settle), "--fps", str(fps),
                "--follow", f"{follow:.3f}", "--iterations", str(iterations)]
        if s.threads > 1:
            args += ["--threads", str(s.threads)]
        if s.smooth_weight > 0.0:
            args += ["--smooth", f"{s.smooth_weight:.2f}"]
        # 总是传：0 要能压掉 CLI 的默认 20
        args += ["--boost", str(s.joint_boost)]
        if not smooth:
            args.append("--no-interp")
        return args

    def _execute_scene(self, context):
        s, scene = self._settings, context.scene
        models = [(r, a) for r, a in scene_models(scene) if r.mmd_bake_include]
        if not models:
            self.report({"ERROR"}, "场景里没有勾选参与烘焙的 MMD 模型")
            return None
        for root, _arm in models:
            if not self._clean_rig(context, root):
                return None
        f0, f1 = (s.start, max(s.start, s.end)) if s.use_range else (scene.frame_start, scene.frame_end)
        tmp = tempfile.gettempdir()
        stamp = int(time.time())
        pmxs = []
        for k, (root, arm) in enumerate(models):
            pmx = self._model_file(root, arm, os.path.join(tmp, f"mmdbake_{stamp}_{k}.pmx"))
            if pmx is None:
                return None
            pmxs.append(pmx)
        poses = [os.path.join(tmp, f"mmdbake_{stamp}_{k}.mbp") for k in range(len(models))]
        outs = [os.path.join(tmp, f"mmdbake_{stamp}_{k}.mbk") for k in range(len(models))]
        colliders = pose_input.scene_colliders(scene)
        coll = os.path.join(tmp, f"mmdbake_{stamp}.mbc") if colliders else None
        spec = os.path.join(tmp, f"mmdbake_{stamp}_scene.txt")
        lines = [f"model\t{pm}\t{po}\t{ou}" for pm, po, ou in zip(pmxs, poses, outs)]
        if coll:
            lines.append(f"colliders\t{coll}")
        fobs = pose_input.scene_fields(scene) if s.use_fields else []
        fpath = os.path.join(tmp, f"mmdbake_{stamp}.mbf") if fobs else None
        if fpath:
            lines.append(f"fields\t{fpath}")
            self._fields = pose_input.FieldWriter(scene, fobs, fpath, f1 - f0 + 1, f0, None, s.field_strength)
        lines.append(f"inter_model\t{1 if s.inter_model else 0}")
        lines.append(f"ground\t{1 if s.use_ground else 0}")
        with open(spec, "w", encoding="utf-8") as fh:
            fh.write("\n".join(lines) + "\n")
        scene_fps = scene.render.fps / (scene.render.fps_base or 1.0)
        self._args = [EXE_PATH, "--scene", spec] + self._common_args(s) + [
            "--dt", repr(1.0 / scene_fps), "--stream", str(os.getpid())]
        self._tmp += poses + outs + [spec] + ([coll] if coll else []) + ([fpath] if fpath else [])
        self._scene_arms = [a for _r, a in models]
        self._scene_outs = outs
        self._scene_poses = poses
        self._pose = poses[0]          # "from Blender" flag for offsets / timing
        self._sampler = pose_input.sample_scene(scene, self._scene_arms, colliders, f0, f1, poses, coll,
                                                fields=self._fields)
        self._sample_total = f1 - f0 + 1
        self.report({"INFO"}, f"场景烘焙：{len(models)} 个模型，{len(colliders)} 个碰撞体，{len(fobs)} 个力场")
        return True

    def _apply_scene(self):
        """Write every model's result into its own physics layer (one generator, progress across models)."""
        n = len(self._scene_arms)
        s = self._settings
        bones = muted = 0
        scale = f0 = f1 = 0
        for k, (arm, out, pose_file) in enumerate(zip(self._scene_arms, self._scene_outs, self._scene_poses)):
            for kind, a, b in apply_bake(arm, BakeData(out), 0, self.report, pose_path=pose_file,
                                         to_action=s.write_mode == "ACTION", step=s.key_step):
                if kind == "done":
                    nb_, scale, f0, f1, m_ = a
                    bones += nb_
                    muted += m_
                else:
                    yield (kind, k * max(1, b) + a, n * max(1, b))
        yield ("done", (bones, scale, f0, f1, muted), None)

    def execute(self, context):
        self._timer = None
        self._proc = None
        self._out = None
        self._pose = None
        self._sampler = None
        self._fields = None
        self._tmp = []
        self._scene_arms = None
        s = self._settings = context.scene.chery_mmd_bake
        if self.scene_mode:
            if not os.path.isfile(EXE_PATH):
                self.report({"ERROR"}, missing_baker_message())
                return {"CANCELLED"}
            if self._execute_scene(context) is None:
                self._remove_tmp()
                return {"CANCELLED"}
            self._root = self._arm = None
            return self._start_modal(context, from_blender=True)
        self._root, self._arm = find_armature(context)
        if self._arm is None:
            self.report({"ERROR"}, "先选中 MMD 模型")
            return {"CANCELLED"}
        from_blender = s.source == "BLENDER"
        if not os.path.isfile(EXE_PATH):
            self.report({"ERROR"}, missing_baker_message())
            return {"CANCELLED"}
        stamp = int(time.time())
        if not self._clean_rig(context, self._root):
            return {"CANCELLED"}
        if from_blender:
            vmd = "-"
            pmx = self._model_file(self._root, self._arm, os.path.join(tempfile.gettempdir(), f"mmdbake_{stamp}.pmx"))
            if pmx is None:
                return {"CANCELLED"}
        else:   # a VMD needs the model's IK and append transforms: those only come from the PMX
            pmx, vmd = paths.autofill(self._root, self._arm)
            pmx = bpy.path.abspath(pmx) if pmx else ""
            vmd = bpy.path.abspath(vmd) if vmd else ""
            if not os.path.isfile(pmx):
                self.report({"ERROR"}, "没找到 PMX 模型文件，请在面板里手动选择")
                return {"CANCELLED"}
            if not os.path.isfile(vmd):
                self.report({"ERROR"}, "没找到 VMD 动作文件，请在面板里手动选择")
                return {"CANCELLED"}

        self._out = os.path.join(tempfile.gettempdir(), f"mmdbake_{stamp}.mbk")
        args = [EXE_PATH, pmx, vmd, self._out] + self._common_args(s)
        scene = context.scene
        f0, f1 = (s.start, max(s.start, s.end)) if s.use_range else (scene.frame_start, scene.frame_end)
        fobs = pose_input.scene_fields(scene) if s.use_fields else []
        if fobs:
            fpath = os.path.join(tempfile.gettempdir(), f"mmdbake_{stamp}.mbf")
            args += ["--fields", fpath]
            self._tmp.append(fpath)
            if from_blender:   # sampled with the pose, frame by frame
                self._fields = pose_input.FieldWriter(scene, fobs, fpath, f1 - f0 + 1, f0, self._arm, s.field_strength)
            else:              # VMD: nothing is sampled per frame, fields as on the current frame
                pose_input.write_static_fields(scene, fobs, fpath, self._arm, s.field_strength)
        if from_blender:
            self._pose = os.path.join(tempfile.gettempdir(), f"mmdbake_{stamp}.mbp")
            scene_fps = scene.render.fps / (scene.render.fps_base or 1.0)
            # --stream: mmdbake starts while the poses are still being read and follows the file
            args += ["--pose", self._pose, "--dt", repr(1.0 / scene_fps), "--stream", str(os.getpid())]
            self._sampler = pose_input.sample_pose(scene, self._arm, f0, f1, self._pose, fields=self._fields)
            self._sample_total = f1 - f0 + 1
        elif s.use_range:
            args += ["--start", str(s.start), "--end", str(max(s.start, s.end))]
        self._args = args
        return self._start_modal(context, from_blender)

    def _start_modal(self, context, from_blender):
        self._lines = []
        self._t0 = time.time()
        self._t_sampled = self._t0
        self._t_proc = self._t0
        self._t_bake_start = None
        self._t_sim_end = None
        self._t_sim = 0.0
        self._gen = None
        self._phase = "sample" if from_blender else "sim"
        allowed, reason = shared_backend.claim_bake(context)
        if not allowed:
            self.report({"ERROR"}, reason)
            return {"CANCELLED"}
        _Job.running = True
        progress_hud.start(stream=from_blender)
        if not from_blender and not self._start_proc():
            return self._finish(context, cancelled=True, msg="无法运行烘焙程序")

        wm = context.window_manager
        wm.progress_begin(0, 1000)
        self._timer = wm.event_timer_add(0.01, window=context.window)  # no idle gaps between work slices
        wm.modal_handler_add(self)
        self._set(context, 0.0, "启动中")
        return {"RUNNING_MODAL"}

    def _start_proc(self):
        import threading

        self._t_proc = time.time()
        try:
            self._proc = subprocess.Popen(self._args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                          **shared_native.popen_kwargs())
        except OSError as e:
            self.report({"ERROR"}, f"无法运行 mmdbake：{e}")
            return False
        threading.Thread(target=self._reader, daemon=True).start()
        return True

    # ---- loop ----
    def modal(self, context, event):
        if event.type == "ESC":
            self.report({"WARNING"}, "已取消物理烘焙")
            return self._finish(context, cancelled=True, msg="已取消")
        if event.type != "TIMER":
            return {"PASS_THROUGH"}
        try:
            if self._phase == "sample":
                return self._tick_sample(context)
            if self._phase == "sim":
                return self._tick_sim(context)
            return self._tick_write(context)
        except Exception as e:
            self.report({"ERROR"}, f"写入关键帧失败：{e}")
            return self._finish(context, cancelled=True, msg="写入关键帧失败")

    # reading the action from Blender (Blender source only). mmdbake starts after the first chunk
    # is on disk and simulates while the rest is read (pipelined).
    def _tick_sample(self, context):
        if self._proc is not None and self._proc.poll() not in (None, 0):
            return self._tick_sim(context)   # baker failed early: report it
        deadline = time.time() + 0.05
        while time.time() < deadline:
            kind, a, b = next(self._sampler)
            if self._proc is None and not self._start_proc():
                return self._finish(context, cancelled=True, msg="无法运行烘焙程序")
            if kind == "sample":
                self._stream_progress(context, a, b)
            elif kind == "sampled":
                self._sampler = None
                self._t_sampled = time.time()
                self._phase = "sim"
                return {"RUNNING_MODAL"}
        return {"RUNNING_MODAL"}

    def _phys_state(self):
        """(frames simulated, frames total, (warm-up done, total) or None) from mmdbake's output."""
        for line in reversed(self._lines[-8:]):
            if line.startswith("PROGRESS "):
                a, b = line.split()[1].split("/")
                return int(a), int(b), None
            if line.startswith("WARMUP "):
                a, b = line.split()[1].split("/")
                return 0, 0, (int(a), int(b))
        return 0, 0, None

    def _stream_progress(self, context, read, total):
        """Blender source: reading and physics run together (buffer-bar HUD)."""
        done, _n, warm = self._phys_state()
        elapsed = time.time() - self._t0
        if read < total:
            text = f"读取动作并计算物理  {elapsed:.0f}s"
        elif warm:
            text = f"读取完成 · 物理预热中  {elapsed:.0f}s"
        else:
            text = f"读取完成 · 物理计算中  {elapsed:.0f}s"
        progress_hud.stream_update(read, done, total, warm=warm, text=text)
        pv = done / max(1, total)
        self._set(context, 0.70 * pv, f"已读取 {read}/{total} · 已计算 {done}/{total} 帧")

    # physics simulation (external process): 0% .. 70%
    def _tick_sim(self, context):
        last = self._lines[-1] if self._lines else ""
        elapsed = time.time() - self._t0
        if self._pose:
            self._stream_progress(context, self._sample_total, self._sample_total)
        elif last.startswith("WARMUP "):
            a, b = last.split()[1].split("/")
            base = 0.5 if self._pose else 0.0
            self._set(context, 0.05 * int(a) / max(1, int(b)), f"物理预热 {a}/{b} 帧  {elapsed:.0f}s",
                      0, base + (1 - base) * int(a) / max(1, int(b)))
        elif last.startswith("PROGRESS "):
            a, b = last.split()[1].split("/")
            self._set(context, 0.05 + 0.65 * int(a) / max(1, int(b)), f"物理计算 {a}/{b} 帧  {elapsed:.0f}s",
                      1, int(a) / max(1, int(b)))
        else:
            self._set(context, _Job.factor, f"加载模型和动作  {elapsed:.0f}s", 0, 0.5 if self._pose else 0.0)

        rc = self._proc.poll()
        if rc is None:
            return {"RUNNING_MODAL"}
        time.sleep(0.05)  # let the reader thread drain
        outs = self._scene_outs if self._scene_arms else [self._out]
        if rc != 0 or not all(os.path.isfile(o) for o in outs):
            msg = " | ".join(l for l in self._lines[-6:] if not l.startswith(("PROGRESS", "WARMUP")))
            self.report({"ERROR"}, f"物理烘焙失败（代码 {rc}）：{msg[-400:]}")
            return self._finish(context, cancelled=True, msg="物理计算失败")
        self._t_sim_end = time.time()
        self._t_sim = self._t_sim_end - self._t0

        s, arm = self._settings, self._arm
        if self._scene_arms:
            self._set(context, 0.70, "读取烘焙结果", 2, 0.0)
            self._gen = self._apply_scene()
            self._phase = "write"
            return {"RUNNING_MODAL"}
        self._set(context, 0.70, "读取烘焙结果", 2, 0.0)
        data = BakeData(self._out)
        if self._pose:
            self._offset = 0
        else:
            self._offset = detect_frame_offset(arm, context.scene) if s.auto_offset else s.frame_offset
        self._gen = apply_bake(arm, data, self._offset, self.report, pose_path=self._pose,
                               to_action=s.write_mode == "ACTION", step=s.key_step)
        self._phase = "write"
        return {"RUNNING_MODAL"}

    # keyframe writing inside Blender: 70% .. 100%, time-sliced so the UI stays alive
    def _tick_write(self, context):
        deadline = time.time() + 0.05  # ~20 fps HUD while writing, barely any idle time
        while time.time() < deadline:
            kind, a, b = next(self._gen)
            if kind == "prep":
                self._set(context, 0.70 + 0.10 * a / max(1, b), "计算骨骼姿势", 2, 0.25 * a / max(1, b))
            elif kind == "write":
                self._set(context, 0.80 + 0.20 * a / max(1, b), f"写入关键帧 {a}/{b} 根骨骼",
                          2, 0.25 + 0.75 * a / max(1, b))
            elif kind == "done":
                n, scale, f0, f1, muted = a
                if muted:
                    self.report({"INFO"}, f"原动作里有 {muted} 条物理骨骼的通道，已静音（删除物理层时会恢复）")
                s = self._settings
                if s.auto_offset and not self._pose:
                    s.frame_offset = self._offset
                context.view_layer.update()
                self._report_timing(n, f1 - f0 + 1, f0, f1, scale)
                return self._finish(context, msg=f"完成 · {n} 根物理骨骼 · {time.time() - self._t0:.1f}s")
        return {"RUNNING_MODAL"}

    def _report_timing(self, bones, frames, f0, f1, scale):
        t_end = time.time()
        bake_start = self._t_bake_start or self._t_sim_end
        sample = self._t_sampled - self._t0
        prep = bake_start - self._t_proc
        bake = self._t_sim_end - bake_start
        imp = t_end - self._t_sim_end
        total = t_end - self._t0
        _Job.last = dict(sample=sample, prep=prep, bake=bake, imp=imp, total=total, frames=frames, bones=bones,
                         source="Blender 动作" if self._pose else "VMD")
        lines = [
            "[CheryStage] MMD 物理烘焙完成（动作来源：" + _Job.last["source"] + "）",
        ] + ([f"  读取动作：{_fmt_s(sample)}（从 Blender 逐帧读取 {frames} 帧姿势，与物理计算同时进行）"]
             if self._pose else []) + [
            f"  准备阶段：{_fmt_s(prep)}（加载模型与动作、物理预热）",
            f"  烘焙阶段：{_fmt_s(bake)}（{frames} 帧物理计算" + ("，含等待读取动作）" if self._pose else "）"),
            f"  导入阶段：{_fmt_s(imp)}（写入 {bones} 根物理骨骼的关键帧）",
            f"  总计：{_fmt_s(total)}　Blender 帧 {f0}-{f1}，比例 {scale:.4f}",
        ]
        print("\n".join(lines))                       # system console
        for line in lines[1:]:                         # Info editor log
            self.report({"INFO"}, line.strip())
        # last report wins the status bar: keep it a one-line summary
        read = f"读取 {_fmt_s(sample)} · " if self._pose else ""
        self.report({"INFO"}, f"烘焙完成：{read}准备 {_fmt_s(prep)} · 烘焙 {_fmt_s(bake)} · 导入 {_fmt_s(imp)} · 总计 {_fmt_s(total)}")

    def cancel(self, context):
        self._finish(context, cancelled=True)


class CHERY_PT_mmd_bake(bpy.types.Panel):
    bl_label = "物理烘焙"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "MMD Studio"
    bl_order = 20

    def draw_header(self, context):
        self.layout.label(icon="PHYSICS")

    def draw(self, context):
        s = context.scene.chery_mmd_bake
        lay = self.layout
        if _Job.running:
            shown = progress_hud.current() if progress_hud.is_active() else _Job.factor
            col = lay.column()
            if hasattr(col, "progress"):
                col.progress(factor=shown, type="BAR", text=f"{progress_hud.phase_label()} · {_Job.text}  {shown * 100:.0f}%")
            else:
                col.label(text=f"{_Job.text}  {shown * 100:.0f}%", icon="TIME")
            col.label(text="按 Esc 取消", icon="CANCEL")
            return
        self._draw_single(context, lay, s)
        _draw_advanced(lay, s)

    def _draw_single(self, context, lay, s):
        root, arm = find_armature(context)
        if arm is None:
            lay.label(text="先选中 MMD 模型（根/骨架/网格均可）", icon="INFO")
            return
        lay.label(text=root.name if root is not None else arm.name, icon="ARMATURE_DATA")
        if not shared_native.find_baker():
            lay.label(text="烘焙器缺失，无法烘焙", icon="ERROR")
            lay.label(text=shared_native.missing_baker_hint(), icon="INFO")
        lay.row().prop(s, "source", expand=True)
        vmd = s.source == "VMD"
        if vmd or not scene_model.has_physics(root):
            owner = paths.model_owner(root, arm)
            if not owner.mmd_bake_pmx or not owner.mmd_bake_vmd:
                ad = arm.animation_data
                _schedule_autofill(owner.name, ad.action.name if ad and ad.action else "")
            col = lay.column(align=True)
            if not vmd:
                col.label(text="场景里没有这个模型的刚体，改用 PMX 文件", icon="INFO")
            col.prop(owner, "mmd_bake_pmx")
            if vmd:
                col.prop(owner, "mmd_bake_vmd")
            col.operator(CHERY_OT_mmd_detect_paths.bl_idname, icon="VIEWZOOM")
        _draw_common(context, lay, s, vmd)
        lay.operator(CHERY_OT_mmd_bake.bl_idname, icon="PHYSICS").scene_mode = False
        _draw_layers(lay, arm)


def _draw_common(context, lay, s, vmd):
    """What every bake needs: quality, frame range, output (and force fields if there are any)."""
    lay.prop(s, "quality")
    if s.quality == "CUSTOM":
        col = lay.column(align=True)
        col.prop(s, "fps")
        col.prop(s, "follow", slider=True)
        col.prop(s, "iterations")
        col.prop(s, "smooth_motion")
    lay.prop(s, "smooth_weight", slider=True)
    row = lay.row(align=True)
    row.prop(s, "use_range", text="" if s.use_range else (
        "指定帧范围（默认整个 VMD）" if vmd else
        f"指定帧范围（默认 {context.scene.frame_start} – {context.scene.frame_end}）"))
    if s.use_range:
        row.prop(s, "start")
        row.prop(s, "end")
    row = lay.row(align=True)
    row.prop(s, "write_mode", text="")
    row.prop(s, "key_step")
    obs = pose_input.scene_fields(context.scene)
    if obs:
        row = lay.row(align=True)
        row.prop(s, "use_fields", text=f"力场（{len(obs)}）", icon="FORCE_WIND")
        if s.use_fields:
            row.prop(s, "field_strength", text="强度")
            if vmd:
                lay.label(text="VMD：力场固定为当前帧的状态", icon="INFO")


def _draw_advanced(lay, s):
    header, body = lay.panel("CHERY_mmd_bake_advanced", default_closed=True)
    header.label(text="高级")
    if body is None:
        return
    col = body.column(align=True)
    col.prop(s, "warmup")
    col.prop(s, "settle")
    col.prop(s, "threads")
    col.prop(s, "joint_boost")
    if s.source == "VMD" and s.tab == "SINGLE":
        row = body.row()
        row.prop(s, "auto_offset")
        sub = row.row()
        sub.enabled = not s.auto_offset
        sub.prop(s, "frame_offset")
    if s.keep_mbk:   # debug option, set from Python; shown only so it can be switched off again
        body.prop(s, "keep_mbk")
        body.label(text="中间文件保存在 %TEMP%\\mmdbake_*，不会自动删除", icon="INFO")


def _draw_layers(lay, arm):
    """Physics / adjust layer rows; nothing until there is a layer."""
    tr, atr = layers.find_track(arm), layers.find_adjust_track(arm)
    if tr is None and atr is None:
        return
    box = lay.box()
    if atr is None:
        box.operator(CHERY_OT_mmd_adjust.bl_idname, text="新建调整层", icon="ADD").mode = "CREATE"
    else:
        row = box.row(align=True)
        row.operator(CHERY_OT_mmd_adjust.bl_idname, text="", emboss=False,
                     icon="CHECKBOX_DEHLT" if atr.mute else "CHECKBOX_HLT").mode = "TOGGLE"
        row.label(text=f"调整层（{layers.adjust_key_count(arm)} 帧）")
        if layers.is_editing_adjust(arm):
            row.operator(CHERY_OT_mmd_adjust.bl_idname, text="完成编辑", icon="CHECKMARK", depress=True).mode = "DONE"
        else:
            row.operator(CHERY_OT_mmd_adjust.bl_idname, text="编辑", icon="KEYINGSET").mode = "EDIT"
        row.operator(CHERY_OT_mmd_adjust_delete.bl_idname, text="", icon="TRASH")
    if tr is not None:
        row = box.row(align=True)
        row.operator(CHERY_OT_mmd_layer_toggle.bl_idname, text="", emboss=False,
                     icon="CHECKBOX_DEHLT" if tr.mute else "CHECKBOX_HLT")
        row.label(text="物理层")
        row.operator(CHERY_OT_mmd_layer_delete.bl_idname, text="", icon="TRASH")


class CHERY_OT_mmd_layer_toggle(bpy.types.Operator):
    bl_idname = "chery.mmd_layer_toggle"
    bl_label = "开关物理层"
    bl_description = "打开或关闭物理层（关闭后裙子等物理骨骼回到原动作 / 静止姿势）"
    bl_options = {"REGISTER", "UNDO"}

    arm_name: StringProperty(options={"HIDDEN", "SKIP_SAVE"})

    def execute(self, context):
        arm = bpy.data.objects.get(self.arm_name) if self.arm_name else find_armature(context)[1]
        tr = layers.find_track(arm) if arm is not None else None
        if tr is None:
            return {"CANCELLED"}
        layers.set_physics_enabled(arm, tr.mute)
        return {"FINISHED"}


class CHERY_OT_mmd_layer_delete(bpy.types.Operator):
    bl_idname = "chery.mmd_layer_delete"
    bl_label = "删除物理层"
    bl_description = "删除物理层（NLA 轨道和烘焙的物理动作），并恢复原动作里被静音的通道"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        arm = find_armature(context)[1]
        return arm is not None and layers.find_track(arm) is not None

    def invoke(self, context, event):
        return context.window_manager.invoke_confirm(self, event)

    def execute(self, context):
        layers.delete_physics_layer(find_armature(context)[1])
        self.report({"INFO"}, "已删除物理层")
        return {"FINISHED"}


class CHERY_OT_mmd_adjust(bpy.types.Operator):
    bl_idname = "chery.mmd_adjust"
    bl_label = "调整层"
    bl_description = "在物理层上方的调整层里 K 帧修正物理效果"
    bl_options = {"REGISTER", "UNDO"}

    mode: EnumProperty(items=[("CREATE", "新建", "在物理层上方新建调整层"),
                              ("EDIT", "编辑", "进入调整层编辑：K 的帧写进调整层，物理层不变"),
                              ("DONE", "完成", "退出调整层编辑"),
                              ("TOGGLE", "开关", "打开或关闭调整层")],
                       options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def description(cls, context, props):
        return {"CREATE": "在物理层上方新建调整层：少量关键帧修正物理效果，不用改逐帧的物理关键帧",
                "EDIT": "进入调整层编辑：之后 K 的帧写进调整层（时间线上只显示调整层的关键帧）",
                "DONE": "退出调整层编辑，回到原来的动作",
                "TOGGLE": "打开或关闭调整层"}.get(props.mode, cls.bl_description)

    @classmethod
    def poll(cls, context):
        return find_armature(context)[1] is not None and not _Job.running

    def execute(self, context):
        arm = find_armature(context)[1]
        if self.mode == "CREATE":
            if layers.find_track(arm) is None:
                self.report({"ERROR"}, "先烘焙物理，再新建调整层")
                return {"CANCELLED"}
            layers.build_adjust_track(arm)
            self.mode = "EDIT"
        if self.mode == "EDIT":
            if not layers.edit_adjust_layer(arm, True):
                self.report({"ERROR"}, "无法进入调整层编辑（NLA 中是否有其他层正在编辑？）")
                return {"CANCELLED"}
            self._pose_mode(context, arm)
            self.report({"INFO"}, "正在编辑调整层：给物理骨骼 K 帧即可")
        elif self.mode == "DONE":
            layers.edit_adjust_layer(arm, False)
        elif self.mode == "TOGGLE":
            tr = layers.find_adjust_track(arm)
            if tr is not None:
                layers.set_adjust_enabled(arm, tr.mute)
        _redraw_ui()
        return {"FINISHED"}

    @staticmethod
    def _pose_mode(context, arm):
        if context.mode == "POSE" and context.active_object == arm:
            return
        try:
            if context.mode != "OBJECT":
                bpy.ops.object.mode_set(mode="OBJECT")
            for o in context.selected_objects:
                o.select_set(False)
            arm.select_set(True)
            context.view_layer.objects.active = arm
            bpy.ops.object.mode_set(mode="POSE")
        except Exception:
            pass


class CHERY_OT_mmd_adjust_delete(bpy.types.Operator):
    bl_idname = "chery.mmd_adjust_delete"
    bl_label = "删除调整层"
    bl_description = "删除调整层和其中的所有关键帧，物理层不受影响"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        arm = find_armature(context)[1]
        return arm is not None and layers.find_adjust_track(arm) is not None

    def invoke(self, context, event):
        return context.window_manager.invoke_confirm(self, event)

    def execute(self, context):
        layers.delete_adjust_layer(find_armature(context)[1])
        self.report({"INFO"}, "已删除调整层")
        return {"FINISHED"}


_autofill_tried = set()


def _schedule_autofill(obj_name, action_name=""):
    """Panels may not write data while drawing, so detect paths from a timer.
    Retried whenever the model's action changes (e.g. after importing a VMD)."""
    key = (obj_name, action_name)
    if key in _autofill_tried:
        return
    _autofill_tried.add(key)

    def run():
        obj = bpy.data.objects.get(obj_name)
        if obj is not None:
            root = paths.find_mmd_root(obj)
            arm = None
            if root is not None:
                arm = next((c for c in root.children if c.type == "ARMATURE"), None)
            elif obj.type == "ARMATURE":
                arm = obj
            try:
                paths.autofill(root, arm)
            except Exception as e:
                print("[CheryStage mmd_bake] autofill failed:", e)
            _redraw_ui()
        return None

    bpy.app.timers.register(run, first_interval=0.01)


class CHERY_OT_mmd_detect_paths(bpy.types.Operator):
    bl_idname = "chery.mmd_detect_paths"
    bl_label = "重新检测路径"
    bl_description = "根据模型贴图位置和导入的动作名，重新查找 PMX 和 VMD"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return find_armature(context)[1] is not None

    def execute(self, context):
        root, arm = find_armature(context)
        pmx, vmd = paths.autofill(root, arm, force=True)
        self.report({"INFO"}, f"PMX：{pmx or '未找到'}；VMD：{vmd or '未找到'}")
        return {"FINISHED"}


classes = (CheryMMDBakeSettings, CHERY_OT_mmd_bake, CHERY_OT_mmd_detect_paths,
           CHERY_OT_mmd_layer_toggle, CHERY_OT_mmd_layer_delete, CHERY_OT_mmd_adjust,
           CHERY_OT_mmd_adjust_delete, CHERY_PT_mmd_bake)


def register():
    paths.register()
    for c in classes:
        bpy.utils.register_class(c)
    bpy.types.Scene.chery_mmd_bake = PointerProperty(type=CheryMMDBakeSettings)
    bpy.types.Object.mmd_bake_include = BoolProperty(name="参与烘焙", default=True,
                                                    description="场景烘焙时包含这个模型")
    bpy.app.handlers.load_post.append(_migrate_all)
    bpy.app.timers.register(_migrate_all, first_interval=0.0)   # the file that is already open


def unregister():
    progress_hud.stop()
    if _migrate_all in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_migrate_all)
    if bpy.app.timers.is_registered(_migrate_all):
        bpy.app.timers.unregister(_migrate_all)
    del bpy.types.Object.mmd_bake_include
    del bpy.types.Scene.chery_mmd_bake
    for c in reversed(classes):
        bpy.utils.unregister_class(c)
    paths.unregister()

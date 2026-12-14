# SPDX-License-Identifier: GPL-3.0-or-later
"""MMD Studio 统一物理中间表示（Physics IR）。

目的
----
把"物理数据"从 Blender 场景对象和 PMX 二进制里抽出来，定义成一种与后端无关的
规范形态。实时（pmx_bullet.dll）与烘焙（mmdbake/saba）两条路径都从同一份 IR
派生，避免现在"场景对象 -> ctypes 结构"与"场景对象 -> 临时 PMX"两套各自换算、
彼此漂移的问题。

坐标与单位约定（重要）
----------------------
IR 内部一律使用 **Blender root-local 空间**：右手系、Z-up、Blender 单位。
刚体/关节的规范变换存成 position + quaternion(xyzw)，与
realtime/physics/transforms.py 的 blender_matrix_to_pmx_transform() 输出一致
（该函数实际不做换轴）。

换轴/缩放不发生在 IR 内部，只在两个边界：
  * 导入（physics_ir_build.from_scene）：场景对象 -> IR
  * 导出 PMX（PhysicsModel.to_pmx_bytes）：IR -> PMX 2.0（左手 Y-up, MMD 单位）

为了让烘焙路径与旧实现逐位一致，适配层会把 PMX 约定的欧拉角预先写进
Rigid/Joint 的 pmx_rotation 字段；to_pmx_bytes 优先用它，缺省时才由 quaternion
现场换算（仅用于脱离 Blender 的测试）。这是唯一一处"同一数据两种表示"，且明确
标注了各自用途。

zone rule 与父子链修正属于"场景编辑意图"，在导入阶段就烘焙进 IR 的数值，
IR 本身不保留对 Blender 对象的引用。

版本与可复现
------------
IR_VERSION 每次字段语义变化都要 +1；from_binary() 拒绝不匹配的 magic/version。
digest() 给出规范化 JSON 的 sha256，作为 golden 基线：同一份 IR 无论经过
JSON 还是二进制往返，digest 必须逐位相同。

本模块只依赖 Python 标准库，可在 Blender 之外独立测试。
"""

import hashlib
import json
import math
import struct
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, NamedTuple, Optional, Tuple

IR_VERSION = 1
_MAGIC = b"PMIR"

# PMX 2.0 写出用预编译 struct：热路径里每个骨/刚体/关节都会重复 pack，
# 避免每次重新解析格式串。布局与旧 scene_model.write_model() 完全一致。
_ST_VERSION = struct.Struct("<f")
_ST_HEADER = struct.Struct("<B8B")
_ST_I = struct.Struct("<i")
_ST_2I = struct.Struct("<2i")
_ST_ZERO4 = struct.Struct("<4i")
_ST_V3 = struct.Struct("<3f")
_ST_BONE_FLAGS = struct.Struct("<iiH3f")
_ST_RIGID_HEAD = struct.Struct("<iBHB")
_ST_RIGID_TAIL = struct.Struct("<5fB")
_ST_JOINT_HEAD = struct.Struct("<Bii")

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]
Mat4 = Tuple[float, ...]  # 16 个 float

POSE_SOURCE_SCENE = "scene"
POSE_SOURCE_PMX = "pmx"


# --------------------------------------------------------------------------- #
# 轻量烘焙视图
# --------------------------------------------------------------------------- #
class BakeBone(NamedTuple):
    """已换算成 PMX 坐标的骨骼，只保留写出所需字段。"""
    name: str
    parent_index: int
    head: Vec3


class BakeRigid(NamedTuple):
    """已换算成 PMX 坐标的刚体；掩码/type 均为烘焙侧原值。"""
    name: str
    bone_index: int
    collision_group: int
    collision_mask: int
    shape: int
    size: Vec3
    position: Vec3
    rotation: Vec3
    mass: float
    linear_damping: float
    angular_damping: float
    restitution: float
    friction: float
    mode: int


class BakeJoint(NamedTuple):
    """已换算成 PMX 坐标的关节限位与弹簧。"""
    name: str
    rigid_a: int
    rigid_b: int
    position: Vec3
    rotation: Vec3
    linear_lower: Vec3
    linear_upper: Vec3
    angular_lower: Vec3
    angular_upper: Vec3
    spring_linear: Vec3
    spring_angular: Vec3


class BakeModel:
    """烘焙专用的轻量 IR 投影。

    与 PhysicsModel 的区别：不保存实时矩阵、不做逐字段 float32 量化、不跑 check()，
    只保留 mmdbake 精简 PMX 需要的数值。用于把烘焙构造从“三趟 Python 工作”
    降回“一趟读取 + 一趟打包”。完整 IR 仍用于实时路径与回归验证。
    """
    __slots__ = ("name", "bones", "rigids", "joints")

    def __init__(self, name: str = "", bones=None, rigids=None, joints=None):
        self.name = name
        self.bones = list(bones or ())
        self.rigids = list(rigids or ())
        self.joints = list(joints or ())

    def to_pmx_bytes(self) -> bytes:
        return _write_pmx_records(self.name, self.bones, self.rigids, self.joints)


def _f32(value: Any) -> float:
    """量化为 float32：与二进制格式的内存表示一致，保证 JSON/二进制往返 digest 稳定。

    保留 IEEE-754 负零（-0.0），因为 PMX 旋转字段里它来自 `* -1.0`，
    与 +0.0 字节不同（0x80000000 vs 0x00000000），逐字节对比必须一致。
    """
    return struct.unpack("<f", struct.pack("<f", float(value)))[0]


def _v3(value: Any) -> Vec3:
    seq = tuple(_f32(x) for x in value)
    if len(seq) != 3:
        raise ValueError(f"expected 3 floats, got {len(seq)}")
    return seq  # type: ignore[return-value]


def _v4(value: Any) -> Quat:
    seq = tuple(_f32(x) for x in value)
    if len(seq) != 4:
        raise ValueError(f"expected 4 floats, got {len(seq)}")
    return seq  # type: ignore[return-value]


def _mat4(value: Any) -> Mat4:
    seq = tuple(_f32(x) for x in value)
    if len(seq) != 16:
        raise ValueError(f"expected 16 floats, got {len(seq)}")
    return seq


def _quantize(value: Any) -> Any:
    """digest 用：按 6 位有效数字量化浮点，抵消 float32 二进制往返的末位差异。"""
    if isinstance(value, bool) or value is None:
        return value
    if isinstance(value, float):
        rounded = float(f"{value:.6g}")
        return 0.0 if rounded == 0.0 else rounded
    if isinstance(value, (int, str)):
        return value
    if isinstance(value, (tuple, list)):
        return [_quantize(item) for item in value]
    if isinstance(value, dict):
        return {key: _quantize(item) for key, item in value.items()}
    return value


def _quat_to_euler_yxz(q: Quat) -> Vec3:
    """mathutils Quaternion.to_euler('YXZ') 的标准库等价实现（fallback 用）。"""
    x, y, z, w = q
    siny = 2.0 * (w * y - z * x)
    siny = max(-1.0, min(1.0, siny))
    # YXZ: y = asin(siny), x = atan2(...), z = atan2(...)
    if abs(siny) < 0.9999999:
        ex = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        ez = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    else:
        ex = math.atan2(2.0 * (w * x - y * z), 1.0 - 2.0 * (x * x + z * z))
        ez = 0.0
    ey = math.asin(siny)
    return ex, ey, ez


def _pmx_euler_from_quat(q: Quat) -> Vec3:
    """旧实现: Vector(quat.to_euler('YXZ')).xzy * -1.0。"""
    ex, ey, ez = _quat_to_euler_yxz(q)
    return -ex, -ez, -ey


@dataclass
class Bone:
    index: int
    name: str
    parent_index: int = -1
    head: Vec3 = (0.0, 0.0, 0.0)
    pmx_head: Optional[Vec3] = None  # 适配层给的 armature-local MMD 单位骨骼头

    def __post_init__(self):
        self.index = int(self.index)
        self.parent_index = int(self.parent_index)
        self.head = _v3(self.head)
        if self.pmx_head is not None:
            self.pmx_head = _v3(self.pmx_head)


@dataclass
class Rigid:
    index: int
    name: str
    shape: int                      # 0 sphere, 1 box, 2 capsule
    mode: int                       # 0 static, 1 dynamic, 2 dynamic+bone
    size: Vec3
    mass: float
    friction: float
    restitution: float
    linear_damping: float
    angular_damping: float
    collision_group: int            # 0..15
    collision_mask: int             # bit i = 不与该组碰撞
    bone_index: int = -1
    position: Vec3 = (0.0, 0.0, 0.0)
    rotation: Quat = (0.0, 0.0, 0.0, 1.0)
    scale: Vec3 = (1.0, 1.0, 1.0)
    bone_offset_matrix: Optional[Mat4] = None
    pmx_rotation: Optional[Vec3] = None  # 适配层算好的 PMX 欧拉角，保证逐位一致
    pmx_position: Optional[Vec3] = None  # 适配层算好的 PMX 位置（Y-up）
    pmx_size_scale: Optional[Vec3] = None  # 适配层算好的 PMX 尺寸（已含 k 与缩放）
    pmx_collision_mask: Optional[int] = None  # PMX 语义（旧 scene_model：not v 置位），与实时侧相反
    pmx_mode: Optional[int] = None  # 旧烘焙直接读 mmd_rigid.type，不应用父子链修正

    def __post_init__(self):
        for attr in ("index", "shape", "mode", "collision_group", "collision_mask", "bone_index"):
            setattr(self, attr, int(getattr(self, attr)))
        self.size = _v3(self.size)
        self.position = _v3(self.position)
        self.rotation = _v4(self.rotation)
        self.scale = _v3(self.scale)
        for attr in ("mass", "friction", "restitution", "linear_damping", "angular_damping"):
            setattr(self, attr, _f32(getattr(self, attr)))
        if self.bone_offset_matrix is not None:
            self.bone_offset_matrix = _mat4(self.bone_offset_matrix)
        if self.pmx_rotation is not None:
            self.pmx_rotation = _v3(self.pmx_rotation)
        if self.pmx_position is not None:
            self.pmx_position = _v3(self.pmx_position)
        if self.pmx_size_scale is not None:
            self.pmx_size_scale = _v3(self.pmx_size_scale)
        if self.pmx_collision_mask is not None:
            self.pmx_collision_mask = int(self.pmx_collision_mask) & 0xFFFF
        if self.pmx_mode is not None:
            self.pmx_mode = int(self.pmx_mode)

    def pmx_euler(self) -> Vec3:
        return self.pmx_rotation if self.pmx_rotation is not None else _pmx_euler_from_quat(self.rotation)

    def pmx_translation(self, scale: float) -> Vec3:
        if self.pmx_position is not None:
            return self.pmx_position
        px, py, pz = self.position
        return px * scale, pz * scale, py * scale

    def pmx_size(self) -> Vec3:
        if self.pmx_size_scale is not None:
            return self.pmx_size_scale
        sx, sy, sz = self.size
        avg = sum(self.scale) / 3.0
        sx, sy, sz = sx * avg, sy * avg, sz * avg
        return (sx, sz, sy) if self.shape == 1 else (sx, sy, sz)


@dataclass
class Joint:
    index: int
    name: str
    rigid_a: int
    rigid_b: int
    position: Vec3
    rotation: Quat
    linear_lower: Vec3
    linear_upper: Vec3
    angular_lower: Vec3
    angular_upper: Vec3
    spring_linear: Vec3
    spring_linear_damping: Vec3
    spring_angular: Vec3
    spring_angular_damping: Vec3
    disable_collisions: bool = False
    joint_stop_erp: float = -1.0
    joint_stop_cfm: float = -1.0
    locked_joint_stop_erp: float = -1.0
    locked_joint_stop_cfm: float = -1.0
    zone_rule: str = ""
    # PMX 投影：规范字段（上面那些）始终存实时侧原值，这些单独存烘焙侧值。
    pmx_rotation: Optional[Vec3] = None
    pmx_position: Optional[Vec3] = None
    pmx_linear_lower: Optional[Vec3] = None
    pmx_linear_upper: Optional[Vec3] = None
    pmx_angular_lower: Optional[Vec3] = None
    pmx_angular_upper: Optional[Vec3] = None
    pmx_spring_linear: Optional[Vec3] = None
    pmx_spring_angular: Optional[Vec3] = None

    def __post_init__(self):
        self.index = int(self.index)
        self.rigid_a = int(self.rigid_a)
        self.rigid_b = int(self.rigid_b)
        self.disable_collisions = bool(self.disable_collisions)
        vector_fields = (
            "position", "linear_lower", "linear_upper", "angular_lower", "angular_upper",
            "spring_linear", "spring_linear_damping", "spring_angular", "spring_angular_damping",
        )
        for name in vector_fields:
            setattr(self, name, _v3(getattr(self, name)))
        self.rotation = _v4(self.rotation)
        for name in ("joint_stop_erp", "joint_stop_cfm", "locked_joint_stop_erp", "locked_joint_stop_cfm"):
            setattr(self, name, _f32(getattr(self, name)))
        for name in ("pmx_rotation", "pmx_position", "pmx_linear_lower", "pmx_linear_upper",
                     "pmx_angular_lower", "pmx_angular_upper", "pmx_spring_linear", "pmx_spring_angular"):
            value = getattr(self, name)
            if value is not None:
                setattr(self, name, _v3(value))

    def pmx_euler(self) -> Vec3:
        return self.pmx_rotation if self.pmx_rotation is not None else _pmx_euler_from_quat(self.rotation)

    def pmx_translation(self, scale: float) -> Vec3:
        if self.pmx_position is not None:
            return self.pmx_position
        px, py, pz = self.position
        return px * scale, pz * scale, py * scale

    def _pmx_or(self, name: str, fallback: Vec3) -> Vec3:
        value = getattr(self, name)
        return value if value is not None else fallback


@dataclass
class PhysicsModel:
    """一份完整的、与后端无关的物理模型。"""
    version: int = IR_VERSION
    name: str = ""
    import_scale: float = 0.08      # Blender units per MMD unit
    pose_source: str = POSE_SOURCE_SCENE
    bones: List[Bone] = field(default_factory=list)
    rigids: List[Rigid] = field(default_factory=list)
    joints: List[Joint] = field(default_factory=list)
    non_collision_pairs: List[Tuple[int, int]] = field(default_factory=list)
    meta: Dict[str, Any] = field(default_factory=dict)

    def check(self) -> None:
        if self.version != IR_VERSION:
            raise ValueError(f"IR version {self.version} != {IR_VERSION}")
        if self.pose_source not in (POSE_SOURCE_SCENE, POSE_SOURCE_PMX):
            raise ValueError(f"unknown pose_source {self.pose_source!r}")
        if not (0.001 <= self.import_scale <= 10.0):
            raise ValueError(f"import_scale out of range: {self.import_scale}")
        seen = set()
        for bone in self.bones:
            if bone.index in seen:
                raise ValueError(f"duplicate bone index {bone.index}")
            seen.add(bone.index)
        seen = set()
        bone_indices = {b.index for b in self.bones}
        for rigid in self.rigids:
            if rigid.index in seen:
                raise ValueError(f"duplicate rigid index {rigid.index}")
            seen.add(rigid.index)
            if not 0 <= rigid.collision_group <= 15:
                raise ValueError(f"rigid {rigid.index} collision_group out of range")
            if rigid.bone_index >= 0 and rigid.bone_index not in bone_indices:
                raise ValueError(f"rigid {rigid.index} references missing bone {rigid.bone_index}")
        seen = set()
        known_rigids = {r.index for r in self.rigids}
        for joint in self.joints:
            if joint.index in seen:
                raise ValueError(f"duplicate joint index {joint.index}")
            seen.add(joint.index)
            if joint.rigid_a not in known_rigids or joint.rigid_b not in known_rigids:
                raise ValueError(f"joint {joint.index} references missing rigid")

    def digest(self) -> str:
        """规范化 JSON 的 sha256；序列化往返后必须不变。"""
        payload = _quantize(self.to_dict())
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
        return hashlib.sha256(raw.encode("utf-8")).hexdigest()

    # ---------- JSON ----------

    def to_dict(self) -> Dict[str, Any]:
        data = asdict(self)
        data["non_collision_pairs"] = [[int(a), int(b)] for a, b in self.non_collision_pairs]
        return data

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "PhysicsModel":
        if int(data.get("version", -1)) != IR_VERSION:
            raise ValueError(f"IR version {data.get('version')} != {IR_VERSION}")
        return cls(
            version=IR_VERSION,
            name=str(data.get("name", "")),
            import_scale=_f32(data.get("import_scale", 0.08)),
            pose_source=str(data.get("pose_source", POSE_SOURCE_SCENE)),
            bones=[Bone(**b) for b in data.get("bones", [])],
            rigids=[Rigid(**r) for r in data.get("rigids", [])],
            joints=[Joint(**j) for j in data.get("joints", [])],
            non_collision_pairs=[(int(a), int(b)) for a, b in data.get("non_collision_pairs", [])],
            meta=dict(data.get("meta", {})),
        )

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True, ensure_ascii=False)

    @classmethod
    def from_json(cls, text: str) -> "PhysicsModel":
        return cls.from_dict(json.loads(text))

    # ---------- 紧凑二进制（预转换缓存格式） ----------
    # 逐字段 pack/unpack，避免复合格式串的字段数量错位。

    def to_binary(self) -> bytes:
        out = bytearray()
        out += _MAGIC
        out += struct.pack("<I", self.version)
        _pack_str(out, self.name)
        out += struct.pack("<fB", float(self.import_scale),
                           1 if self.pose_source == POSE_SOURCE_PMX else 0)

        out += struct.pack("<I", len(self.bones))
        for bone in self.bones:
            out += struct.pack("<ii", bone.index, bone.parent_index)
            out += struct.pack("<3f", *bone.head)
            out += struct.pack("<B", 1 if bone.pmx_head is not None else 0)
            if bone.pmx_head is not None:
                out += struct.pack("<3f", *bone.pmx_head)
            _pack_str(out, bone.name)

        out += struct.pack("<I", len(self.rigids))
        for rigid in self.rigids:
            out += struct.pack("<i", rigid.index)
            out += struct.pack("<3f", *rigid.size)
            out += struct.pack("<BB", rigid.shape, rigid.mode)
            out += struct.pack("<3f", *rigid.position)
            out += struct.pack("<4f", *rigid.rotation)
            out += struct.pack("<3f", *rigid.scale)
            out += struct.pack("<5f", rigid.mass, rigid.friction, rigid.restitution,
                               rigid.linear_damping, rigid.angular_damping)
            out += struct.pack("<B", rigid.collision_group)
            out += struct.pack("<H", rigid.collision_mask & 0xFFFF)
            out += struct.pack("<i", rigid.bone_index)
            flags = ((1 if rigid.bone_offset_matrix is not None else 0)
                     | (2 if rigid.pmx_rotation is not None else 0)
                     | (4 if rigid.pmx_position is not None else 0)
                     | (8 if rigid.pmx_size_scale is not None else 0)
                     | (16 if rigid.pmx_collision_mask is not None else 0)
                     | (32 if rigid.pmx_mode is not None else 0))
            out += struct.pack("<B", flags)
            if rigid.bone_offset_matrix is not None:
                out += struct.pack("<16f", *rigid.bone_offset_matrix)
            if rigid.pmx_rotation is not None:
                out += struct.pack("<3f", *rigid.pmx_rotation)
            if rigid.pmx_position is not None:
                out += struct.pack("<3f", *rigid.pmx_position)
            if rigid.pmx_size_scale is not None:
                out += struct.pack("<3f", *rigid.pmx_size_scale)
            if rigid.pmx_collision_mask is not None:
                out += struct.pack("<H", rigid.pmx_collision_mask)
            if rigid.pmx_mode is not None:
                out += struct.pack("<B", rigid.pmx_mode)
            _pack_str(out, rigid.name)

        out += struct.pack("<I", len(self.joints))
        for joint in self.joints:
            out += struct.pack("<iii", joint.index, joint.rigid_a, joint.rigid_b)
            out += struct.pack("<B", 1 if joint.disable_collisions else 0)
            out += struct.pack("<3f", *joint.position)
            out += struct.pack("<4f", *joint.rotation)
            for name in ("linear_lower", "linear_upper", "angular_lower", "angular_upper",
                         "spring_linear", "spring_linear_damping", "spring_angular", "spring_angular_damping"):
                out += struct.pack("<3f", *getattr(joint, name))
            out += struct.pack("<4f", joint.joint_stop_erp, joint.joint_stop_cfm,
                               joint.locked_joint_stop_erp, joint.locked_joint_stop_cfm)
            pmx_names = ("pmx_rotation", "pmx_position", "pmx_linear_lower", "pmx_linear_upper",
                         "pmx_angular_lower", "pmx_angular_upper", "pmx_spring_linear", "pmx_spring_angular")
            flags = sum((1 << i) for i, name in enumerate(pmx_names) if getattr(joint, name) is not None)
            out += struct.pack("<H", flags)
            for name in pmx_names:
                value = getattr(joint, name)
                if value is not None:
                    out += struct.pack("<3f", *value)
            _pack_str(out, joint.zone_rule)
            _pack_str(out, joint.name)

        out += struct.pack("<I", len(self.non_collision_pairs))
        for a, b in self.non_collision_pairs:
            out += struct.pack("<ii", int(a), int(b))
        _pack_str(out, json.dumps(self.meta, sort_keys=True, ensure_ascii=False))
        return bytes(out)

    @classmethod
    def from_binary(cls, blob: bytes) -> "PhysicsModel":
        pos = 0

        def take(fmt):
            nonlocal pos
            size = struct.calcsize(fmt)
            if pos + size > len(blob):
                raise ValueError("unexpected end of IR binary")
            values = struct.unpack_from(fmt, blob, pos)
            pos += size
            return values[0] if len(values) == 1 else values

        def read_str():
            size = take("<I")
            nonlocal pos
            if pos + size > len(blob):
                raise ValueError("unexpected end of IR binary string")
            value = blob[pos:pos + size].decode("utf-8")
            pos += size
            return value

        if blob[:4] != _MAGIC:
            raise ValueError("not a Physics IR binary (bad magic)")
        pos = 4
        version = take("<I")
        if version != IR_VERSION:
            raise ValueError(f"IR version {version} != {IR_VERSION}")
        name = read_str()
        import_scale, pmx_source = take("<fB")

        bones = []
        for _ in range(take("<I")):
            index, parent = take("<ii")
            head = take("<3f")
            has_pmx = take("<B")
            pmx_head = take("<3f") if has_pmx else None
            bones.append(Bone(index=index, parent_index=parent, head=head,
                              pmx_head=pmx_head, name=read_str()))

        rigids = []
        for _ in range(take("<I")):
            index = take("<i")
            size = take("<3f")
            shape, mode = take("<BB")
            position = take("<3f")
            rotation = take("<4f")
            scale = take("<3f")
            mass, friction, restitution, lin_damp, ang_damp = take("<5f")
            group = take("<B")
            mask = take("<H")
            bone_index = take("<i")
            flags = take("<B")
            offset = take("<16f") if flags & 1 else None
            pmx_rot = take("<3f") if flags & 2 else None
            pmx_pos = take("<3f") if flags & 4 else None
            pmx_size = take("<3f") if flags & 8 else None
            pmx_mask = take("<H") if flags & 16 else None
            pmx_mode = take("<B") if flags & 32 else None
            rigids.append(Rigid(
                index=index, name=read_str(), size=size, shape=shape, mode=mode,
                position=position, rotation=rotation, scale=scale, mass=mass,
                friction=friction, restitution=restitution,
                linear_damping=lin_damp, angular_damping=ang_damp,
                collision_group=group, collision_mask=mask, bone_index=bone_index,
                bone_offset_matrix=offset, pmx_rotation=pmx_rot,
                pmx_position=pmx_pos, pmx_size_scale=pmx_size,
                pmx_collision_mask=pmx_mask, pmx_mode=pmx_mode,
            ))

        joints = []
        for _ in range(take("<I")):
            index, rigid_a, rigid_b = take("<iii")
            disabled = take("<B")
            position = take("<3f")
            rotation = take("<4f")
            vectors = [take("<3f") for _ in range(8)]
            erp, cfm, locked_erp, locked_cfm = take("<4f")
            flags = take("<H")
            pmx_names = ("pmx_rotation", "pmx_position", "pmx_linear_lower", "pmx_linear_upper",
                         "pmx_angular_lower", "pmx_angular_upper", "pmx_spring_linear", "pmx_spring_angular")
            pmx_values = {name: (take("<3f") if flags & (1 << i) else None)
                          for i, name in enumerate(pmx_names)}
            zone = read_str()
            joints.append(Joint(
                index=index, name=read_str(), rigid_a=rigid_a, rigid_b=rigid_b,
                disable_collisions=bool(disabled), position=position, rotation=rotation,
                linear_lower=vectors[0], linear_upper=vectors[1],
                angular_lower=vectors[2], angular_upper=vectors[3],
                spring_linear=vectors[4], spring_linear_damping=vectors[5],
                spring_angular=vectors[6], spring_angular_damping=vectors[7],
                joint_stop_erp=erp, joint_stop_cfm=cfm,
                locked_joint_stop_erp=locked_erp, locked_joint_stop_cfm=locked_cfm,
                zone_rule=zone, **pmx_values,
            ))

        pairs = []
        for _ in range(take("<I")):
            a, b = take("<ii")
            pairs.append((int(a), int(b)))
        meta = json.loads(read_str())

        return cls(
            version=version, name=name, import_scale=_f32(import_scale),
            pose_source=POSE_SOURCE_PMX if pmx_source else POSE_SOURCE_SCENE,
            bones=bones, rigids=rigids, joints=joints, non_collision_pairs=pairs,
            meta=meta,
        )

    # ---------- 导出到实时侧（ctypes 结构的字段来源） ----------

    def to_native_descs(self) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
        """产出与 NativeRigidDesc / NativeJointDesc 字段一一对应的纯字典。"""
        rigid_descs = []
        for rigid in self.rigids:
            rigid_descs.append({
                "index": rigid.index,
                "shape": rigid.shape,
                "mode": rigid.mode,
                "size": rigid.size,
                "mass": rigid.mass,
                "friction": rigid.friction,
                "restitution": rigid.restitution,
                "linear_damping": rigid.linear_damping,
                "angular_damping": rigid.angular_damping,
                "collision_group": (1 << rigid.collision_group) & 0xFFFF,
                "collision_mask": 0xFFFF & ~rigid.collision_mask,
                "position": rigid.position,
                "rotation": rigid.rotation,
            })
        joint_descs = []
        for joint in self.joints:
            joint_descs.append({
                "index": joint.index,
                "rigid_a": joint.rigid_a,
                "rigid_b": joint.rigid_b,
                "disable_collisions": 1 if joint.disable_collisions else 0,
                "position": joint.position,
                "rotation": joint.rotation,
                "linear_lower": joint.linear_lower,
                "linear_upper": joint.linear_upper,
                "angular_lower": joint.angular_lower,
                "angular_upper": joint.angular_upper,
                "spring_linear": joint.spring_linear,
                "spring_linear_damping": joint.spring_linear_damping,
                "spring_angular": joint.spring_angular,
                "spring_angular_damping": joint.spring_angular_damping,
                "joint_stop_erp": joint.joint_stop_erp,
                "joint_stop_cfm": joint.joint_stop_cfm,
                "locked_joint_stop_erp": joint.locked_joint_stop_erp,
                "locked_joint_stop_cfm": joint.locked_joint_stop_cfm,
            })
        return rigid_descs, joint_descs

    # ---------- 导出到烘焙侧（临时 PMX 2.0） ----------

    def to_pmx_bytes(self) -> bytes:
        """IR -> 精简 PMX 2.0（0 顶点/面/材质，只有骨骼+刚体+关节）。

        坐标换算与旧 scene_model.write_model 相同；最终字节布局由
        _write_pmx_records() 统一定义，BakeModel 与完整 IR 共用。
        """
        bones = [
            BakeBone(
                name=bone.name,
                parent_index=bone.parent_index,
                head=bone.pmx_head if bone.pmx_head is not None else (
                    bone.head[0] * self.import_scale,
                    bone.head[2] * self.import_scale,
                    bone.head[1] * self.import_scale,
                ),
            )
            for bone in self.bones
        ]
        rigids = [
            BakeRigid(
                name=rigid.name,
                bone_index=rigid.bone_index,
                collision_group=rigid.collision_group,
                collision_mask=(
                    rigid.pmx_collision_mask if rigid.pmx_collision_mask is not None
                    else rigid.collision_mask
                ),
                shape=rigid.shape,
                size=rigid.pmx_size(),
                position=rigid.pmx_translation(self.import_scale),
                rotation=rigid.pmx_euler(),
                mass=rigid.mass,
                linear_damping=rigid.linear_damping,
                angular_damping=rigid.angular_damping,
                restitution=rigid.restitution,
                friction=rigid.friction,
                mode=rigid.pmx_mode if rigid.pmx_mode is not None else rigid.mode,
            )
            for rigid in self.rigids
        ]
        joints = [
            BakeJoint(
                name=joint.name,
                rigid_a=joint.rigid_a,
                rigid_b=joint.rigid_b,
                position=joint.pmx_translation(self.import_scale),
                rotation=joint.pmx_euler(),
                linear_lower=joint._pmx_or(
                    "pmx_linear_lower",
                    (joint.linear_lower[0], joint.linear_lower[2], joint.linear_lower[1]),
                ),
                linear_upper=joint._pmx_or(
                    "pmx_linear_upper",
                    (joint.linear_upper[0], joint.linear_upper[2], joint.linear_upper[1]),
                ),
                angular_lower=joint._pmx_or(
                    "pmx_angular_lower",
                    (-joint.angular_upper[0], -joint.angular_upper[2], -joint.angular_upper[1]),
                ),
                angular_upper=joint._pmx_or(
                    "pmx_angular_upper",
                    (-joint.angular_lower[0], -joint.angular_lower[2], -joint.angular_lower[1]),
                ),
                spring_linear=joint._pmx_or(
                    "pmx_spring_linear",
                    (joint.spring_linear[0], joint.spring_linear[2], joint.spring_linear[1]),
                ),
                spring_angular=joint._pmx_or(
                    "pmx_spring_angular",
                    (joint.spring_angular[0], joint.spring_angular[2], joint.spring_angular[1]),
                ),
            )
            for joint in self.joints
        ]
        return _write_pmx_records(self.name, bones, rigids, joints)


def _write_pmx_records(name: str, bones, rigids, joints) -> bytes:
    """把已换算好的 PMX 记录写成精简 PMX 2.0。

    这里只定义字节布局，不做任何坐标/语义换算；完整 IR 与 BakeModel 都走这里，
    因此新增快速路径不会引入第二份打包规则。
    """
    out = bytearray()
    out += b"PMX "
    out += _ST_VERSION.pack(2.0)
    out += _ST_HEADER.pack(8, 1, 0, 4, 4, 4, 4, 4, 4)
    for text in (name, "", "", ""):
        _pack_str(out, text)
    out += _ST_ZERO4.pack(0, 0, 0, 0)

    out += _ST_I.pack(len(bones))
    for bone in bones:
        _pack_str(out, bone.name)
        _pack_str(out, "")
        out += _ST_V3.pack(*bone.head)
        out += _ST_BONE_FLAGS.pack(bone.parent_index, 0, 0x001E, 0.0, 0.0, 0.0)
    out += _ST_2I.pack(0, 0)

    out += _ST_I.pack(len(rigids))
    for rigid in rigids:
        _pack_str(out, rigid.name)
        _pack_str(out, "")
        out += _ST_RIGID_HEAD.pack(
            rigid.bone_index, rigid.collision_group, rigid.collision_mask & 0xFFFF, rigid.shape
        )
        out += _ST_V3.pack(*rigid.size)
        out += _ST_V3.pack(*rigid.position)
        out += _ST_V3.pack(*rigid.rotation)
        out += _ST_RIGID_TAIL.pack(
            rigid.mass, rigid.linear_damping, rigid.angular_damping,
            rigid.restitution, rigid.friction, rigid.mode,
        )

    out += _ST_I.pack(len(joints))
    for joint in joints:
        _pack_str(out, joint.name)
        _pack_str(out, "")
        out += _ST_JOINT_HEAD.pack(0, joint.rigid_a, joint.rigid_b)
        out += _ST_V3.pack(*joint.position)
        out += _ST_V3.pack(*joint.rotation)
        out += _ST_V3.pack(*joint.linear_lower)
        out += _ST_V3.pack(*joint.linear_upper)
        out += _ST_V3.pack(*joint.angular_lower)
        out += _ST_V3.pack(*joint.angular_upper)
        out += _ST_V3.pack(*joint.spring_linear)
        out += _ST_V3.pack(*joint.spring_angular)
    return bytes(out)


def _pack_str(out: bytearray, text: str) -> None:
    raw = text.encode("utf-8")
    out += _ST_I.pack(len(raw))
    out += raw

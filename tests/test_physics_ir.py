# SPDX-License-Identifier: GPL-3.0-or-later
"""Physics IR 纯标准库自测：python tests/test_physics_ir.py

不需要 Blender / numpy / pytest。构造一份合成 IR，验证：
  1. JSON 与二进制往返后 digest 逐位相同
  2. digest 对字段顺序不敏感、对数值变化敏感
  3. IR -> PMX 字节的头/段计数/字段对齐正确，且字节可解析
  4. IR -> native desc 与 ctypes 结构字段一一对应
  5. 版本不匹配、magic 错误、非法引用都被 check()/from_binary() 拒绝
"""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shared import physics_ir as ir  # noqa: E402


class _Reader:
    def __init__(self, blob):
        self.b = blob
        self.off = 0

    def raw(self, fmt):
        size = struct.calcsize(fmt)
        values = struct.unpack_from(fmt, self.b, self.off)
        self.off += size
        return values[0] if len(values) == 1 else values

    def text(self):
        n = self.raw("<i")
        value = self.b[self.off:self.off + n].decode("utf-8")
        self.off += n
        return value


def parse_pmx_rigids(blob):
    """按 PMX 2.0 逐段解析，返回刚体字典列表；字节不自洽会直接抛异常。"""
    r = _Reader(blob)
    assert r.b[r.off:r.off + 4] == b"PMX "
    r.off += 4
    r.raw("<f")            # version
    r.raw("<B8B")          # encoding + extra
    for _ in range(4):     # name_j, name_e, comment_j, comment_e
        r.text()
    r.raw("<4i")           # vertices, faces, textures, materials

    n_bones = r.raw("<i")
    for _ in range(n_bones):
        r.text(); r.text()          # name_j, name_e
        r.raw("<3f")                # head (position)
        parent, _idx, _flags = r.raw("<iiH")[:3]
        r.raw("<3f")                # tail position
        _ = parent
    r.raw("<2i")            # morphs, display frames

    n_rigids = r.raw("<i")
    rigids = []
    for _ in range(n_rigids):
        r.text(); r.text()
        bone_index, group, mask, shape = r.raw("<iBHB")
        size = r.raw("<3f")
        position = r.raw("<3f")
        rotation = r.raw("<3f")
        mass, ld, ad, rest, fric = r.raw("<5f")
        mode = r.raw("<B")
        rigids.append({
            "bone_index": bone_index, "group": group, "mask": mask, "shape": shape,
            "size": size, "position": position, "rotation": rotation,
            "mass": mass, "linear_damping": ld, "angular_damping": ad,
            "restitution": rest, "friction": fric, "mode": mode,
        })
    return rigids


def make_model():
    m = ir.PhysicsModel(name="合成模型", import_scale=0.08, pose_source=ir.POSE_SOURCE_SCENE)
    m.bones = [
        ir.Bone(index=0, name="中心", parent_index=-1, head=(0.0, 8.0, 0.0),
                pmx_head=(0.0, 0.64, 0.0)),
        ir.Bone(index=1, name="裙0", parent_index=0, head=(0.1, 6.0, 0.0),
                pmx_head=(0.008, 0.48, 0.0)),
    ]
    m.rigids = [
        ir.Rigid(
            index=0, name="上半身", shape=1, mode=1, size=(0.3, 0.2, 0.15),
            mass=1.0, friction=0.5, restitution=0.0,
            linear_damping=0.04, angular_damping=0.1,
            collision_group=0, collision_mask=0x0002, bone_index=0,
            position=(0.0, 8.0, 0.0), rotation=(0.0, 0.0, 0.0, 1.0),
            scale=(1.0, 1.0, 1.0),
            bone_offset_matrix=tuple(float(i) for i in range(16)),
            pmx_rotation=(0.1, 0.2, 0.3),
            pmx_position=(0.0, 0.64, 0.0),
            pmx_size_scale=(3.75, 1.875, 2.5),
        ),
        ir.Rigid(
            index=1, name="裙刚体", shape=0, mode=2, size=(0.1, 0.1, 0.1),
            mass=0.1, friction=0.6, restitution=0.0,
            linear_damping=0.05, angular_damping=0.12,
            collision_group=1, collision_mask=0x0001, bone_index=1,
            position=(0.1, 6.0, 0.0), rotation=(0.0, 0.0, 0.0, 1.0),
        ),
    ]
    m.joints = [
        ir.Joint(
            index=0, name="裙关节", rigid_a=0, rigid_b=1,
            position=(0.0, 7.0, 0.0), rotation=(0.0, 0.0, 0.0, 1.0),
            linear_lower=(0.0, -0.1, 0.0), linear_upper=(0.0, 0.1, 0.0),
            angular_lower=(-0.2, 0.0, 0.0), angular_upper=(0.0, 0.0, 0.2),
            spring_linear=(10.0, 0.0, 0.0), spring_linear_damping=(1.0, 1.0, 1.0),
            spring_angular=(0.0, 0.0, 0.0), spring_angular_damping=(1.0, 1.0, 1.0),
            disable_collisions=True, zone_rule="skirt",
            pmx_rotation=(0.0, 0.0, 0.0),
            pmx_position=(0.0, 0.56, 0.0),
        ),
    ]
    m.non_collision_pairs = [(0, 1)]
    m.meta = {"threads": 4, "zone_rules": ["skirt"]}
    return m


class TestSerialization(unittest.TestCase):
    def test_binary_roundtrip_digest(self):
        m = make_model()
        out = ir.PhysicsModel.from_binary(m.to_binary())
        self.assertEqual(m.digest(), out.digest())
        self.assertEqual(m.meta, out.meta)
        self.assertEqual(m.non_collision_pairs, out.non_collision_pairs)

    def test_json_roundtrip_digest(self):
        m = make_model()
        out = ir.PhysicsModel.from_json(m.to_json())
        self.assertEqual(m.digest(), out.digest())

    def test_digest_sensitive_to_values(self):
        m = make_model()
        digest = m.digest()
        m.rigids[0].mass += 0.01
        self.assertNotEqual(digest, m.digest())

    def test_digest_insensitive_to_dict_key_order(self):
        m = make_model()
        a = m.to_dict()
        b = dict(reversed(list(a.items())))
        import json
        self.assertEqual(
            ir.hashlib.sha256(json.dumps(ir._quantize(a), sort_keys=True, separators=(",", ":")).encode()).hexdigest(),
            ir.hashlib.sha256(json.dumps(ir._quantize(b), sort_keys=True, separators=(",", ":")).encode()).hexdigest(),
        )

    def test_reject_bad_magic_and_version(self):
        m = make_model()
        blob = bytearray(m.to_binary())
        blob[0:4] = b"XXXX"
        with self.assertRaises(ValueError):
            ir.PhysicsModel.from_binary(bytes(blob))
        blob = bytearray(m.to_binary())
        struct.pack_into("<I", blob, 4, 999)
        with self.assertRaises(ValueError):
            ir.PhysicsModel.from_binary(bytes(blob))

    def test_check_rejects_dangling_reference(self):
        m = make_model()
        m.joints[0].rigid_b = 99
        with self.assertRaises(ValueError):
            m.check()


class TestPmxExport(unittest.TestCase):
    def test_header_and_counts(self):
        m = make_model()
        blob = m.to_pmx_bytes()
        self.assertEqual(blob[:4], b"PMX ")
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 4)[0], 2.0, places=5)
        # 头部: 4s f + 9B + 4*4B(text) + 4i(counts) = 4+4+9+16+16
        off = 4 + 4 + 9
        for _ in range(4):
            n = struct.unpack_from("<i", blob, off)[0]
            off += 4 + n
        verts, faces, textures, materials = struct.unpack_from("<4i", blob, off)
        self.assertEqual((verts, faces, textures, materials), (0, 0, 0, 0))

    def test_rigid_bytes_use_pmx_projection(self):
        m = make_model()
        rigids = parse_pmx_rigids(m.to_pmx_bytes())
        self.assertEqual(len(rigids), 2)
        first = rigids[0]
        self.assertEqual(first["bone_index"], 0)
        self.assertEqual(first["group"], 0)
        self.assertEqual(first["mask"], 2)
        self.assertEqual(first["shape"], 1)
        self.assertEqual(first["size"], (3.75, 1.875, 2.5))
        self.assertAlmostEqual(first["position"][1], 0.64, places=5)  # xzy 换轴后 Y 是原 Z
        for got, want in zip(first["rotation"], (0.1, 0.2, 0.3)):
            self.assertAlmostEqual(got, want, places=5)

    def test_empty_model_exports_valid_header(self):
        blob = ir.PhysicsModel(name="空").to_pmx_bytes()
        self.assertTrue(blob.startswith(b"PMX "))
        self.assertGreater(len(blob), 40)

    def test_bake_model_matches_full_ir_bytes(self):
        """生产快速路径共用的 writer 必须与完整 IR 逐字节相同。"""
        m = make_model()
        bake = ir.BakeModel(
            name=m.name,
            bones=[
                ir.BakeBone(
                    name=b.name, parent_index=b.parent_index,
                    head=b.pmx_head if b.pmx_head is not None else (
                        b.head[0] * m.import_scale, b.head[2] * m.import_scale, b.head[1] * m.import_scale
                    ),
                )
                for b in m.bones
            ],
            rigids=[
                ir.BakeRigid(
                    name=r.name, bone_index=r.bone_index, collision_group=r.collision_group,
                    collision_mask=r.pmx_collision_mask if r.pmx_collision_mask is not None else r.collision_mask,
                    shape=r.shape, size=r.pmx_size(), position=r.pmx_translation(m.import_scale),
                    rotation=r.pmx_euler(), mass=r.mass, linear_damping=r.linear_damping,
                    angular_damping=r.angular_damping, restitution=r.restitution,
                    friction=r.friction, mode=r.pmx_mode if r.pmx_mode is not None else r.mode,
                )
                for r in m.rigids
            ],
            joints=[
                ir.BakeJoint(
                    name=j.name, rigid_a=j.rigid_a, rigid_b=j.rigid_b,
                    position=j.pmx_translation(m.import_scale), rotation=j.pmx_euler(),
                    linear_lower=j._pmx_or("pmx_linear_lower", (j.linear_lower[0], j.linear_lower[2], j.linear_lower[1])),
                    linear_upper=j._pmx_or("pmx_linear_upper", (j.linear_upper[0], j.linear_upper[2], j.linear_upper[1])),
                    angular_lower=j._pmx_or("pmx_angular_lower", (-j.angular_upper[0], -j.angular_upper[2], -j.angular_upper[1])),
                    angular_upper=j._pmx_or("pmx_angular_upper", (-j.angular_lower[0], -j.angular_lower[2], -j.angular_lower[1])),
                    spring_linear=j._pmx_or("pmx_spring_linear", (j.spring_linear[0], j.spring_linear[2], j.spring_linear[1])),
                    spring_angular=j._pmx_or("pmx_spring_angular", (j.spring_angular[0], j.spring_angular[2], j.spring_angular[1])),
                )
                for j in m.joints
            ],
        )
        self.assertEqual(bake.to_pmx_bytes(), m.to_pmx_bytes())


class TestNativeExport(unittest.TestCase):
    def test_field_sets_match_ctypes_layout(self):
        m = make_model()
        rigids, joints = m.to_native_descs()
        expected_rigid = {
            "index", "shape", "mode", "size", "mass", "friction", "restitution",
            "linear_damping", "angular_damping", "collision_group", "collision_mask",
            "position", "rotation",
        }
        expected_joint = {
            "index", "rigid_a", "rigid_b", "disable_collisions", "position", "rotation",
            "linear_lower", "linear_upper", "angular_lower", "angular_upper",
            "spring_linear", "spring_linear_damping", "spring_angular",
            "spring_angular_damping", "joint_stop_erp", "joint_stop_cfm",
            "locked_joint_stop_erp", "locked_joint_stop_cfm",
        }
        self.assertEqual(set(rigids[0]), expected_rigid)
        self.assertEqual(set(joints[0]), expected_joint)

    def test_collision_masks(self):
        m = make_model()
        rigids, _ = m.to_native_descs()
        self.assertEqual(rigids[0]["collision_group"], 1 << 0)
        self.assertEqual(rigids[0]["collision_mask"], 0xFFFF & ~0x0002)
        self.assertEqual(rigids[1]["collision_group"], 1 << 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)

from mathutils import Vector

from ...shared import hair_collision_policy as hair_policy
from .. import config as addon_config
from .types import (
    MODE_DYNAMIC,
    MODE_DYNAMIC_BONE,
    MODE_STATIC,
    SHAPE_BOX,
    SHAPE_CAPSULE,
    SHAPE_SPHERE,
    JointData,
    PmxModelData,
    RigidBodyData,
)


SHAPE_MAP = {
    "SPHERE": SHAPE_SPHERE,
    "BOX": SHAPE_BOX,
    "CAPSULE": SHAPE_CAPSULE,
}


def _mmd_type(obj):
    if obj is None:
        return ""
    try:
        return obj.mmd_type
    except Exception:
        return ""


def find_root_object(obj):
    while obj is not None and _mmd_type(obj) != "ROOT":
        obj = obj.parent
    return obj


def _iter_children(obj):
    """深度优先遍历整棵子树（顺序与 obj.children_recursive 一致）。

    注意：``obj.children`` 每次访问都会在 bpy.data.objects 上做一次 O(n) 过滤，
    对多对象场景是热点；``obj.children_recursive`` 一次建立 parent->children 映射，
    然后深度优先展开，整体仍是 O(n)，实测比逐节点访问 children 快一个数量级。
    """
    if obj is None:
        return
    yield from obj.children_recursive


def _find_armature(root):
    if root is None:
        return None
    for obj in root.children:
        if obj.type == "ARMATURE":
            return obj
    return None


def _iter_by_mmd_type(root, mmd_type):
    for obj in _iter_children(root):
        if _mmd_type(obj) == mmd_type:
            yield obj


def _iter_by_mmd_types(root, mmd_types):
    """一次遍历同时收集多种 mmd_type。

    read_model 原来对 RIGID_BODY 和 JOINT 各扫一遍全树（每遍 ~190ms），
    这里合并为一遍，返回的 dict 键为 mmd_type、值为按原顺序排列的列表。
    """
    wanted = set(mmd_types)
    found = {t: [] for t in mmd_types}
    for obj in _iter_children(root):
        t = _mmd_type(obj)
        if t in wanted:
            found[t].append(obj)
    return found


def _root_local_matrix(root, obj):
    if root is None:
        return obj.matrix_world.copy()
    return root.matrix_world.inverted_safe() @ obj.matrix_world


def _vec3(value, fallback=(0.0, 0.0, 0.0)):
    try:
        return (float(value[0]), float(value[1]), float(value[2]))
    except Exception:
        return fallback


def _bool_mask_to_bits(mask):
    """把 mmd_tools 的 collision_group_mask 转成实时侧 no_collision_mask 的位集合。

    注意这里存的"位集合"实际是 mmd_tools 里为 True 的那些位
    （mmd_tools importer: bool = PMX 非衝突フラグ的位 == 0，也就是"能碰撞"的组），
    下游 bullet_native / shared_physics_world 会再做 ``0xFFFF & ~no_collision_mask``
    得到交给 Bullet 的 collision filter mask，最终结果等于 saba / MMD 的语义：
    PMX 非衝突フラグ原值直接当 Bullet 的碰撞掩码用。

    1.0.11 曾把这里改成 ``if not can_collide``（认为 PMX 语义是 bit=1 不碰撞再做一次取反），
    但下游本来已经做了一次 ~，两次取反后 collide mask 与 saba/烘焙侧完全相反：
    身体碰撞体（group 0）collide mask 变成 0（谁都不碰），裙子只和自己组碰，
    头发只和组 1 碰 —— 实时碰撞几乎全废。这里恢复 1.0.10 的写法。
    """
    bits = 0
    for index, blocked in enumerate(mask):
        if blocked:
            bits |= 1 << index
    return bits


def _context_settings(context_or_object):
    scene = getattr(context_or_object, "scene", None)
    if scene is None:
        return None
    return getattr(scene, "pmx_physics", None)


HAIR_NAME_HINTS = ("发", "髮", "hair", "Hair", "HAIR", "髪", "かみ")


def _apply_hair_self_collision_policy(rigid_bodies, settings):
    """默认关掉"头发与头发"之间的碰撞，保留头发-身体碰撞。

    实测（涅缇娅_泛用式，451 刚体）：头发链彼此的碰撞形状在 Bullet 默认 0.04 margin 下
    持续互相穿透，求解器每步都在推挤，静止时发梢出现 1.5~2 Hz、振幅 7~9 cm 的自激摆动
    （0.0122 m/帧）。只把头发-头发关掉后降到 0.0004 m/帧，跟随幅度和裙子完全不变。
    需要自碰撞时把 scene.pmx_physics.hair_self_collision 打开即可。
    """
    enabled = bool(getattr(settings, "hair_self_collision", False)) if settings is not None else False
    entries = [
        {
            "name": rigid.name,
            "group": int(rigid.collision_group_number),
            "mask": int(rigid.no_collision_mask) & 0xFFFF,
        }
        for rigid in rigid_bodies
    ]
    changed, hair_group = hair_policy.apply_hair_self_collision_policy(entries, hair_self_collision=enabled)
    if not changed:
        return 0
    for rigid, entry in zip(rigid_bodies, entries):
        rigid.collision_group_number = int(entry["group"])
        rigid.no_collision_mask = int(entry["mask"]) & 0xFFFF
    return changed


def _normalize_name(value):
    return str(value or "").strip().casefold()


def _collect_name_hints(rigid, obj):
    hints = [rigid.name, obj.name, rigid.bone_name]
    try:
        mmd_rigid = getattr(obj, "mmd_rigid", None)
        if mmd_rigid is not None:
            hints.append(getattr(mmd_rigid, "name_j", ""))
            hints.append(getattr(mmd_rigid, "name_e", ""))
    except Exception:
        pass
    return [hint for hint in hints if hint]


def _matches_patterns(hints, patterns):
    normalized_hints = [_normalize_name(hint) for hint in hints]
    for pattern in patterns:
        needle = _normalize_name(pattern)
        if not needle:
            continue
        if any(needle in hint for hint in normalized_hints):
            return True
    return False


def _blend_value(base, override, strength):
    if override is None:
        return base
    if base is None or base < 0.0:
        return override
    if strength <= 0.0:
        return base
    if strength >= 1.0:
        return override
    return base + (override - base) * strength


def _apply_zone_rules_to_rigid(rigid, rule, strength):
    rigid.linear_damping = max(0.0, min(1.0, rigid.linear_damping * (1.0 + (rule.get("linear_damping_scale", 1.0) - 1.0) * strength)))
    rigid.angular_damping = max(0.0, min(1.0, rigid.angular_damping * (1.0 + (rule.get("angular_damping_scale", 1.0) - 1.0) * strength)))


def _apply_zone_rules_to_joint(joint, rule, strength):
    joint.joint_stop_erp = _blend_value(joint.joint_stop_erp, rule.get("joint_stop_erp"), strength)
    joint.joint_stop_cfm = _blend_value(joint.joint_stop_cfm, rule.get("joint_stop_cfm"), strength)
    joint.locked_joint_stop_erp = _blend_value(joint.locked_joint_stop_erp, rule.get("locked_joint_stop_erp"), strength)
    joint.locked_joint_stop_cfm = _blend_value(joint.locked_joint_stop_cfm, rule.get("locked_joint_stop_cfm"), strength)
    damping = float(rule.get("spring_damping", 1.0))
    if strength >= 1.0:
        joint.spring_linear_damping = (damping, damping, damping)
        joint.spring_angular_damping = (damping, damping, damping)
    elif strength > 0.0:
        joint.spring_linear_damping = tuple(
            max(0.0, min(1.0, value + (damping - value) * strength)) for value in joint.spring_linear_damping
        )
        joint.spring_angular_damping = tuple(
            max(0.0, min(1.0, value + (damping - value) * strength)) for value in joint.spring_angular_damping
        )


def _apply_zone_rules(model, settings):
    if settings is None or getattr(settings, "zone_rule_preset", "OFF") == "OFF":
        return []

    preset_name = getattr(settings, "zone_rule_preset", "OFF")
    rules = addon_config.ZONE_RULE_PRESETS.get(preset_name, [])
    if not rules:
        return []

    strength = float(getattr(settings, "zone_rule_strength", 1.0))
    keyword_properties = {
        "hair": "zone_hair_keywords",
        "skirt": "zone_skirt_keywords",
        "tail": "zone_tail_keywords",
        "soft-body-part": "zone_soft_keywords",
        "accessory": "zone_accessory_keywords",
    }
    extra_keywords = [item.strip() for item in str(getattr(settings, "zone_custom_keywords", "")).split(",") if item.strip()]
    matched_rules = []

    for rigid in model.rigid_bodies:
        hints = _collect_name_hints(rigid, rigid.obj)
        for rule in rules:
            patterns = tuple(
                item.strip()
                for item in str(getattr(settings, keyword_properties.get(rule.get("name"), ""), "")).split(",")
                if item.strip()
            ) or tuple(rule.get("patterns", ()))
            if extra_keywords:
                patterns = patterns + tuple(extra_keywords)
            if _matches_patterns(hints, patterns):
                editable_rule = dict(rule)
                editable_rule.update(_editable_rule_values(settings))
                _apply_zone_rules_to_rigid(rigid, editable_rule, strength)
                matched_rules.append(rule["name"])
                break

    rigid_by_index = {rigid.index: rigid for rigid in model.rigid_bodies}
    for joint in model.joints:
        rigid_a = rigid_by_index.get(joint.rigid_a_index)
        rigid_b = rigid_by_index.get(joint.rigid_b_index)
        hints = [joint.name, joint.obj.name]
        if rigid_a is not None:
            hints.extend(_collect_name_hints(rigid_a, rigid_a.obj))
        if rigid_b is not None:
            hints.extend(_collect_name_hints(rigid_b, rigid_b.obj))
        for rule in rules:
            patterns = tuple(
                item.strip()
                for item in str(getattr(settings, keyword_properties.get(rule.get("name"), ""), "")).split(",")
                if item.strip()
            ) or tuple(rule.get("patterns", ()))
            if extra_keywords:
                patterns = patterns + tuple(extra_keywords)
            if _matches_patterns(hints, patterns):
                editable_rule = dict(rule)
                editable_rule.update(_editable_rule_values(settings))
                _apply_zone_rules_to_joint(joint, editable_rule, strength)
                joint.zone_rule = rule["name"]
                matched_rules.append(rule["name"])
                break

    return sorted(set(matched_rules))


def _editable_rule_values(settings):
    return {
        "joint_stop_erp": float(getattr(settings, "zone_joint_stop_erp", 0.5)),
        "joint_stop_cfm": float(getattr(settings, "zone_joint_stop_cfm", 0.1)),
        "locked_joint_stop_erp": float(getattr(settings, "zone_locked_stop_erp", 0.5)),
        "locked_joint_stop_cfm": float(getattr(settings, "zone_locked_stop_cfm", 0.1)),
        "spring_damping": float(getattr(settings, "zone_spring_damping", 0.85)),
        "linear_damping_scale": float(getattr(settings, "zone_linear_damping_scale", 1.1)),
        "angular_damping_scale": float(getattr(settings, "zone_angular_damping_scale", 1.1)),
    }


def _rigid_range(obj):
    try:
        a = Vector(obj.bound_box[0])
        b = Vector(obj.bound_box[6])
        return (a - b).length
    except Exception:
        return 0.0


def _bone_model_matrix(root, armature, bone_name):
    if root is None or armature is None or not bone_name:
        return None
    pose_bone = armature.pose.bones.get(bone_name)
    if pose_bone is None:
        return None
    return root.matrix_world.inverted_safe() @ armature.matrix_world @ pose_bone.matrix


def _bone_rest_model_matrix(root, armature, bone_name):
    if root is None or armature is None or not bone_name:
        return None
    pose_bone = armature.pose.bones.get(bone_name)
    if pose_bone is None:
        return None
    return root.matrix_world.inverted_safe() @ armature.matrix_world @ pose_bone.bone.matrix_local


def _bone_pose_delta_model_matrix(root, armature, bone_name):
    current = _bone_model_matrix(root, armature, bone_name)
    rest = _bone_rest_model_matrix(root, armature, bone_name)
    if current is None or rest is None:
        return None
    return current @ rest.inverted_safe()


def _read_rigid(root, armature, obj, index):
    mmd_rigid = obj.mmd_rigid
    rb = obj.rigid_body
    mode = int(getattr(mmd_rigid, "type", str(MODE_DYNAMIC)))
    local_matrix = _root_local_matrix(root, obj)

    bone_name = str(getattr(mmd_rigid, "bone", "") or "")
    bone_matrix = _bone_rest_model_matrix(root, armature, bone_name)
    bone_offset = None
    if bone_matrix is not None:
        bone_offset = bone_matrix.inverted_safe() @ local_matrix

    return RigidBodyData(
        index=index,
        name=str(getattr(mmd_rigid, "name_j", "") or obj.name),
        obj=obj,
        bone_name=bone_name,
        shape=SHAPE_MAP.get(str(getattr(mmd_rigid, "shape", "SPHERE")), SHAPE_SPHERE),
        mode=mode,
        size=_vec3(getattr(mmd_rigid, "size", (0.0, 0.0, 0.0))),
        mass=float(getattr(rb, "mass", 0.0 if mode == MODE_STATIC else 1.0)) if rb else 0.0,
        friction=float(getattr(rb, "friction", 0.5)) if rb else 0.5,
        restitution=float(getattr(rb, "restitution", 0.0)) if rb else 0.0,
        linear_damping=float(getattr(rb, "linear_damping", 0.04)) if rb else 0.04,
        angular_damping=float(getattr(rb, "angular_damping", 0.1)) if rb else 0.1,
        collision_group_number=int(getattr(mmd_rigid, "collision_group_number", 0)),
        no_collision_mask=_bool_mask_to_bits(getattr(mmd_rigid, "collision_group_mask", [False] * 16)),
        local_matrix=local_matrix,
        bone_offset_matrix=bone_offset,
    )


def _joint_model_matrix(root, armature, obj, rbc, rigid_by_object):
    return _root_local_matrix(root, obj)


def _read_joint(root, armature, obj, index, object_to_rigid_index, rigid_by_object):
    rbc = obj.rigid_body_constraint
    if rbc is None or rbc.object1 not in object_to_rigid_index or rbc.object2 not in object_to_rigid_index:
        return None

    mmd_joint = obj.mmd_joint
    return JointData(
        index=index,
        name=str(getattr(mmd_joint, "name_j", "") or obj.name),
        obj=obj,
        rigid_a_index=object_to_rigid_index[rbc.object1],
        rigid_b_index=object_to_rigid_index[rbc.object2],
        local_matrix=_joint_model_matrix(root, armature, obj, rbc, rigid_by_object),
        linear_lower=(
            float(rbc.limit_lin_x_lower),
            float(rbc.limit_lin_y_lower),
            float(rbc.limit_lin_z_lower),
        ),
        linear_upper=(
            float(rbc.limit_lin_x_upper),
            float(rbc.limit_lin_y_upper),
            float(rbc.limit_lin_z_upper),
        ),
        angular_lower=(
            float(rbc.limit_ang_x_lower),
            float(rbc.limit_ang_y_lower),
            float(rbc.limit_ang_z_lower),
        ),
        angular_upper=(
            float(rbc.limit_ang_x_upper),
            float(rbc.limit_ang_y_upper),
            float(rbc.limit_ang_z_upper),
        ),
        spring_linear=_vec3(getattr(mmd_joint, "spring_linear", (0.0, 0.0, 0.0))),
        spring_linear_damping=(1.0, 1.0, 1.0),
        spring_angular=_vec3(getattr(mmd_joint, "spring_angular", (0.0, 0.0, 0.0))),
        spring_angular_damping=(1.0, 1.0, 1.0),
        disable_collisions=bool(getattr(rbc, "disable_collisions", False)),
        joint_stop_erp=-1.0,
        joint_stop_cfm=-1.0,
        locked_joint_stop_erp=-1.0,
        locked_joint_stop_cfm=-1.0,
    )


def _build_non_collision_pairs(rigid_bodies, joints, object_to_rigid_index, distance_scale=1.5):
    """按「同组掩码 + 包围盒距离」求需要互不碰撞的刚体对。

    两个判定与原始实现完全一致：
      1. 关节两端：只要任一枚举方向被掩码放行，就强制互不碰撞（与距离无关）；
      2. 其余对：``|ca-cb| < distance_scale*(ra+rb)*0.5`` 时互不碰撞。
    逐对判定在刚体数较多时走 numpy 批量计算；numpy 不可用或规模很小则退回纯 Python。
    """
    count = len(rigid_bodies)
    order = []          # 位置 -> rigid.index
    centers = []        # (x, y, z) 纯浮点
    radii = []
    masks = []
    groups_of = []
    for rigid in rigid_bodies:
        pos = rigid.local_matrix.to_translation()
        order.append(rigid.index)
        centers.append((pos.x, pos.y, pos.z))
        radii.append(_rigid_range(rigid.obj))
        masks.append(int(rigid.no_collision_mask) & 0xFFFF)
        groups_of.append(max(0, min(15, int(rigid.collision_group_number))))
    position_of = {index: slot for slot, index in enumerate(order)}

    pairs = set()

    def allows_slots(sa, sb):
        return ((masks[sa] >> groups_of[sb]) & 1) or ((masks[sb] >> groups_of[sa]) & 1)

    # 关节对：与距离无关，只看会不会被枚举到
    for joint in joints:
        a = joint.rigid_a_index
        b = joint.rigid_b_index
        if a == b:
            continue
        sa = position_of.get(a)
        sb = position_of.get(b)
        if sa is None or sb is None:
            continue
        lo, hi = (a, b) if a < b else (b, a)
        if (lo, hi) in pairs:
            continue
        if allows_slots(sa, sb):
            joint.disable_collisions = True
            pairs.add((lo, hi))

    if count < 2:
        return sorted(pairs)

    np = None
    if count > 48:
        try:
            import numpy as _np
            np = _np
        except Exception:
            np = None

    if np is not None and count <= 1200:
        c = np.asarray(centers, dtype=np.float64)
        r = np.asarray(radii, dtype=np.float64)
        m = np.asarray(masks, dtype=np.int64)
        g = np.asarray(groups_of, dtype=np.int64)
        allowed = ((m[:, None] >> g[None, :]) & 1).astype(bool) | ((m[None, :] >> g[:, None]) & 1).astype(bool)
        delta = c[:, None, :] - c[None, :, :]
        dist2 = np.einsum("ijk,ijk->ij", delta, delta)
        thresh = distance_scale * (r[:, None] + r[None, :]) * 0.5
        hit = allowed & (dist2 < thresh * thresh)
        rows, cols = np.triu_indices(count, 1)
        chosen = hit[rows, cols]
        for sa, sb in zip(rows[chosen].tolist(), cols[chosen].tolist()):
            ia = order[sa]
            ib = order[sb]
            pairs.add((ia, ib) if ia < ib else (ib, ia))
        return sorted(pairs)

    add = pairs.add
    for sa in range(count):
        ax, ay, az = centers[sa]
        radius_a = radii[sa]
        for sb in range(sa + 1, count):
            if not allows_slots(sa, sb):
                continue
            bx, by, bz = centers[sb]
            dx = ax - bx
            dy = ay - by
            dz = az - bz
            distance2 = dx * dx + dy * dy + dz * dz
            max_distance = distance_scale * (radius_a + radii[sb]) * 0.5
            if distance2 < max_distance * max_distance:
                ia = order[sa]
                ib = order[sb]
                add((ia, ib) if ia < ib else (ib, ia))

    return sorted(pairs)


def _is_direct_parent_bone(armature, parent_name, child_name):
    if armature is None or not parent_name or not child_name or parent_name == child_name:
        return False
    pose_bones = getattr(armature, "pose", None)
    if pose_bones is None:
        return False
    child = armature.pose.bones.get(child_name)
    return child is not None and child.parent is not None and child.parent.name == parent_name


def _apply_dynamic_parent_chain_correction(rigid_bodies, joints, armature, settings):
    if not bool(getattr(settings, "dynamic_parent_chain_correction", True)):
        return 0

    corrected = set()
    by_index = {rigid.index: rigid for rigid in rigid_bodies}
    for joint in joints:
        rigid_a = by_index.get(joint.rigid_a_index)
        rigid_b = by_index.get(joint.rigid_b_index)
        if rigid_a is None or rigid_b is None:
            continue

        if (
            rigid_a.mode != MODE_STATIC
            and rigid_b.mode == MODE_DYNAMIC_BONE
            and _is_direct_parent_bone(armature, rigid_a.bone_name, rigid_b.bone_name)
        ):
            rigid_b.mode = MODE_DYNAMIC
            corrected.add(rigid_b.index)
        elif (
            rigid_b.mode != MODE_STATIC
            and rigid_a.mode == MODE_DYNAMIC_BONE
            and _is_direct_parent_bone(armature, rigid_b.bone_name, rigid_a.bone_name)
        ):
            rigid_a.mode = MODE_DYNAMIC
            corrected.add(rigid_a.index)

    return len(corrected)


def read_model(context_or_object, root=None, *, include_pairs=True,
               apply_parent_chain=True, apply_zone_rules=True,
               apply_hair_policy=True):
    """读取场景里的 mmd_tools 刚体/关节，构造 PmxModelData。

    参数（都保持默认，现有调用行为不变）：
      include_pairs       : 是否计算实时用的 non-collision pairs（最贵的步骤之一）。
                            烘焙只需要刚体/关节原始数据，可传 False 省 ~100ms。
      apply_parent_chain  : 是否把动态父链中的 type2 刚体降级为 type1（实时稳定性妥协）。
      apply_zone_rules    : 是否套用实时 zone rule 强度（烘焙 PMX 不使用）。
      apply_hair_policy   : 是否重排头发碰撞组（仅实时使用；烘焙必须保留原始 PMX 掩码）。
    """
    if root is None:
        if _mmd_type(context_or_object) == "ROOT" or hasattr(context_or_object, "matrix_world"):
            root = find_root_object(context_or_object)
        else:
            root = find_root_object(getattr(context_or_object, "active_object", None))
    if root is None:
        raise RuntimeError("No mmd_tools model root selected")

    armature = _find_armature(root)
    _by_type = _iter_by_mmd_types(root, ("RIGID_BODY", "JOINT"))
    rigid_objects = _by_type["RIGID_BODY"]
    joint_objects = _by_type["JOINT"]
    if not rigid_objects:
        raise RuntimeError("Selected model has no mmd_tools rigid bodies")

    rigid_bodies = []
    object_to_rigid_index = {}
    rigid_by_object = {}
    for index, obj in enumerate(rigid_objects):
        rigid = _read_rigid(root, armature, obj, index)
        rigid_bodies.append(rigid)
        object_to_rigid_index[obj] = index
        rigid_by_object[obj] = rigid

    joints = []
    for obj in joint_objects:
        joint = _read_joint(root, armature, obj, len(joints), object_to_rigid_index, rigid_by_object)
        if joint is not None:
            joints.append(joint)

    settings = _context_settings(context_or_object)
    if apply_parent_chain:
        parent_chain_corrections = _apply_dynamic_parent_chain_correction(rigid_bodies, joints, armature, settings)
    else:
        parent_chain_corrections = 0
    if apply_hair_policy:
        hair_self_collision_disabled = _apply_hair_self_collision_policy(rigid_bodies, settings)
    else:
        hair_self_collision_disabled = 0
    if include_pairs:
        non_collision_pairs = _build_non_collision_pairs(rigid_bodies, joints, object_to_rigid_index)
    else:
        non_collision_pairs = []
    if apply_zone_rules:
        matched_rules = _apply_zone_rules(
            PmxModelData(
                root=root,
                armature=armature,
                rigid_bodies=rigid_bodies,
                joints=joints,
                object_to_rigid_index=object_to_rigid_index,
                non_collision_pairs=non_collision_pairs,
            ),
            settings,
        )
    else:
        matched_rules = []

    model = PmxModelData(
        root=root,
        armature=armature,
        rigid_bodies=rigid_bodies,
        joints=joints,
        object_to_rigid_index=object_to_rigid_index,
        non_collision_pairs=non_collision_pairs,
    )
    setattr(model, "zone_rules", matched_rules)
    setattr(model, "parent_chain_corrections", parent_chain_corrections)
    setattr(model, "hair_self_collision_disabled", hair_self_collision_disabled)
    return model


def bone_model_matrix(model, bone_name):
    return _bone_model_matrix(model.root, model.armature, bone_name)


def bone_rest_model_matrix(model, bone_name):
    return _bone_rest_model_matrix(model.root, model.armature, bone_name)


def diagnose_model(context_or_object, root=None):
    if root is None:
        if _mmd_type(context_or_object) == "ROOT" or hasattr(context_or_object, "matrix_world"):
            root = find_root_object(context_or_object)
        else:
            root = find_root_object(getattr(context_or_object, "active_object", None))

    report = {
        "root": root,
        "armature": _find_armature(root) if root is not None else None,
        "rigid_count": 0,
        "joint_count": 0,
        "static_count": 0,
        "dynamic_count": 0,
        "dynamic_bone_count": 0,
        "invalid_joint_count": 0,
        "warnings": [],
        "errors": [],
    }

    if root is None:
        report["errors"].append("No mmd_tools model root selected")
        return report

    rigid_objects = list(_iter_by_mmd_type(root, "RIGID_BODY"))
    joint_objects = list(_iter_by_mmd_type(root, "JOINT"))
    report["rigid_count"] = len(rigid_objects)
    report["joint_count"] = len(joint_objects)

    if not rigid_objects:
        report["errors"].append("Selected model has no mmd_tools rigid bodies")
        report["warnings"].append("Check whether the model was imported with mmd_tools rigid bodies enabled")
        return report

    rigid_by_object = {}
    object_to_rigid_index = {}
    for index, obj in enumerate(rigid_objects):
        rigid = _read_rigid(root, report["armature"], obj, index)
        rigid_by_object[obj] = rigid
        object_to_rigid_index[obj] = index
        if rigid.mode == MODE_STATIC:
            report["static_count"] += 1
        elif rigid.mode == MODE_DYNAMIC:
            report["dynamic_count"] += 1
        elif rigid.mode == MODE_DYNAMIC_BONE:
            report["dynamic_bone_count"] += 1

    for obj in joint_objects:
        rbc = getattr(obj, "rigid_body_constraint", None)
        if rbc is None or rbc.object1 not in object_to_rigid_index or rbc.object2 not in object_to_rigid_index:
            report["invalid_joint_count"] += 1

    if report["invalid_joint_count"]:
        report["warnings"].append(f"{report['invalid_joint_count']} joint(s) do not reference two valid rigid bodies")

    if report["dynamic_count"] == 0 and report["dynamic_bone_count"] == 0:
        report["warnings"].append("No dynamic rigid bodies were detected; the model may only contain static collision parts")

    if report["armature"] is None:
        report["warnings"].append("No armature was found under the mmd_tools root")

    return report

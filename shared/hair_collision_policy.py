# SPDX-License-Identifier: GPL-3.0-or-later
"""头发自碰撞策略：把"头发之间互撞"单独关掉，同时完整保留"头发-身体"碰撞。

为什么需要这一层（实测数据，涅缇娅_泛用式 451 刚体 / 668 关节）：

  * 静止时发梢出现 1.5~2 Hz、振幅 7~9 cm 的持续自激摆动（0.0122 m/帧），永不衰减；
  * 把头发刚体的碰撞整体关掉 → 0.0004 m/帧（30 倍改善），裙子/夹克不动；
  * 只关"头发-头发"（保持头发-身体）→ 0.0004 m/帧，跟随幅度不变。

成因：PMX 相邻发丝间距 ~2 cm，而 Bullet 默认 collision margin 0.04 m 会给每个头
发形状再胖 4 cm，导致相邻发丝永远互相穿透，求解器每一步都在推开彼此，形成极限环。

实现方式：PMX 的碰撞过滤只有"组 + 16 位掩码"这一个粒度，而模型里没有"纯头发组"
（实测 0/1/2/4/6 组都是头发+身体混在一起），所以按组清位会连带把头发-身体也关掉。
这里的做法是把所有头发刚体搬到一个空闲组 H：

  * 头发刚体：group = H，掩码 bitH 置 1（头发之间不碰撞）；
  * 身体刚体：若它原来与头发所在的组碰撞，则把 bitH 清 0（继续和头发碰撞）。

实时、Physics IR、烘焙 PMX 导出三处都调用同一个函数，保证两条路径的碰撞图完全一致。
"""

HAIR_NAME_HINTS = ("发", "髮", "髪", "hair", "Hair", "HAIR", "かみ", "カミ", "ヘア")


def is_hair_name(name):
    text = str(name or "")
    return any(hint in text for hint in HAIR_NAME_HINTS)


def apply_hair_self_collision_policy(entries, hair_self_collision=False, mask_is_collide=False):
    """就地修改 ``entries`` 里每项的 group / mask。

    ``entries`` 是可变映射列表，每项至少有 ``name`` / ``group`` / ``mask`` 三个键。
    ``mask`` 默认按"屏蔽位"解释（bit=1 表示不与第 i 组碰撞，实时侧 no_collision_mask
    就是这个方向）；烘焙 PMX 导出里的 mask 是 saba 直接当 Bullet 碰撞掩码用的
    "可碰撞位"（mmd_tools bool 为 False 的位），传 ``mask_is_collide=True``。
    返回 (改动的头发刚体数, 使用的头发组号或 None)。
    """
    hair_entries = [entry for entry in entries if is_hair_name(entry.get("name"))]
    if not hair_entries:
        return 0, None
    if hair_self_collision:
        return 0, None

    used_groups = {int(entry.get("group", 0)) for entry in entries}
    hair_group = None
    for candidate in range(0, 16):
        if candidate not in used_groups:
            hair_group = candidate
            break
    if hair_group is None:
        # 16 个组全被占用：退化为"不改"，交给调用方决定是否用显式 pair 兜底
        return 0, None

    original_hair_groups = {int(entry.get("group", 0)) for entry in hair_entries}
    hair_ids = {id(entry) for entry in hair_entries}

    if mask_is_collide:
        for entry in entries:
            entry["mask"] = (~int(entry.get("mask", 0))) & 0xFFFF

    for entry in entries:
        mask = int(entry.get("mask", 0)) & 0xFFFF
        if id(entry) in hair_ids:
            entry["group"] = hair_group
            entry["mask"] = (mask | (1 << hair_group)) & 0xFFFF
            continue
        # 身体刚体：原来会和头发组碰撞的，改后要继续和 H 组碰撞
        collides_with_hair = any(((mask >> group) & 1) == 0 for group in original_hair_groups)
        if collides_with_hair:
            entry["mask"] = (mask & ~(1 << hair_group)) & 0xFFFF

    if mask_is_collide:
        for entry in entries:
            entry["mask"] = (~int(entry.get("mask", 0))) & 0xFFFF

    return len(hair_entries), hair_group
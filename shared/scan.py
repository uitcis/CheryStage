"""共享模型扫描。

只做"有没有、有多少"的轻量盘点，供统一面板显示；不构建物理数据。
真正的刚体/关节数据由两个子系统各自读取：
    realtime/physics/pmx_data_reader.py
    workflow/mmd_bake/scene_model.py
"""


def find_mmd_roots():
    """返回场景中的 mmd_tools 模型根对象（mmd_type == 'ROOT'）。"""
    import bpy

    roots = []
    for obj in bpy.context.scene.objects:
        if getattr(obj, "mmd_type", "") != "ROOT":
            continue
        if not hasattr(obj, "mmd_root"):
            continue
        roots.append(obj)
    return roots


def find_armature(root):
    """在模型根下找到骨架对象；找不到返回 None。"""
    if root is None:
        return None
    for child in root.children_recursive:
        if getattr(child, "type", None) == "ARMATURE":
            return child
    return None


def count_children(root, mmd_type):
    if root is None:
        return 0
    return sum(1 for child in root.children_recursive if getattr(child, "mmd_type", "") == mmd_type)


def summarize(root):
    """返回单个模型的盘点结果。"""
    armature = find_armature(root)
    return {
        "name": getattr(root, "name", ""),
        "armature": getattr(armature, "name", "") if armature else "",
        "bones": len(armature.pose.bones) if armature else 0,
        "rigid_bodies": count_children(root, "RIGID_BODY"),
        "joints": count_children(root, "JOINT"),
    }


def summarize_scene():
    """返回场景中所有 mmd_tools 模型的盘点结果列表。"""
    return [summarize(root) for root in find_mmd_roots()]

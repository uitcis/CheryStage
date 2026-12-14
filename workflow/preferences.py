"""MMD Studio 插件偏好设置（只保留烘焙相关的卸载入口）。"""

import os
import shutil
from typing import Set
import bpy


class MMDSTUDIO_OT_uninstall_self(bpy.types.Operator):
    """彻底卸载 MMD Studio 扩展"""

    bl_idname = "mmd_studio.uninstall_self"
    bl_label = "彻底卸载 MMD Studio"
    bl_options = {"INTERNAL"}

    def execute(self, context: bpy.types.Context) -> Set[str]:
        pkg_id = __package__.split(".")[0] if "." in __package__ else "mmd_studio"
        uninstalled = False
        prefs = context.preferences

        if hasattr(prefs, "extensions") and hasattr(prefs.extensions, "repos"):
            for idx, repo in enumerate(prefs.extensions.repos):
                ext_dir = os.path.join(repo.directory, pkg_id)
                if os.path.exists(ext_dir):
                    try:
                        bpy.ops.extensions.package_uninstall(repo_index=idx, pkg_id=pkg_id)
                        uninstalled = True
                        break
                    except Exception:
                        pass

        if not uninstalled:
            import addon_utils
            addon_utils.disable(pkg_id)
            try:
                bpy.ops.preferences.addon_remove(module=pkg_id)
                uninstalled = True
            except Exception:
                pkg_dir = os.path.dirname(os.path.abspath(__file__))
                if os.path.exists(pkg_dir) and pkg_dir.endswith(pkg_id):
                    try:
                        shutil.rmtree(pkg_dir)
                        uninstalled = True
                    except Exception:
                        pass

        self.report({"INFO"}, "MMD Studio 已卸载")
        return {"FINISHED"}


class MMDStudioPreferences(bpy.types.AddonPreferences):
    bl_idname = __package__.split(".")[0] if "." in __package__ else __package__

    def draw(self, context):
        layout = self.layout
        header = layout.box()
        header.label(text="MMD Studio —— 实时物理 + 物理烘焙", icon="COMMUNITY")

        tips = layout.box()
        tips.label(text="用法", icon="INFO")
        col = tips.column(align=True)
        col.label(text="1. mmd_tools 导入 PMX / VMD", icon="DOT")
        col.label(text="2. 侧栏「实时物理」：选模型 → 开始，边播边调", icon="DOT")
        col.label(text="3. 侧栏「物理烘焙」：选中模型 → 烘焙，写进关键帧", icon="DOT")

        box = layout.box()
        box.label(text="卸载", icon="TRASH")
        box.operator(MMDSTUDIO_OT_uninstall_self.bl_idname, icon="X")


def register():
    bpy.utils.register_class(MMDSTUDIO_OT_uninstall_self)
    bpy.utils.register_class(MMDStudioPreferences)


def unregister():
    bpy.utils.unregister_class(MMDStudioPreferences)
    bpy.utils.unregister_class(MMDSTUDIO_OT_uninstall_self)

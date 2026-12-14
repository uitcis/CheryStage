"""实时物理面板 —— 全部功能收成一条路径：选模型 → 开始 / 停止。

只在侧栏留两块：本面板（实时）与下方「物理烘焙」面板。
其余参数（时间步、求解迭代、重力、抖动质量、DLL 路径）收进默认折叠的「高级」。
"""

import bpy

from ..physics import physics_sync

try:
    from ...shared import native as shared_native
except Exception:  # 共享层缺席时不影响面板绘制
    shared_native = None


class PMXPHYSICS_PT_main(bpy.types.Panel):
    bl_idname = "PMXPHYSICS_PT_main"
    bl_label = "实时物理"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "MMD Studio"
    bl_order = 10

    def draw(self, context):
        settings = context.scene.pmx_physics
        layout = self.layout
        running = settings.is_running or physics_sync.is_active()

        # ---- 运行控制：只有开始 / 停止 ----
        row = layout.row(align=True)
        row.scale_y = 1.4
        sub = row.row(align=True)
        sub.enabled = not running
        sub.operator("pmx_physics.start", icon="PLAY", text="开始")
        sub = row.row(align=True)
        sub.enabled = running
        sub.operator("pmx_physics.stop", icon="PAUSE", text="停止")

        row = layout.row(align=True)
        row.operator("pmx_physics.reset", icon="FILE_REFRESH", text="重置")
        row.operator("pmx_physics.step", icon="FRAME_NEXT", text="单步")

        row = layout.row(align=True)
        row.prop(settings, "timeline_mode", text="跟随时间轴（播放动画时物理生效）")

        if not settings.timeline_mode:
            layout.label(text="未跟随时间轴：播放动画时物理不会推进", icon="ERROR")

        layout.label(text=settings.status or ("运行中" if running else "就绪"),
                     icon="CHECKMARK" if running else "INFO")

        # ---- 模型 ----
        box = layout.box()
        box.label(text="模型", icon="ARMATURE_DATA")
        col = box.column(align=True)
        col.prop(settings, "model_root", text="")
        col.operator("pmx_physics.use_active_model", text="用当前选中的模型", icon="IMPORT")

        slots = list(getattr(settings, "model_roots", []))
        if slots:
            col = box.column(align=True)
            col.label(text=f"已加载 {len(slots)} 个模型（多模型同时跑）")
            for index, item in enumerate(slots):
                row = col.row(align=True)
                row.prop(item, "enabled", text="")
                row.prop(item, "root", text="")
                op = row.operator("pmx_physics.remove_model_slot", text="", icon="X")
                op.index = index
            box.operator("pmx_physics.clear_model_slots", text="清空模型列表", icon="TRASH")

        if shared_native is not None:
            try:
                lib = shared_native.binary_status()["pmx_bullet"]
            except Exception:
                lib = None
            if not lib:
                col = layout.column(align=True)
                col.label(text="Bullet 运行时缺失，实时物理不可用", icon="ERROR")
                col.label(text=shared_native.missing_library_hint(), icon="INFO")

        # ---- 高级（默认折叠）----
        header, body = layout.panel("PMXPHYSICS_PT_advanced", default_closed=True)
        header.label(text="高级")
        if body is None:
            return
        col = body.column(align=True)
        col.prop(settings, "fixed_timestep_preset")
        if settings.fixed_timestep_preset == "CUSTOM":
            col.prop(settings, "fixed_timestep")
        col.prop(settings, "max_substeps")
        col.prop(settings, "solver_iterations")
        col.prop(settings, "gravity_scale")
        row = col.row(align=True)
        row.prop(settings, "quality_preset")
        row.operator("pmx_physics.apply_quality_preset", text="", icon="CHECKMARK")
        col.prop(settings, "dll_path")

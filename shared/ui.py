"""统一入口面板。

放在 3D 视图侧栏 "MMD Studio" 标签页的最上方，负责：
    - 显示两个原生组件是否就位（缺失时给出构建提示，而不是静默失败）
    - 显示后端仲裁状态（谁在跑）
    - 一键盘点场景里的 mmd_tools 模型（骨骼/刚体/关节数量）

两个子系统的详细面板仍在同一个标签页内，作为下方子面板存在。
"""

import bpy

from . import backend, bake_inprocess, native, scan

SCAN_TEXT_KEY = "mmd_studio_scan_text"


class MMDSTUDIO_OT_scan_scene(bpy.types.Operator):
    """盘点场景中的 mmd_tools 模型（骨骼 / 刚体 / 关节）"""

    bl_idname = "mmd_studio.scan_scene"
    bl_label = "扫描场景模型"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        summaries = scan.summarize_scene()
        if not summaries:
            context.scene[SCAN_TEXT_KEY] = "未找到 mmd_tools 模型（需先用 mmd_tools 导入 PMX）"
            self.report({"WARNING"}, "未找到 mmd_tools 模型")
            return {"FINISHED"}

        lines = []
        for item in summaries:
            head = f"{item['name']}  [{item['armature'] or '无骨架'}]"
            lines.append(head)
            lines.append(
                f"    骨骼 {item['bones']} / 刚体 {item['rigid_bodies']} / 关节 {item['joints']}"
            )
        context.scene[SCAN_TEXT_KEY] = "\n".join(lines)
        self.report({"INFO"}, f"找到 {len(summaries)} 个模型")
        return {"FINISHED"}


class MMDSTUDIO_OT_use_realtime_bake(bpy.types.Operator):
    """烘焙器缺失时的可用退路：把当前模型注册到实时物理，用进程内 Bullet 烘焙"""

    bl_idname = "mmd_studio.use_realtime_bake"
    bl_label = "改用实时模块烘焙"
    bl_options = {"REGISTER"}

    def execute(self, context):
        try:
            result = bpy.ops.pmx_physics.add_active_model()
        except Exception as exc:  # 实时子系统未加载或模型不是 mmd_tools 模型
            self.report({"ERROR"}, f"注册模型失败：{exc}")
            return {"CANCELLED"}
        if "FINISHED" not in result:
            self.report({"ERROR"}, "未能注册当前模型，请先选中 MMD 模型根对象")
            return {"CANCELLED"}
        self.report({"INFO"}, "已注册到实时物理：在「PMX Physics」面板点 Bake 即可烘焙")
        return {"FINISHED"}


class MMDSTUDIO_PT_overview(bpy.types.Panel):
    bl_idname = "MMDSTUDIO_PT_overview"
    bl_label = "MMD Studio 概览"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "MMD Studio"
    bl_order = 0

    def draw(self, context):
        layout = self.layout

        # ---- 原生组件 ----
        box = layout.box()
        box.label(text="原生组件", icon="PLUGIN")
        status = native.binary_status()
        lib = status["pmx_bullet"]
        baker = status["mmdbake"]

        row = box.row()
        row.label(text="Bullet 运行时", icon="CHECKMARK" if lib else "ERROR")
        if lib:
            row.label(text=lib.rsplit("\\", 1)[-1].rsplit("/", 1)[-1])
        else:
            col = box.column(align=True)
            col.label(text=native.missing_library_hint(), icon="INFO")
            col.label(text="实时物理与进程内烘焙不可用")

        row = box.row()
        row.label(text="烘焙器", icon="CHECKMARK" if baker else "ERROR")
        if baker:
            row.label(text=baker.rsplit("\\", 1)[-1].rsplit("/", 1)[-1])
        else:
            col = box.column(align=True)
            col.label(text=native.missing_baker_hint(), icon="INFO")
            col.label(text="可改用实时物理模块的进程内烘焙")
            col.operator("mmd_studio.use_realtime_bake", icon="PHYSICS")

        # ---- 后端仲裁 ----
        box = layout.box()
        box.label(text="运行状态", icon="PHYSICS")
        st = backend.state(context)
        box.label(text=backend.status_text(context))
        if st is not None and st.blocked_reason:
            box.label(text=st.blocked_reason, icon="ERROR")
        sub = box.row(align=True)
        sub.label(text="实时：" + ("运行中" if backend.realtime_running(context) else "停"))
        sub.label(text="烘焙：" + ("运行中" if backend.bake_running(context) else "停"))

        # ---- 场景盘点 ----
        box = layout.box()
        box.label(text="场景模型", icon="ARMATURE_DATA")
        box.operator("mmd_studio.scan_scene", icon="VIEWZOOM")
        text = context.scene.get(SCAN_TEXT_KEY, "")
        if text:
            col = box.column(align=True)
            for line in text.splitlines():
                col.label(text=line)

        # ---- 进程内烘焙 ----
        box = layout.box()
        box.label(text="物理烘焙（进程内）", icon="PHYSICS")
        col = box.column(align=True)
        col.operator("mmd_studio.bake_inprocess", icon="REC")
        probe = col.operator("mmd_studio.bake_inprocess", text="只测 30 帧（不写关键帧）", icon="TIME")
        probe.probe = True
        col.label(text="用包内的 Bullet 库直接算，不需要 mmdbake")
        last = context.scene.get("mmd_studio_last_bake", "")
        if last:
            col.label(text=str(last))

        box = layout.box()
        box.label(text="使用顺序", icon="INFO")
        col = box.column(align=True)
        col.label(text="1. mmd_tools 导入 PMX / VMD")
        col.label(text="2. 实时模式：下方「PMX Physics」面板预览与调参")
        col.label(text="3. 定稿后：下方「MMD 物理烘焙」烘焙进关键帧")
        col.label(text="4. 导出 FBX → 引擎；或用「渲染导出」出片")


CLASSES = (
    MMDSTUDIO_OT_scan_scene,
    MMDSTUDIO_OT_use_realtime_bake,
    bake_inprocess.MMDSTUDIO_OT_bake_inprocess,
    MMDSTUDIO_PT_overview,
)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)


def unregister():
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)

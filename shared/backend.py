"""后端仲裁。

两个子系统都会写同一根骨架的 pose bone，并且都会临时静音 mmd_tools 的
``mmd_tools_rigid_track`` 约束。任其同时运行会互相覆盖结果、并让约束的
静音状态错乱，因此这里提供唯一的互斥闸门：

    实时物理（realtime） 与 离线烘焙（workflow/mmd_bake） 同一时刻只允许一个。

调用方约定：
    开始实时模拟前 -> claim_realtime()，返回 False 就不要启动
    开始烘焙前     -> claim_bake()
    结束/取消/异常 -> release_realtime() / release_bake()

状态存在 Scene 上（SKIP_SAVE），不写入 .blend 文件。
"""

import bpy
from bpy.props import BoolProperty, StringProperty

SCENE_ATTR = "mmd_studio_backend"


class MMDSTUDIO_BackendState(bpy.types.PropertyGroup):
    realtime_active: BoolProperty(
        name="Realtime Active",
        description="实时物理正在运行",
        default=False,
        options={"SKIP_SAVE"},
    )
    bake_active: BoolProperty(
        name="Bake Active",
        description="离线烘焙正在运行",
        default=False,
        options={"SKIP_SAVE"},
    )
    blocked_reason: StringProperty(
        name="Blocked Reason",
        default="",
        options={"SKIP_SAVE"},
    )


def state(context=None):
    """返回后端状态 PropertyGroup；场景不可用时返回 None。"""
    context = context or bpy.context
    scene = getattr(context, "scene", None)
    if scene is None:
        return None
    return getattr(scene, SCENE_ATTR, None)


def realtime_running(context=None):
    st = state(context)
    return bool(st.realtime_active) if st else False


def bake_running(context=None):
    st = state(context)
    return bool(st.bake_active) if st else False


def claim_realtime(context=None):
    """申请进入实时物理。返回 (是否允许, 拒绝原因)。"""
    st = state(context)
    if st is None:
        return True, ""
    if st.bake_active:
        st.blocked_reason = "物理烘焙正在进行，请先等待完成或取消"
        return False, st.blocked_reason
    st.realtime_active = True
    st.blocked_reason = ""
    return True, ""


def release_realtime(context=None):
    st = state(context)
    if st is not None:
        st.realtime_active = False


def claim_bake(context=None):
    """申请进入离线烘焙。返回 (是否允许, 拒绝原因)。"""
    st = state(context)
    if st is None:
        return True, ""
    if st.realtime_active:
        st.blocked_reason = "实时物理正在运行，请先 Stop 再烘焙"
        return False, st.blocked_reason
    st.bake_active = True
    st.blocked_reason = ""
    return True, ""


def release_bake(context=None):
    st = state(context)
    if st is not None:
        st.bake_active = False


def status_text(context=None):
    """给面板用的一行状态描述。"""
    st = state(context)
    if st is None:
        return "场景不可用"
    if st.realtime_active:
        return "实时物理运行中"
    if st.bake_active:
        return "物理烘焙运行中"
    return "空闲"


CLASSES = (MMDSTUDIO_BackendState,)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    setattr(
        bpy.types.Scene,
        SCENE_ATTR,
        bpy.props.PointerProperty(type=MMDSTUDIO_BackendState),
    )


def unregister():
    if hasattr(bpy.types.Scene, SCENE_ATTR):
        delattr(bpy.types.Scene, SCENE_ATTR)
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)

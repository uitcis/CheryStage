"""MMD Studio —— MMD 物理与工作流一体化 Blender 扩展。

结构：
    realtime/   实时物理（源自 MikuMikuPhysics 2.2，GPL-3.0-or-later）
    workflow/   物理烘焙（源自 CheryStage 2.0，GPL-2.0-or-later）
    shared/     共享层：原生组件解析、后端仲裁

界面只有两块：侧栏「实时物理」与「物理烘焙」。

许可证：本合并作品整体按 GPL-3.0-or-later 分发（GPL-2.0-or-later 允许升级到 GPL-3.0）。
完整许可证文本见 licenses/ 目录。
"""

bl_info = {
    "name": "MMD Studio",
    "author": "克里斯提亚娜 (MikuMikuPhysics), Chery (CheryStage)",
    "version": (1, 0, 24),
    "blender": (5, 0, 0),
    "location": "View3D > Sidebar > MMD Studio",
    "description": "MMD 物理：一个实时、一个烘焙",
    "category": "Animation",
    "license": "GPL-3.0-or-later",
}

import os

# 原生层锁定关节回拉强度。1.0.16 重编 pmx_bullet.dll 时默认值从 0.15 改成 0.40，
# 但那次调参是在后来被判定为“碰撞掩码整体反转”的错误状态下进行的。掩码与关节
# 参数恢复 1.0.10 语义后，0.40 会明显改变摆动幅度；0.15 的无头结果与 1.0.10 逐帧
# 一致（静止抖动/摆动跟随）。DLL 在创建 PmxWorld 时读取本变量，必须在原生库加载
# 前设置；外部已显式设置 PMX_PULLBACK_STRENGTH 时不覆盖。
os.environ.setdefault("PMX_PULLBACK_STRENGTH", "0.15")

import bpy

from .shared import backend as shared_backend

_realtime_registered = False
_workflow_registered = False


def _register_realtime():
    global _realtime_registered
    if _realtime_registered:
        return
    from .realtime import register as register_realtime

    try:
        register_realtime()
        _realtime_registered = True
    except Exception as exc:  # 单个子系统失败不应拖垮整个插件
        print(f"[MMD Studio] 实时物理子系统注册失败: {exc!r}")


def _register_workflow():
    global _workflow_registered
    if _workflow_registered:
        return
    from .workflow import register as register_workflow

    try:
        register_workflow()
        _workflow_registered = True
    except Exception as exc:
        print(f"[MMD Studio] 烘焙/工作流子系统注册失败: {exc!r}")


def _unregister_realtime():
    global _realtime_registered
    if not _realtime_registered:
        return
    from .realtime import unregister as unregister_realtime

    try:
        unregister_realtime()
    except Exception as exc:
        print(f"[MMD Studio] 实时物理子系统反注册异常: {exc!r}")
    finally:
        _realtime_registered = False


def _unregister_workflow():
    global _workflow_registered
    if not _workflow_registered:
        return
    from .workflow import unregister as unregister_workflow

    try:
        unregister_workflow()
    except Exception as exc:
        print(f"[MMD Studio] 烘焙/工作流子系统反注册异常: {exc!r}")
    finally:
        _workflow_registered = False


def register():
    # 共享层先就位：两个子系统也可能查询后端仲裁结果。
    shared_backend.register()
    _register_realtime()
    _register_workflow()


def unregister():
    # 逆序：先停子系统（会停掉正在运行的物理/烘焙），再拆共享层。
    _unregister_workflow()
    _unregister_realtime()
    shared_backend.unregister()


if __name__ == "__main__":
    register()

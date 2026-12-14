"""CheryStage 物理烘焙 —— MMD 风格的 Bullet 物理，由外部求解器烘焙成关键帧。"""

bl_info = {
    "name": "CheryStage Physics Bake",
    "author": "Chery",
    "version": (2, 0, 0),
    "blender": (5, 0, 0),
    "location": "View3D > Sidebar > MMD Studio > 物理烘焙",
    "description": "把 MMD 物理离线烘焙成关键帧（唯一保留的烘焙路径）",
    "warning": "",
    "doc_url": "",
    "category": "Animation",
}

import bpy
from . import preferences
from . import mmd_bake


def register():
    preferences.register()
    mmd_bake.register()


def unregister():
    mmd_bake.unregister()
    preferences.unregister()


if __name__ == "__main__":
    register()

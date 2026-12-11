"""跨平台原生组件解析。

设计目标：插件在任意平台都能加载。找不到对应平台的原生二进制时，
只把某个后端标记为不可用并给出构建提示，而不是让整个扩展导入失败。

目录约定（随扩展打包）：
    native/bin/windows-x64/pmx_bullet.dll
    native/bin/windows-x64/mmdbake.exe
    native/bin/linux-x64/libpmx_bullet.so      + mmdbake
    native/bin/macos-x64/libpmx_bullet.dylib   + mmdbake
    native/bin/macos-arm64/...
"""

import os
import platform as _platform
import sys
from pathlib import Path

IS_WINDOWS = os.name == "nt"
IS_MACOS = sys.platform == "darwin"
IS_LINUX = not IS_WINDOWS and not IS_MACOS


def _arch_tag():
    machine = (_platform.machine() or "").lower()
    if machine in {"arm64", "aarch64"}:
        return "arm64"
    return "x64"


ARCH_TAG = _arch_tag()
OS_TAG = "windows" if IS_WINDOWS else ("macos" if IS_MACOS else "linux")
PLATFORM_TAG = f"{OS_TAG}-{ARCH_TAG}"

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
BIN_ROOT = PACKAGE_ROOT / "native" / "bin"

#: 动态库文件名（按平台优先顺序）
LIB_FILENAMES = {
    "windows": ("pmx_bullet.dll",),
    "macos": ("libpmx_bullet.dylib", "pmx_bullet.dylib"),
    "linux": ("libpmx_bullet.so", "pmx_bullet.so"),
}

#: 烘焙器文件名（无扩展名的 POSIX 版本排在后面）
BAKER_FILENAMES = ("mmdbake.exe", "mmdbake")


def _candidate_dirs():
    """按优先级返回原生组件目录。

    arm64 平台允许回退到 x64 产物：Windows ARM 有 x64 模拟，macOS 有 Rosetta 2。
    最后再兜底查 BIN_ROOT 本身，方便把二进制平铺放置。
    """
    dirs = [BIN_ROOT / PLATFORM_TAG]
    if ARCH_TAG == "arm64":
        if IS_WINDOWS:
            dirs.append(BIN_ROOT / "windows-x64")
        elif IS_MACOS:
            dirs.append(BIN_ROOT / "macos-x64")
    dirs.append(BIN_ROOT)
    return dirs


def _find_lib():
    names = LIB_FILENAMES.get(OS_TAG)
    if not names:
        return ""
    for directory in _candidate_dirs():
        for name in names:
            candidate = directory / name
            if candidate.is_file():
                return str(candidate)
    return ""


def _find_baker():
    for directory in _candidate_dirs():
        for name in BAKER_FILENAMES:
            candidate = directory / name
            if candidate.is_file():
                return str(candidate)
    return ""


def find_bullet_library():
    """返回 pmx_bullet 动态库的绝对路径；当前平台没有产物时返回空串。"""
    return _find_lib()


def find_baker():
    """返回 mmdbake 可执行文件的绝对路径；当前平台没有产物时返回空串。"""
    return _find_baker()


def popen_kwargs():
    """启动烘焙进程的跨平台参数。

    Windows 用 CREATE_NO_WINDOW 避免弹控制台；POSIX 不需要额外参数。
    """
    kwargs = {}
    if IS_WINDOWS:
        import subprocess

        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        if flags:
            kwargs["creationflags"] = flags
    return kwargs


def binary_status():
    """供统一面板显示：返回 dict，键为组件名，值为路径或空串。"""
    return {
        "pmx_bullet": find_bullet_library(),
        "mmdbake": find_baker(),
    }


def missing_library_hint():
    if IS_WINDOWS:
        return "在 native/src 下执行 CMake 生成 pmx_bullet.dll 后放入 native/bin/windows-x64/"
    return (
        f"当前平台（{PLATFORM_TAG}）暂无预编译库。请编译 native/src/pmx_bullet_api.cpp "
        f"为 {LIB_FILENAMES.get(OS_TAG, ('libpmx_bullet.so',))[0]} 后放入 "
        f"native/bin/{PLATFORM_TAG}/"
    )


def missing_baker_hint():
    if IS_WINDOWS:
        return "请运行 tools/build_native.py 编译 mmdbake.exe 到 native/bin/windows-x64/"
    return (
        f"当前平台（{PLATFORM_TAG}）暂无预编译烘焙器。请在 native/mmdbake 下用系统编译器"
        f"构建 mmdbake 后放入 native/bin/{PLATFORM_TAG}/；"
        "或改用实时物理模块的进程内烘焙作为替代。"
    )

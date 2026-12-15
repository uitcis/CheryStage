cmake_minimum_required(VERSION 3.20)
project(pmx_bullet LANGUAGES CXX)

# 一条命令产出 pmx_bullet 动态库：不再要求预先编译好的 Bullet 静态库。
# 旧版写法用 find_library 找 libBulletDynamics 等，在 Windows 上会因
# MSVC / MinGW 命名与目录差异频繁失败，且必须"先编 Bullet 再编插件"两步。
#
# 用法：
#   cmake -S native/src -B build/pmx_bullet -DBULLET_ROOT=<bullet3-2.82 源码目录>
#   cmake --build build/pmx_bullet --config Release
#
# BULLET_ROOT 既可以指向仓库根（含 src/LinearMath），也可以指向已安装前缀。

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)   # 静态库会被链进 .so/.dylib，必须带 PIC

if(NOT DEFINED BULLET_ROOT)
    message(FATAL_ERROR "Set BULLET_ROOT to a Bullet 2.82 (r2704) source tree, e.g. -DBULLET_ROOT=../bullet3")
endif()

if(EXISTS "${BULLET_ROOT}/src/LinearMath")
    set(BULLET_SRC "${BULLET_ROOT}/src")
elseif(EXISTS "${BULLET_ROOT}/LinearMath")
    set(BULLET_SRC "${BULLET_ROOT}")
else()
    message(FATAL_ERROR "LinearMath not found under BULLET_ROOT=${BULLET_ROOT}")
endif()

# ---- Bullet：只编 MMD 物理用得到的三个子库 ----
file(GLOB_RECURSE BULLET_SOURCES
    ${BULLET_SRC}/LinearMath/*.cpp
    ${BULLET_SRC}/BulletCollision/*.cpp
    ${BULLET_SRC}/BulletDynamics/*.cpp)

add_library(bullet_static STATIC ${BULLET_SOURCES})
target_include_directories(bullet_static PUBLIC ${BULLET_SRC})
# BT_NO_PROFILE：btQuickprof 的 CProfileManager 用全局 CurrentNode，且 BT_PROFILE/Stop_Profile
# 在并行求解的工作线程里会同时走 Start/Stop，把 CurrentNode 踩成空 —— 主线程下一次
# BT_PROFILE（例如 updateAabbs 开头）就会解引用空指针，报 access violation reading 0x0。
# 插件从不读取剖析数据，直接关掉：既修掉这个崩溃，也省掉每次调用的开销。
target_compile_definitions(bullet_static PUBLIC BT_THREADSAFE=1 BT_NO_PROFILE)
if(MSVC)
    target_compile_options(bullet_static PRIVATE /w)
else()
    target_compile_options(bullet_static PRIVATE -w)
endif()

# ---- 插件薄接口 ----
add_library(pmx_bullet SHARED pmx_bullet_api.cpp mt_world.cpp)
target_link_libraries(pmx_bullet PRIVATE bullet_static)
if(MSVC)
    # 源码是 UTF-8（含中文注释），必须让 MSVC 按 UTF-8 解析，否则代码页 936 会解析出错
    target_compile_options(pmx_bullet PRIVATE /utf-8)
    # 诊断构建：-DPMX_MT_SEH_DIAG=ON 时打开 SEH 捕获，并产出 map 供地址离线定位
    option(PMX_MT_SEH_DIAG "Capture structured exceptions in mt solver and emit a linker map" OFF)
    if(PMX_MT_SEH_DIAG)
        target_compile_definitions(pmx_bullet PRIVATE PMX_MT_SEH_DIAG)
        target_link_options(pmx_bullet PRIVATE "/MAP:${CMAKE_BINARY_DIR}/pmx_bullet.map" "/MAPINFO:EXPORTS")
        # 诊断构建同时产出 PDB，便于 dumpbin /SYMBOLS 把崩溃 RVA 精确解析到函数
        target_compile_options(pmx_bullet PRIVATE /Zi)
        target_link_options(pmx_bullet PRIVATE /DEBUG /DEBUGTYPE:cv /OPT:REF)
    endif()
endif()
if(WIN32)
    find_package(Threads REQUIRED)
    target_link_libraries(pmx_bullet PRIVATE Threads::Threads)
endif()

# 输出名固定，Python 侧按平台名查找（shared/native.py 的 LIB_FILENAMES）
set_target_properties(pmx_bullet PROPERTIES
    OUTPUT_NAME "pmx_bullet"
    PREFIX "")   # 让 Linux/macOS 也得到 pmx_bullet.so / pmx_bullet.dylib，方便 ctypes 统一查找

if(MINGW)
    # 不依赖用户机器上的 libgcc/libstdc++ DLL
    target_link_options(pmx_bullet PRIVATE -static-libgcc -static-libstdc++ -static)
endif()

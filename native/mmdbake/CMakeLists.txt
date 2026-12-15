cmake_minimum_required(VERSION 3.16)
project(mmdbake CXX)

# mmdbake —— MMD 物理离线烘焙器（saba + Bullet）。
#
# 一条命令完成构建：Bullet 与 saba 的源码直接从子模块目录读入，静态链进可执行文件，
# 因此产出的 mmdbake 不依赖系统 DLL（MinGW 下额外加 -static）。
#
# 用法：
#   cmake -S native/mmdbake -B build/mmdbake ^
#         -DBULLET3_DIR=<...>/third_party/bullet3 ^
#         -DSABA_DIR=<...>/third_party/saba
#   cmake --build build/mmdbake --config Release
#
# 不传参数时回退到 native/mmdbake/third_party/{bullet3,saba}（与上游子模块布局一致）。

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(_mmdbake_root ${CMAKE_CURRENT_SOURCE_DIR})
if(NOT DEFINED BULLET3_DIR)
    set(BULLET3_DIR ${_mmdbake_root}/third_party/bullet3)
endif()
if(NOT DEFINED SABA_DIR)
    set(SABA_DIR ${_mmdbake_root}/third_party/saba)
endif()

set(BULLET_SRC ${BULLET3_DIR}/src)
if(NOT EXISTS ${BULLET_SRC}/LinearMath)
    message(FATAL_ERROR "Bullet sources not found: ${BULLET_SRC}（用 -DBULLET3_DIR= 指定）")
endif()
if(NOT EXISTS ${SABA_DIR}/src/Saba)
    message(FATAL_ERROR "saba sources not found: ${SABA_DIR}（用 -DSABA_DIR= 指定）")
endif()

# ---- Bullet（只编 MMD 物理需要的部分）----
file(GLOB_RECURSE BULLET_SOURCES
    ${BULLET_SRC}/LinearMath/*.cpp
    ${BULLET_SRC}/BulletCollision/*.cpp
    ${BULLET_SRC}/BulletDynamics/*.cpp)
add_library(bullet STATIC ${BULLET_SOURCES})
target_include_directories(bullet PUBLIC ${BULLET_SRC})
target_compile_definitions(bullet PUBLIC BT_THREADSAFE=1 BT_NO_PROFILE)
if(MSVC)
    target_compile_options(bullet PRIVATE /w)
else()
    target_compile_options(bullet PRIVATE -w)
endif()

# ---- saba（MMD 模型 / 动作 / 物理）----
file(GLOB SABA_SOURCES
    ${SABA_DIR}/src/Saba/Base/*.cpp
    ${SABA_DIR}/src/Saba/Model/MMD/*.cpp)
add_library(saba STATIC ${SABA_SOURCES})
target_include_directories(saba PUBLIC
    ${SABA_DIR}/src
    ${SABA_DIR}/external/glm/include
    ${SABA_DIR}/external/spdlog/include)
target_compile_definitions(saba PUBLIC GLM_ENABLE_EXPERIMENTAL)
if(WIN32)
    target_compile_definitions(saba PUBLIC UNICODE _UNICODE)
endif()
if(MSVC)
    target_compile_options(saba PRIVATE /w)
else()
    target_compile_options(saba PRIVATE -w)
endif()
target_link_libraries(saba PUBLIC bullet)

# ---- 烘焙器 CLI ----
add_executable(mmdbake
    src/main.cpp
    src/scene.cpp
    src/stream_io.cpp
    src/fields.cpp
    src/ticks.cpp
    src/sched.cpp)
target_link_libraries(mmdbake PRIVATE saba)

if(NOT WIN32)
    # 自带调度器用 std::thread，Linux 下要显式连 pthread
    find_package(Threads REQUIRED)
    target_link_libraries(mmdbake PRIVATE Threads::Threads)
endif()

if(MINGW)
    # 上游用 MinGW 构建：静态链接 + wmain（-municode）
    target_link_options(mmdbake PRIVATE -static -municode)
    set_target_properties(mmdbake PROPERTIES SUFFIX ".exe")
endif()

if(MSVC)
    # 源码里有中文注释；不声明 UTF-8 时 MSVC 按 GBK 读，尾字节 0x5C 会把注释续行，编译直接崩
    target_compile_options(mmdbake PRIVATE /utf-8)
endif()

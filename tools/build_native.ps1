# 构建 MMD Studio 的原生组件并放到 native/bin/<platform>-<arch>/
#
# 用法（在包根目录或任意位置）：
#   pwsh tools/build_native.ps1                        # 全部（自动找同级仓库）
#   pwsh tools/build_native.ps1 -Target pmx_bullet     # 只构建实时物理库
#   pwsh tools/build_native.ps1 -Target mmdbake        # 只构建烘焙器
#
# 需要：cmake ≥ 3.20；MinGW-w64 g++ 或 MSVC（cl 需在 Developer PowerShell 中运行）
#
# 说明：只在发布新平台产物时需要跑一次；终端用户拿到的是预编译二进制，零构建。

[CmdletBinding()]
param(
    [ValidateSet("all", "pmx_bullet", "mmdbake")]
    [string]$Target = "all",

    # Bullet 2.82 源码（用于 pmx_bullet）。默认找同级目录 ..\..\bullet3
    [string]$Bullet282 = "",

    # mmdbake 依赖：bullet3（CheryStage 子模块版本）与 saba 源码目录
    [string]$Bullet3Dir = "",
    [string]$SabaDir = "",

    [string]$Cmake = "cmake"
)

$ErrorActionPreference = "Stop"
$pkg = Split-Path -Parent $PSScriptRoot
$repoParent = Split-Path -Parent $pkg

function Get-PlatformTag {
    $os = if ($IsWindows -or $env:OS -eq "Windows_NT") { "windows" }
          elseif ($IsMacOS) { "macos" }
          else { "linux" }
    $arch = switch ($env:PROCESSOR_ARCHITECTURE) {
        "ARM64" { "arm64" }
        default { "x64" }
    }
    if ($IsMacOS) {
        $m = (& uname -m) 2>$null
        if ($m -eq "arm64") { $arch = "arm64" }
    }
    return "$os-$arch"
}

if (-not (Get-Command $Cmake -ErrorAction SilentlyContinue)) {
    throw "找不到 cmake。请安装 CMake 3.20+ 并加入 PATH，或用 -Cmake 指定完整路径。"
}

$tag = Get-PlatformTag
$outDir = Join-Path $pkg "native/bin/$tag"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$buildRoot = Join-Path $pkg "build"
New-Item -ItemType Directory -Force -Path $buildRoot | Out-Null

Write-Host "目标平台：$tag"
Write-Host "输出目录：$outDir"

# ---------------------------------------------------------------- pmx_bullet
if ($Target -in @("all", "pmx_bullet")) {
    if (-not $Bullet282) {
        foreach ($cand in @(
                (Join-Path $repoParent "bullet3"),
                (Join-Path $pkg "native/mmdbake/third_party/bullet3"))) {
            if (Test-Path (Join-Path $cand "src/LinearMath")) { $Bullet282 = $cand; break }
        }
    }
    if (-not $Bullet282 -or -not (Test-Path $Bullet282)) {
        throw "找不到 Bullet 2.82 源码。用 -Bullet282 指定（git clone -b 2.82 https://github.com/bulletphysics/bullet3）。"
    }
    # CMake 会把反斜杠当转义符（D:\Users 里的 \U 会直接报 Invalid character escape）
    $Bullet282 = $Bullet282 -replace '\\', '/'
    Write-Host "`n== 构建 pmx_bullet（BULLET_ROOT=$Bullet282）"
    $b = Join-Path $buildRoot "pmx_bullet"
    & $Cmake -S (Join-Path $pkg "native/src") -B $b "-DBULLET_ROOT=$Bullet282"
    if ($LASTEXITCODE -ne 0) { throw "pmx_bullet 配置失败" }
    & $Cmake --build $b --config Release
    if ($LASTEXITCODE -ne 0) { throw "pmx_bullet 构建失败" }

    $lib = Get-ChildItem $b -Recurse -File -Include "pmx_bullet.dll", "pmx_bullet.so", "pmx_bullet.dylib" |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $lib) { throw "构建完成但没找到 pmx_bullet 动态库" }
    Copy-Item $lib.FullName $outDir -Force
    Write-Host "已复制：$($lib.Name) -> $outDir"
}

# ------------------------------------------------------------------ mmdbake
if ($Target -in @("all", "mmdbake")) {
    if (-not $Bullet3Dir) {
        foreach ($cand in @(
                (Join-Path $repoParent "CheryStage/native/mmdbake/third_party/bullet3"),
                (Join-Path $pkg "native/mmdbake/third_party/bullet3"))) {
            if (Test-Path (Join-Path $cand "src/LinearMath")) { $Bullet3Dir = $cand; break }
        }
    }
    if (-not $SabaDir) {
        foreach ($cand in @(
                (Join-Path $repoParent "CheryStage/native/mmdbake/third_party/saba"),
                (Join-Path $pkg "native/mmdbake/third_party/saba"))) {
            if (Test-Path (Join-Path $cand "src/Saba")) { $SabaDir = $cand; break }
        }
    }
    if (-not $Bullet3Dir -or -not (Test-Path $Bullet3Dir)) { throw "找不到 bullet3 源码，用 -Bullet3Dir 指定" }
    if (-not $SabaDir -or -not (Test-Path $SabaDir)) { throw "找不到 saba 源码，用 -SabaDir 指定" }
    $Bullet3Dir = $Bullet3Dir -replace '\\', '/'
    $SabaDir = $SabaDir -replace '\\', '/'

    # 两个补丁都必须打上：
    #   bullet-mt-island-fix  修 btSimulationIslandManagerMt 对 islandId < 0 的越界写（否则一建 MT 世界就崩）
    #   saba-multithread      给 saba 加 g_mmdPhysicsThreads 与 MT 世界分支
    $bulletPatch = Join-Path $pkg "native/mmdbake/patches/bullet-mt-island-fix.patch"
    $islandMt = Join-Path $Bullet3Dir "src/BulletDynamics/Dynamics/btSimulationIslandManagerMt.cpp"
    if ((Test-Path $bulletPatch) -and (Test-Path $islandMt) -and
        -not (Select-String -Path $islandMt -Pattern "islandId >= 0" -Quiet)) {
        Write-Host "应用 bullet mt-island 补丁"
        & git -C $Bullet3Dir apply $bulletPatch
        if ($LASTEXITCODE -ne 0) { throw "bullet 补丁应用失败（$bulletPatch）" }
    }

    $sabaPatch = Join-Path $pkg "native/mmdbake/patches/saba-multithread.patch"
    $sabaPhysics = Join-Path $SabaDir "src/Saba/Model/MMD/MMDPhysics.cpp"
    if ((Test-Path $sabaPatch) -and (Test-Path $sabaPhysics) -and
        -not (Select-String -Path $sabaPhysics -Pattern "g_mmdPhysicsThreads" -Quiet)) {
        Write-Host "应用 saba multithread 补丁"
        & git -C $SabaDir apply $sabaPatch
        if ($LASTEXITCODE -ne 0) { throw "saba 补丁应用失败（$sabaPatch）" }
    }

    Write-Host "`n== 构建 mmdbake（bullet3=$Bullet3Dir, saba=$SabaDir）"
    $b = Join-Path $buildRoot "mmdbake"
    & $Cmake -S (Join-Path $pkg "native/mmdbake") -B $b "-DBULLET3_DIR=$Bullet3Dir" "-DSABA_DIR=$SabaDir"
    if ($LASTEXITCODE -ne 0) { throw "mmdbake 配置失败" }
    & $Cmake --build $b --config Release
    if ($LASTEXITCODE -ne 0) { throw "mmdbake 构建失败" }

    $exe = Get-ChildItem $b -Recurse -File -Include "mmdbake.exe", "mmdbake" |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $exe) { throw "构建完成但没找到 mmdbake 可执行文件" }
    Copy-Item $exe.FullName $outDir -Force
    Write-Host "已复制：$($exe.Name) -> $outDir"
}

Write-Host "`n完成。刷新 Blender 侧栏「MMD Studio 概览」即可看到组件状态。"

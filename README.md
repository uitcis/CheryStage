# MMD Studio

MMD 物理 Blender 扩展，只有两件事：**实时物理**（边播边算，用来预览调参）和 **物理烘焙**（离线算好写进关键帧）。同一个侧栏、同一套原生库解析。


要求：**Blender 5.0 及以上**（5.3.x 稳定版、5.4 Alpha 均可）。

---

## 1. 这个包从哪来

合并自两个上游项目，保留原始 git 血缘，方便日后 cherry-pick 上游更新：

| 子包 | 来源 | 版本 / 提交 | 许可证 |
|---|---|---|---|
| `realtime/` | [chris0214/MikuMikuPhysics](https://github.com/chris0214/MikuMikuPhysics) | 2.2.1，`ad1c1b7` | GPL-3.0-or-later |
| `workflow/` | [CherySui/CheryStage](https://github.com/CherySui/CheryStage) | 2.0.0，`da7c0e8` | GPL-2.0-or-later |

整体作品按 **GPL-3.0-or-later** 分发（GPL-2.0-or-later 允许升级到 GPL-3.0）。
许可证全文与出处见 `licenses/`。

---
## 2. 安装

1. 把整个 `mmd_studio` 目录压缩成 zip（或使用 `dist/mmd_studio-<version>.zip`）。
2. Blender → `Edit ▸ Preferences ▸ Get Extensions ▸ ⌄ ▸ Install from Disk`，选择 zip。
3. 启用后在 3D 视图侧栏出现 **MMD Studio** 标签页。

前置依赖：`mmd_tools`（导入 PMX/VMD、提供刚体与关节数据）。两个子系统的物理都以 mmd_tools 的刚体/关节为准，不使用 Blender 自带刚体系统。

---
## 3. 侧栏结构（一个标签页，两个面板）

| 顺序 | 面板 | 作用 |
|---|---|---|
| 10 | **实时物理** | 选模型 → 开始 / 停止。时间步、求解迭代、重力、抖动质量、DLL 路径收在默认折叠的「高级」里 |
| 20 | **物理烘焙** | 选中模型 → 烘焙。质量、帧范围、写关键帧或 Action；预热 / settle / 线程数在默认折叠的「高级」里 |

推荐流程：mmd_tools 导入 PMX/VMD → 实时面板边播边调 → 定稿后在烘焙面板一次算完写进关键帧 → 导 FBX 进引擎。

---
## 4. 原生组件

两个子系统各自需要一个原生二进制，统一放在按平台划分的目录：

```
native/bin/windows-x64/pmx_bullet.dll     # 实时物理（Bullet 2.82 r2704 + extern "C" 薄接口）
native/bin/windows-x64/mmdbake.exe       # 离线烘焙（saba + Bullet 3，独立进程、流式管线）
native/bin/linux-x64/…                   # 同上，按平台构建
native/bin/macos-arm64/…
```

**缺失不会导致插件加载失败**：`shared/native.py` 解析不到时把对应后端标记为不可用，两个面板里直接显示构建提示（实时面板提示缺 DLL，烘焙面板提示缺 mmdbake），不会静默失败。

### 构建

```powershell
pwsh tools/build_native.ps1              # 两个都建
pwsh tools/build_native.ps1 -Target pmx_bullet
pwsh tools/build_native.ps1 -Target mmdbake
```

脚本自动找同级仓库的 Bullet / saba 源码，产物直接落到 `native/bin/<platform>-<arch>/`。也可手工：

```powershell
cmake -S native/src -B build/pmx_bullet -DBULLET_ROOT=..\bullet3
cmake --build build/pmx_bullet --config Release

cmake -S native/mmdbake -B build/mmdbake `
      -DBULLET3_DIR=..\CheryStage\native\mmdbake\third_party\bullet3 `
      -DSABA_DIR=..\CheryStage\native\mmdbake\third_party\saba
cmake --build build/mmdbake --config Release
```

两处 CMakeLists 都已改成**源码直编 + 一条命令出产物**：不再要求"先编 Bullet 静态库、再编插件"两步，也不再依赖 `find_library` 的平台命名差异。

---
## 5. 跨平台设计（性能不降的关键）

分三层看，只有最后一层和平台有关：

1. **Python 层**：只用 `bpy / ctypes / subprocess / numpy`，天然跨平台。
2. **C ABI 层**：`pmx_bullet_api.h` 已按 `_WIN32` 条件导出，符号名统一；`ctypes.CDLL` 对 `.dll / .so / .dylib` 通用。
3. **进程/IO 层**：原先两处 Windows 专属已收敛到一处——
   `subprocess.CREATE_NO_WINDOW` 由 `shared/native.popen_kwargs()` 按平台返回，
   非 Windows 返回空 dict。父进程存活检测建议后续改用管道 EOF（父死 → 读端 EOF），可去掉 `OpenProcess`。

**性能来自原生 C++、多线程求解与流式管线重叠，与操作系统无关**，所以：
- Windows 上已有的速度，在 Linux/macOS 上只要用同一份源码、同一组编译选项编译即可复现；
- 不要用 `USE_DOUBLE_PRECISION`，三平台必须一致关掉，否则结果不可比；
- 多线程求解的求和顺序随线程数变化 → **要跨平台可复现就固定线程数**，放弃"按机器核数自适应"；
- SSE / NEON 有末位浮点差异，属正常范围，不要按 bit 对齐来验收。

平台回退：`windows-arm64` 会尝试加载 `windows-x64` 产物（有 x64 模拟），`macos-arm64` 同上（Rosetta 2）。回退失败会在对应面板里报错，不会静默。

---
## 6. 性能现状与优化空间

已经在位的：
- `workflow/` 侧全程 numpy，`foreach_get("matrix")` / `foreach_set("co")` 批量读写；
- mmd_bake 用独立进程把"Blender 逐帧求值"和"物理解算"重叠起来，UI 不卡；
- 等待读的流式 IO，避免大帧数据全量驻留。

仍然存在的瓶颈（按收益排序）：
1. `mmd_bake` 的 `scene.frame_set()` 本身约 7 ms/帧，属于 Blender 内部成本，只能减少调用次数，不能消除；
2. `realtime/` 侧（源自 MikuMikuPhysics）仍是纯 Python 逐骨同步：每骨每帧对 rest 矩阵求逆、多次 `decompose()` 做阈值比较、每帧新建数组并逐元素构造 Quaternion/Matrix。照 `workflow/` 的写法改用 numpy + `foreach_set` 是最直接的提速点；
3. 实时侧的原生求解已在 1.0.5 接上**岛级多线程**（见下节）：2.82 没有 2.83+ 的 `btSequentialImpulseConstraintSolverMt` / `btDiscreteDynamicsWorldMt`，所以是自己重写 `solveConstraints` + 线程池，复刻原合批规则保证逐位一致；剩下的纯串行部分（窄相、积分、求解器预处理）才是后续要动的地方。

#### 实时播放的每帧开销（1.0.5 实测）

测法：`_rt_play_bench.py`，PMX 679 骨 / 450 物理骨 / 5 物理岛 / 1127 个场景对象，30 fps 时间轴，60 帧取样（毫秒/帧）。

| 配置 | 每帧耗时 | 折算帧率 |
| --- | --- | --- |
| 1.0.2（每帧 3 次 depsgraph 刷新 + 4 个子步全部写回） | 64.8 | 15.4 fps |
| 1.0.3（去冗余刷新 + 只写回末子步，步长 120 Hz） | 45.6 | 21.9 fps |
| 1.0.3 默认（步长 60 Hz，2 子步） | 36.3 | 27.5 fps |
| 1.0.4 默认（播放时摘掉刚体/关节显示对象，60 Hz） | 22.9 | 43.7 fps |
| 1.0.6 默认（1.0.4 基础上加岛级多线程求解） | **23.3–23.5** | **~43 fps** |
| 1.0.4/1.0.6 + 步长 30 Hz（1 子步） | 18.6 / 19.4 | 53.7 / 51.5 fps |
| 1.0.4 关物理（`frame_set` 地板） | 4.6 | — |
| 1.0.4 关物理且不写回骨骼（纯 Bullet 步进，2 步） | 17.0 | 58.8 fps |

**关键结论：写回骨骼本身便宜，触发的那次"全场景二次求值"才是大头。**
- 不写回骨骼：16.9 ms/帧；写回 370 根骨：35 ms/帧 —— 差额 18 ms，其中 Python 写回只占 3 ms（`world.performance.avg_apply_ms`），另外约 15 ms 是 Blender 在 `frame_set` 结束时对整场景再算一遍。
- 把场景缩到"只有骨架"时同样的写回只要 +2.2 ms；把 1125 个刚体/关节显示对象从集合里摘掉，同样的写回从 +11.5 ms 降到 +0.2 ms。即：**这 10 ms 量级的开销来自上千个纯显示用的 mmd_tools 对象重新进依赖图**，跟解算无关。
- 因此 1.0.4 起在启动实时物理时把这批 `mmd_type in {RIGID_BODY, JOINT}` 的显示对象临时从集合摘掉，停止时原样挂回（验证：1127 → 8 个对象，停止后 1127、1119 个显示对象、0 个孤儿对象；422/450 物理骨仍正常推进）。

#### 1.0.6：Bullet 2.82 内的岛级多线程求解（含一处必须修的坑）

`native/src/mt_world.{h,cpp}` 新增 `btMtDiscreteDynamicsWorld`（`btDiscreteDynamicsWorld` 的子类，重写 `solveConstraints`）+ 持久化 `std::thread` 线程池。做法是先复刻单线程的 `quickSort`（按 island id）与 `m_minimumSolverBatchSize` 合批规则，得到**完全相同的批次划分**，再让每个工作线程用**各自的** `btSequentialImpulseConstraintSolver` 并行 `solveGroup`。主线程也参与取任务。开关是 `realtime_threads`（0 = 自动取一半核心、最多 8；1 = 原版单线程）。

**1.0.5 里的坑（1.0.6 已修）**：`btSimulationIslandManager` 传给每个岛的 `bodies` 不是这个岛自己的刚体，而是 `m_islandBodies` 的**累计前缀**（它一直 `push_back`，`size()` 也是累计值）。单线程顺序执行时这只会多做一遍装配（没有约束的刚体冲量恒为 0，结果不变），但并行执行会让不同批**写同一批刚体**——数据竞争，输出不确定。1.0.6 在回调里只取"上次回调之后新增的那一段"，得到互斥的逐岛切片。

验证（60 帧后 451 个刚体变换 MD5，各跑 2–3 次）：1 / 2 / 3 / 4 线程全部同为 `AE1163CF8D361FC43F9460253FF608B6`，可复现。

实测（同一模型，60 Hz，2 子步；每子步 `native` 约 5.5 ms）：

| 线程 | 每帧 | `avg_native_ms`（每子步） | 每子步切出的批数 | 每子步 `solveConstraints` |
| --- | --- | --- | --- | --- |
| 1 | 23.5 ms | 5.58 | 1 | — |
| 4 | 23.3–23.7 ms | 5.44–5.57 | 2.09 | 2.35 ms |

单子步 `native` 的构成（`PMX_MT_DEBUG=1` 下实测）：碰撞检测 2.46 ms + 求解 2.38 ms + 积分 0.03 ms + 其余约 0.6 ms。

**为什么省不下来**：这一步能并行的粒度只有**批**，而这个模型每子步只切出 **2.09 个批**（451 刚体绝大多数在休眠，约束集中在 1–2 个活跃岛上），4 线程实际只在 2 个任务上分；`solveConstraints` 里又大头是装配而不是迭代（迭代 20→10 只省 0.2 ms）。碰撞检测（45%）才是最大的一块，但**按碰撞对并行窄相试过、不划算**：`btMtCollisionDispatcher` 预建流形后并行 `processCollision`，实测 `native` 6.39 ms（比串行更慢，约 217 对/子步、任务太碎，同步成本超过收益），且接触结果不再与单线程一致，按"解算必须正确"的底线已回退。

结论：这一版在没有活跃岛的场景里收益≈0（但结果逐位一致、可复现）；岛数多的重模型才会有实际收益。要继续压 22.9 ms，只能动"子步数"（30 Hz 预设 18.6–19.4 ms），或整体换 Bullet 3.x 的 `btSequentialImpulseConstraintSolverMt` / `btDiscreteDynamicsWorldMt`。

#### 1.0.7：烘焙默认开 4 线程

只改了默认值，没动算法：烘焙面板"物理线程数"默认从 1 改成 4（`--threads` 在 CLI 里仍默认 1，脚本调用行为不变）。同时把本轮针对烘焙的调参记录补进下面的烘焙小节。想让历史结果一模一样就手动填 1。

实时侧本轮没有任何改动：1.0.6 的岛级切片与窄相回退保持原样，1.0.7 的实时表现与 1.0.6 逐位一致。



### 多线程烘焙（`--threads`，面板默认 4）

Bullet 自带的 `btCreateDefaultTaskScheduler()` 在 Windows 上走 `btThreadSupportWin32`，在这台 i5-13400F 上建到第 5 个工作线程即访问冲突（崩在工作线程里，主线程拦不住）。因此 mmdbake 自带了一个 `btITaskScheduler` 实现（`src/sched.cpp`，`std::thread` 池，Windows / Linux 同一份代码），配合 `btDiscreteDynamicsWorldMt` 使用。

实测（607 骨 / 422 物理骨 / 451 刚体 / 668 关节，120 帧 + 120 帧预热，substeps=4）：

| 线程数 | 物理耗时 | 整次烘焙 | 相对 1 线程 | 输出 |
| --- | --- | --- | --- | --- |
| 1（可复现旧版） | 1.70 s | 1.8 s | 1.00× | 与 1.0.0 逐位一致 |
| 2 | 1.22 s | 1.4 s | 1.39× | 与 1 线程不同 |
| 4 | 1.00 s | 1.1 s | **1.70×** | 与 1 线程不同，自身可复现（MD5 固定） |
| 8 | 1.03 s | 1.2 s | 1.65× | 代码里夹到 4 线程，等同 4 |

2 / 4 / 8 线程的 `.mbk` MD5 完全相同（`114676EE…`），说明多线程侧对线程数不敏感，只有单线程与多线程之间不同。

**为什么多线程结果和单线程不一样**：单个角色能并行的 island 数量有限，Bullet 的多线程世界会把 island 合并成批次分给不同线程求解，批次划分与单线程不同 → 高斯-赛德尔迭代的接触顺序不同 → 布料/头发这种刚性链条会放大成轨迹差（本测试最大 0.74 m，均值 0.032 m）。这不是"质量下降"，但确实**不是同一份结果**。

**准确性对照（120 帧，与单线程基准逐骨比较）**：

| 对照 | 最大差 | 均值 | p95 | 每帧步长 p99（抖动） |
| --- | --- | --- | --- | --- |
| 4 线程 vs 单线程 | 0.74 m | 0.032 m | 0.098 m | 35 mm（单线程 52 mm，更平滑） |
| 单线程 warmup 120 vs 119（合法参数扰动，作为"自然敏感度"标尺） | 0.94 m | 0.015 m | 0.050 m | 52 mm |

也就是说：多线程的整段轨迹差**没有超过仿真本身对"预热差 1 帧"的敏感度上限**（最大差更小），且没有 NaN、没有发散、每帧抖动反而比单线程低——它是同一套约束的另一条合法解，不是求解失败。`btSequentialImpulseConstraintSolverMt`（把单个大 island 切块并行）会让每帧抖动 p99 从 52 mm 涨到 86 mm，布料出现高频跳动，因此**不采用**，只并行窄相与 island 之间。

所以：

- **1.0.7 起面板"物理线程数"默认 4**：烘焙快 1.7×，且每帧抖动 p99 从 52 mm 降到 35 mm（轨迹与旧版不同，均值 3 cm、最大约 1 m 的末端差）；
- 想要历史完全复现就填 1：与 1.0.0 逐位一致，跨平台可复现；
- 同一线程数下两次烘焙 MD5 完全相同，换机器/换线程数才会变；
- 超过 4 个线程在这台机器上反而更慢，代码里已夹到 4。

### 能不能吃满 16 个核？

不能，4 线程就是这台机器（i5-13400F，16 逻辑核）的拐点。实测同一份烘焙，逐级加线程（wall 取两次最好值，cores = CPU 时间 / wall 时间）：

| 线程 | wall | 物理 | 占用核心 | 相对 1 线程 |
| --- | --- | --- | --- | --- |
| 1 | 1.86 s | 1.67 s | 0.98 | 1.00× |
| 4 | 1.16 s | 0.99 s | 1.73 | 1.60× |
| 8 | 1.14 s | 1.02 s | 2.20 | 1.63× |
| 12 | 1.14 s | 0.98 s | 2.05 | 1.63× |
| 16 | 1.24 s | 1.07 s | 2.55 | 1.50× |

再换更细的任务块（窄相 40→8／16 个碰撞对、刚体循环 50→8／16 个一块）也试过：核心占用升到 2.6–2.8，墙钟不变甚至更慢，说明瓶颈不是块粒度。

### 为什么多出来的核用不上：island 负载分布

约束求解是按 island（物理连通分量）派发的：每个 island 交给一个线程，用顺序求解器从头解到尾——也就是"一核一个单线程任务"。实测 120 帧、substeps=4 时，每个子步只有 5 个 island：

| island | 刚体 | 流形 | 约束 | 流形占比 |
| --- | --- | --- | --- | --- |
| 1 | 229 | 992 | 343 | 64% |
| 2 | 78 | 220 | 143 | 14% |
| 3 | 78 | 192 | 143 | 12% |
| 4 | 34 | 71 | 36 | 5% |
| 5 | 3 | 4 | 3 | 0.3% |

5 个任务里最大的那个独占 64% 的接触，它决定整个求解段的墙钟；4 个线程刚好把这 5 个任务排满，第 5 个核以后没有第二个任务可拿。把 island 合并阈值（`m_minimumSolverBatchSize`）从 128 调到 32、8 也试过：island 数与耗时都不变，输出 MD5 完全一致——说明 island 边界由接触图连通性决定，不是可调参数。

同时测到的分段耗时（4 线程）：窄相 0.16 s（可并行，8 线程降到 0.13 s）、约束求解 0.58 s（受最大 island 限制不再下降）、预测/接触/积分合计 0.05 s、其余约 0.25 s 为运动学同步与骨骼回写（串行）。

所以串行占比约 46%，其中绝大部分不是"没法并行的零碎活"，而是**一个 229 刚体的大 island**。要越过这道墙只有两条路，都不划算：

1. 用 `btSequentialImpulseConstraintSolverMt` 把单个大 island 切块并行 —— 抖动 p99 从 50 mm 涨到 86 mm，布料出现高频跳动；
2. 把骨骼求值/写出也并行 —— 这两段总共不到 0.1 s，收益有限。

#### 已试过、确认无效的调参（不用再试）

单子步 1.40 ms（`MMDBAKE_PROF=1` 读数：act 0.003 / substeps 1.347 / other_step 0.004 / reflect 0.021 / local 0.005 / global 0.004 s），97% 花在 Bullet 子步里，子步之外全是零头。围绕子步做的调参实测：

| 调参 | 结果 |
| --- | --- |
| island 合批阈值 `m_minimumSolverBatchSize` 1024→32 | 0.746–0.779 s，全在噪声内 |
| 窄相分块 grain 40/80/160/320（8 线程） | 0.769–0.837 ms·子步，无差别 |
| 线程 5 / 6 / 8（临时解除 4 线程夹取） | 0.827 / 0.805 / 0.812 ms·子步，4 线程后完全饱和 |
| 忙等调度器（worker 自旋 + 主线程自旋 done/busy） | 0.807 vs 0.795 无改善；A/B 三次后**不自旋更快**，已删 |
| P 核绑核（`SetThreadAffinityMask`） | 1.096 vs 1.104 ms·子步，无差别 |
| `btSequentialImpulseConstraintSolverMt`（island 内再并行） | 0.930 ms·子步，比 0.816 更慢，parallelFor 从 4816 涨到 21434，结果也变 |

调度器本身不是瓶颈：4 线程下 `parallelFor` 调用 4816 次、68229 块（平均 14.2 块/次），**主线程等 worker 只有 0.008–0.012 s（约占 1%）**——唤醒延迟和块粒度都还有余量，是"没有任务可分"。

#### 迭代条数是唯一还能换速度的旋钮

同一份烘焙、1 线程，只改求解迭代次数（`--iterations`）：

| iterations | 单子步 | 相对 10 次 |
| --- | --- | --- |
| 1 | 1.311 ms | 0.94× |
| 10（CLASSIC 预设） | 1.403 ms | 1.00× |
| 20（STANDARD / INTENSE 预设默认） | 1.708 ms | **1.22×** |

即面板默认的 STANDARD 预设（120 Hz + 插值 + follow 0.5 + 20 次迭代）比 CLASSIC 慢约 44%（4 线程 1.14 s vs 0.79 s），其中 follow 只占 2%、插值 2%，**几乎全部来自多出来的 10 次迭代**。想要更快就选 CLASSIC，代价是关节更容易被拉过角度限制。

#### Bullet 引擎本体还能不能更快（实测：基本没有）

上面这些都是在"算法不动、只改调度/参数"的范围内。再往引擎本体一层，实测仍然没有收益：

| 手段 | 单子步（1 线程） | 结论 |
| --- | --- | --- |
| 基线（`/O2 /Ob2`，SSE2） | 1.367–1.412 ms | — |
| 全量重编 `/Ob3 /arch:AVX2` | 1.337–1.379 ms | 约 −2%，输出 MD5 完全一致；为 2% 引入 AVX2 指令集要求（2013 年前 CPU 直接崩）不值 |
| `SOLVER_ENABLE_FRICTION_DIRECTION_CACHING` | 1.384 ms | 噪声内 |
| `SOLVER_CACHE_FRIENDLY`（按刚体排序约束） | 1.374 ms | 噪声内 |
| `SOLVER_INTERLEAVE_CONTACT_AND_FRICTION` | 1.360 ms | 噪声内，且接触顺序变了、结果 MD5 变 |
| 关掉 `m_splitImpulse` | 1.356 ms | 噪声内，且结果变 |

关键结构事实：迭代次数是**次线性**的（1/10/20 次 = 1.311/1.403/1.708 ms）。10 次迭代本身只值约 0.3 ms（22%），剩下 1.1 ms 是每个子步都要付的一次性成本——窄相生成接触点、把接触装配成约束行、建 island、AABB 与运动学同步。这部分**不随迭代次数和求解器参数变化**，只能靠并行（已到顶 1.7×）或"少算"（减接触点 / 减子步 / 降步频），而后两条都要拿解算质量换。

所以 Bullet 2.89 在这类 MMD 模型（451 刚体 / 668 关节 / 单角色）上的单子步成本已经压到结构下限附近；想再快只能换引擎（Jolt / PhysX 需要重写 saba 的刚体与关节映射，结果全部重来、工程量以周计，而 island 结构不会因此变好），性价比不成立。

### 去抖：烘焙后时域平滑（1.0.8）

头发、裙摆的"抖"不是解算错了，而是**逐帧抖动是动画里的最高频分量**——关节约束在有限迭代下逐帧收敛到略有差异的位置，表现出来就是高频颤动。修它不必回解算器里加迭代（那是唯一还贵得起来的旋钮），在**烘焙完成后对物理骨做一次时域低通**就够，且完全不占解算时间。

实现（`src/smooth.h`，单模型与场景模式共用）：

1. 先把相邻帧的四元数统一到同一半球（`dot(q[f-1], q[f]) < 0` 就整体取反）。`q` 与 `-q` 是同一个旋转，不先修这一步，逐分量平均会算出完全错误的中间值。
2. 三抽头低通：`x' = x + w * (0.5*(prev + next) - x)`，邻居取**未平滑的原值**（写进副本再交换），否则就退化成单边因果滤波、相位会被拖。
3. 四元数重新归一化；首尾帧保持原值，避免 clip 被拉平。
4. 只作用于 `physType != 0` 的物理骨。动画驱动的骨本来没有抖动，平滑它只会悄悄把输入动作糊掉。

面板"去抖"滑条（默认 0.5）对应 `--smooth W`，0 = 关闭。开启时整段动画缓进内存（120 帧 × 607 骨 ≈ 2 MB，1000 帧约 17 MB），关闭时仍是原来的逐帧直写。

实测（607 骨 / 422 动态骨 / 120 帧，4 线程；抖动 = 平移的第二差分；单位 mm，1 MMD 单位 = 0.08 m = 80 mm）：

| w | 抖动 mean | 抖动 p99 | 抖动 max | 轨迹偏移 mean | 轨迹偏移 max | 烘焙耗时 |
| --- | --- | --- | --- | --- | --- | --- |
| 0（关） | 5.08 | 56.0 | 310 | — | — | 1.12 s |
| 0.3 | 2.72 | 28.7 | 186 | 0.75 mm | 46 mm | 0.83 s |
| **0.5（默认）** | **1.49** | **15.0** | **109** | **1.25 mm** | **78 mm** | **0.78 s** |
| 0.7 | 1.82 | 20.2 | 121 | 1.74 mm | 109 mm | 0.81 s |

w=0.5 时抖动 p99 降 73%，而轨迹均值只偏 1.25 mm（最坏 78 mm，出现在发梢末端）。w 再往上抖动反而回升——过平滑会在转折处自己造出一个低频摆动，所以默认停在 0.5。耗时那一列是噪声，平滑本身在 `output` 计时里，约 0.01 s。

**不要用"降迭代 + 平滑"换速度。** 10 次迭代 + 平滑 0.5 确实更快（0.87 s vs 1.12 s）而且更顺（p99 15 mm vs 56 mm），但它与 20 次迭代的结果差 **mean 30 mm / max 462 mm**——那是关节没解够导致的真实姿态偏离，不是抖动，平滑救不回来也不该救。默认仍是 20 次迭代。



---
## 7. 已知限制

- 需要 mmd_tools 先导入模型；面板的盘点按 `mmd_type` 判定（`ROOT / RIGID_BODY / JOINT`）。
- 实时物理与离线烘焙**互斥**：都由 `shared/backend.py` 仲裁，同一时刻只允许一个在跑（两者都会写同一根骨架的 pose，并会临时静音 mmd_tools 的刚体跟踪约束，并发会互相覆盖）。
- CheryStage 上游自带提醒：MMD 物理烘焙仍在演进，结果与 MMD / MMM 存在差异，重要工程先备份 `.blend`。
- `mmdbake` 在非 Windows 平台需自行构建；未构建时离线烘焙按钮会直接给出原因，而不是崩在 subprocess 上。

---
## 8. 开发

- 目录：`realtime/` = 实时，`workflow/` = 物理烘焙，`shared/` = 原生解析与后端仲裁，`native/` = 原生源码与二进制。（缓动库与渲染导出已从包内移出，存放在仓库 `_archive/`。）
- 更新上游：
  ```powershell
  git -C ..\MikuMikuPhysics pull
  git -C ..\CheryStage -c core.longpaths=true submodule update --init --depth 1
  git -C ..\CheryStage pull
  ```
  再按目录把改动搬进 `realtime/` / `workflow/`（两边都无绝对导入，可直接覆盖），并复查三处补丁点：
  `realtime/config.py` 的 `default_dll_path()`、`workflow/mmd_bake/__init__.py` 的 `EXE_PATH` 与 `_start_proc()`、`shared/backend.py` 的 claim/release 钩子。
- 语法自查：`python -m compileall -q mmd_studio`。

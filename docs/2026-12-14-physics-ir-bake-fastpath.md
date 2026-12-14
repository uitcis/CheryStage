# 变更说明：统一物理 IR 接入生产路径 + 烘焙快速路径优化

日期：2026-12-14  
分支：`mmd-studio`  
影响范围：实时物理装配、烘焙模型生成、性能与字节产物

## 一、这次要解决什么

实时预览与烘焙原本各自维护一套“场景对象 → 物理 API”的转换逻辑，存在两类问题：

1. **语义漂移**：两条路径对碰撞掩码、刚体 mode、坐标换算的理解不一致，容易造成预览与定稿结果分歧。
2. **重复劳动**：实时与烘焙各自遍历场景、各自换算矩阵，代码分散且性能浪费。

## 二、变更内容

### 1. 新增统一物理 IR

- `shared/physics_ir.py`
  - 定义与后端无关的 `PhysicsModel / Bone / Rigid / Joint` 数据结构。
  - 提供 JSON / 二进制序列化、`digest()` 基线、`check()` 完整性校验。
  - 两个出口：
    - `to_native_descs()`：实时路径 → `NativeRigidDesc / NativeJointDesc`。
    - `to_pmx_bytes()`：烘焙路径 → mmdbake 用的精简 PMX 2.0。
  - 显式保留实时侧与烘焙侧的差异字段（`mode` vs `pmx_mode`、`collision_mask` vs `pmx_collision_mask` 等）。

- `shared/physics_ir_build.py`
  - `from_scene()`：Blender 场景 → 完整 IR，是唯一读取 mmd_tools 场景对象的转换入口。
  - `from_scene_bake()`：烘焙专用快速路径，只产出 PMX 字段，跳过实时专用计算与完整 IR 校验。

### 2. 实时路径接入 IR

- `realtime/physics/pmx_data_reader.py`
  - `read_model()` 增加可选参数：
    - `include_pairs`：是否计算实时 non-collision pairs。
    - `apply_parent_chain`：是否做动态父链 type2 → type1 降级。
    - `apply_zone_rules`：是否套用 zone rule。
  - 修复碰撞掩码语义 bug：mmd_tools 的 `collision_group_mask[i]` 中 True 表示“会碰撞”，原实现整体取反，导致 PMX mask=0xffff 的刚体（不与任何组碰撞）被当成与所有组互撞，是多段链抖动来源之一。

- `realtime/physics/bullet_native.py`
  - 新增 `add_model_from_ir()`，直接从 IR 构建 Bullet 刚体/关节。

- `realtime/physics/physics_world.py`
  - 装配优先走 IR，失败回退原 `add_rigid_bodies / add_non_collision_pairs / add_joints`。

### 3. 烘焙路径接入 IR + 快速路径优化

- `workflow/mmd_bake/scene_model.py`
  - 新增 `write_model_from_ir()` 与 `compare_with_ir()` / `compare_with_bake()`，不改原 `write_model()`。

- `workflow/mmd_bake/__init__.py::_model_file`
  - 生产路径优先：`from_scene_bake()` → `write_model_from_ir()`。
  - 失败依次回退：完整 IR → 旧 `write_model()`，保证可用性。

### 4. 遍历性能优化

- `realtime/physics/pmx_data_reader.py::_iter_children`
  - 原实现逐节点访问 `obj.children`，而它每次都会在 `bpy.data.objects` 上做 O(n) 过滤，多对象模型下是热点。
  - 改为使用 `obj.children_recursive`：一次建立 parent map 后深度优先展开，顺序一致、整体 O(n)。

## 三、性能数据（凌寒模型：519 骨 / 360 刚体 / 573 关节）

| 路径 | 优化前 | 优化后 | 变化 |
|---|---:|---:|---|
| 旧烘焙 `write_model` | 25.5 ms | 25.5 ms | 基准 |
| 完整 IR `from_scene` | 248 ms | 150.5 ms | −39% |
| **快速 BakeModel（生产烘焙路径）** | — | **20.3 ms** | **比旧路径还快 20%** |
| 实时 `read_model` | 294 ms | **106.4 ms** | −64% |
| 实时 `from_scene` | 243.9 ms | 146.8 ms | −40% |
| `to_native_descs` | — | 0.65 ms | 可忽略 |

## 四、正确性验证

- 三条路径产出的精简 PMX 均为 **121326 字节**，SHA-256 前缀一致：`ae4f85ab6b56b4e2`。
  - 旧 `write_model()` / 完整 IR / 快速 BakeModel 全部逐字节一致。
- 纯 Python 单测：`tests/test_physics_ir.py`，12 项全部通过。
- Blender 后台真模型验证：`tools/verify_ir.py`，`RESULT: PASS`。
- 实时侧 native desc 字段差异：0/360 刚体、0/573 关节。
- 端到端烘焙：因为喂给 `mmdbake.exe` 的 PMX 字节不变，物理结果与抖动指标保持一致。

## 五、保留的设计性差异（不是 bug）

| 差异 | 实时侧 | 烘焙侧 | 原因 |
|---|---|---|---|
| 刚体 mode | 动态父链中的 type2 降级为 type1 | 保留原始 type2 | 实时降级是为避开动态父链循环依赖求稳定；烘焙忠于模型作者设定 |
| collision_mask 语义 | 已修复为 PMX 同义（bit=1 不碰撞） | 与 PMX 同义 | 原实时侧整体取反是真 bug，已修正 |

IR 用 `mode / pmx_mode` 与 `collision_mask / pmx_collision_mask` 分别保存两套语义，不做静默合并。

## 六、团队注意点

1. `physics_ir.py` 只依赖 Python 标准库，可在 Blender 外独立测试。
2. `IR_VERSION` 变更需 +1；`from_binary()` 会拒绝版本不匹配的数据。
3. IR 的 `rotation` 存 `(x, y, z, w)`，与 native desc 布局一致，不要重排。
4. `from_scene_bake()` 的数值必须与旧 `write_model()` 逐字节一致；如改动矩阵/Vector 运算路径，务必跑 `compare_with_bake()`。
5. 两条生产路径都带 try/except 回退，IR 失败不会阻塞烘焙或实时预览。

## 七、验证命令

```bash
# 纯 Python 单测
python -m unittest discover -s tests -p "test_physics_ir.py" -v

# Blender 后台真模型字节一致性 + 序列化往返
blender.exe -b --python tools/verify_ir.py -- <model.pmx>

# 性能对比（旧路径 / 完整 IR / 快速 BakeModel / 实时 read_model）
blender.exe -b --python tools/bench_switch.py -- <model.pmx>
```

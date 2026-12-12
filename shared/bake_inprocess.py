"""进程内 MMD 物理烘焙（不依赖 mmdbake 可执行文件）。

为什么需要它：mmdbake 是独立进程 + saba + Win32 风格的 CLI（wmain / _wfopen），
是整套代码里唯一需要逐平台移植的部分。这里用包里已有的 pmx_bullet 动态库，
在 Blender 进程内跑同一套 Bullet 物理，把结果写回关键帧。

能保住的：
    - 同一份 Bullet 求解器、同一批 PMX 刚体与关节参数，物理结果同源
    - 跨平台只需一个 .so / .dll，不需要可执行文件

换掉的：
    - 没有进程边界，也就没有崩溃隔离
    - 采样（frame_set + 姿态写回）只能在主线程串行，这是 bpy 的硬约束

为此这里做了两处替代优化，用来追回一部分性能：
    1. 每帧的骨骼姿态用 pose.bones.foreach_get("matrix_basis") 一次性批量读取
    2. 关键帧先在起始帧建通道，再 keyframe_points.add + foreach_set("co") 一次灌满

运行方式：模态（TIMER），按时间片推进，界面不假死、可 ESC 取消。
结束时打印分段耗时——用来看瓶颈到底在 Bullet 里还是在 bpy 里。
"""

import time

import bpy
import numpy as np
from mathutils import Matrix


# --------------------------------------------------------------------------- #
# 通道定位（兼容 Blender 5.x 的分层 Action）
# --------------------------------------------------------------------------- #
def _all_fcurves(action):
    """收集 action 下的所有 F-Curve，兼容旧式 action.fcurves 与 4.4+ 的 layers/channelbags。

    注意：4.4+ 里 `action.fcurves` 是 legacy 兼容视图，和 channelbag 里的曲线是
    同一批对象。两边都收会得到重复项，导致同一通道被写两遍（实测写入耗时翻倍），
    所以这里按指针去重。
    """
    curves = []
    seen = set()
    sources = []
    try:
        sources.append(list(action.fcurves))
    except Exception:
        pass
    try:
        for layer in action.layers:
            for strip in layer.strips:
                for bag in getattr(strip, "channelbags", ()):
                    sources.append(list(bag.fcurves))
    except Exception:
        pass
    for group in sources:
        for fcu in group:
            try:
                key = fcu.as_pointer()
            except Exception:
                key = id(fcu)
            if key in seen:
                continue
            seen.add(key)
            curves.append(fcu)
    return curves


def _find_fcurve(curves, data_path, index):
    for fcu in curves:
        if fcu.data_path == data_path and fcu.array_index == index:
            return fcu
    return None


# --------------------------------------------------------------------------- #
# 参数
# --------------------------------------------------------------------------- #
def _scene_fps(scene):
    return scene.render.fps / scene.render.fps_base


def _timestep(settings):
    resolver = getattr(settings, "effective_fixed_timestep", None)
    if resolver is not None:
        return float(resolver())
    return float(settings.fixed_timestep)


def _gravity(settings):
    resolver = getattr(settings, "effective_gravity", None)
    if resolver is not None:
        return resolver()
    scale = float(getattr(settings, "gravity_scale", 1.0))
    return tuple(float(v) * scale for v in settings.gravity)


def _initialize(world, context, root, settings):
    world.initialize(
        context,
        root,
        settings.resolved_dll_path(),
        _gravity(settings),
        getattr(settings, "solver_iterations", 20),
        getattr(settings, "use_frame_offset", True),
        getattr(settings, "joint_stop_erp", -1.0),
        getattr(settings, "joint_stop_cfm", -1.0),
        getattr(settings, "locked_joint_stop_erp", 0.2),
        getattr(settings, "locked_joint_stop_cfm", 0.0002),
        getattr(settings, "prewarm_steps", 0),
        getattr(settings, "kinematic_smoothing", True),
        getattr(settings, "kinematic_smoothing_steps", 12),
        getattr(settings, "kinematic_smoothing_move", 0.03),
        getattr(settings, "kinematic_smoothing_angle", 8.0),
        0,
        getattr(settings, "locked_joint_pullback", True),
        getattr(settings, "resting_body_stabilization", False),
    )


# --------------------------------------------------------------------------- #
# 关键帧写入
# --------------------------------------------------------------------------- #
def _fill(fcu, frames, values):
    kp = fcu.keyframe_points
    try:
        kp.clear()
    except Exception:
        while len(kp):
            kp.remove(kp[0])
    kp.add(len(frames))
    co = np.empty(len(frames) * 2, dtype=np.float32)
    co[0::2] = frames
    co[1::2] = values
    kp.foreach_set("co", co)
    fcu.update()


def _write_channels(pb, curves, frames, loc, quat, eul, aa, sc):
    channels = [("location", loc)]
    if pb.rotation_mode == "QUATERNION":
        channels.append(("rotation_quaternion", quat))
    elif pb.rotation_mode == "AXIS_ANGLE":
        channels.append(("rotation_axis_angle", aa))
    else:
        channels.append(("rotation_euler", eul))
    channels.append(("scale", sc))

    for prop, values in channels:
        # 全量写入：每个物理骨的位置/旋转/缩放、每一帧都要有关键帧，
        # 不做"恒定通道省略"，避免下游回放时丢数据。
        path = pb.path_from_id(prop)
        for axis in range(values.shape[1]):
            fcu = _find_fcurve(curves, path, axis)
            if fcu is None:
                raise KeyError(f"missing fcurve {path}[{axis}]")
            _fill(fcu, frames, values[:, axis])
        path = pb.path_from_id(prop)
        for axis in range(values.shape[1]):
            fcu = _find_fcurve(curves, path, axis)
            if fcu is None:
                raise KeyError(f"missing fcurve {path}[{axis}]")
            _fill(fcu, frames, values[:, axis])


def _sync_action_slot(armature):
    """把 action slot 绑定到骨架上，否则 4.4+ 的分层 action 不会被求值。

    实测：action 已挂在骨架但 action_slot 为 None 时，关键帧写得再对，播放时
    姿态也不会跟随动画（拖动时间轴看到的还是旧的静态姿态）。
    """
    anim = armature.animation_data
    if anim is None or anim.action is None or anim.action_slot is not None:
        return
    slots = getattr(anim.action, "slots", None)
    if not slots:
        return
    for slot in slots:
        if getattr(slot, "target_id_type", None) == armature.id_type:
            anim.action_slot = slot
            return
    anim.action_slot = slots[0]


def _write_keys(armature, bone_names, raw, start, end):
    """把 raw[frame, bone, 16] 写成骨骼关键帧，返回实际使用的写入方式。"""
    created = []
    for name in bone_names:
        pb = armature.pose.bones.get(name)
        if pb is None:
            continue
        # 先用当前值在起始帧建一次通道，让 Blender 自己把 action / slot 建正确；
        # 这些值随后会被整体覆盖。keyframe_insert 带 frame=，不需要切帧。
        pb.keyframe_insert(data_path="location", frame=start)
        if pb.rotation_mode == "QUATERNION":
            pb.keyframe_insert(data_path="rotation_quaternion", frame=start)
        elif pb.rotation_mode == "AXIS_ANGLE":
            pb.keyframe_insert(data_path="rotation_axis_angle", frame=start)
        else:
            pb.keyframe_insert(data_path="rotation_euler", frame=start)
        pb.keyframe_insert(data_path="scale", frame=start)
        created.append(pb)

    anim = armature.animation_data
    action = anim.action if anim is not None else None
    _sync_action_slot(armature)
    curves = _all_fcurves(action) if action is not None else []
    if not curves:
        return _write_keys_fallback(armature, bone_names, raw, start, end)

    frames = np.arange(start, end + 1, dtype=np.float32)
    n = len(frames)
    pose_index = {pb.name: i for i, pb in enumerate(armature.pose.bones)}

    for pb in created:
        bi = pose_index[pb.name]
        loc = np.empty((n, 3), dtype=np.float32)
        quat = np.empty((n, 4), dtype=np.float32)
        eul = np.empty((n, 3), dtype=np.float32)
        aa = np.empty((n, 4), dtype=np.float32)
        sc = np.empty((n, 3), dtype=np.float32)
        for i in range(n):
            # pose.bones.foreach_get("matrix_basis") 返回的是列主序的 16 个浮点数，
            # 直接 reshape 成 4x4 会丢掉平移、并把旋转取成逆旋转，必须转置回来。
            m = Matrix(raw[i, bi].reshape(4, 4).tolist()).transposed()
            t, r, s = m.decompose()
            loc[i] = (t.x, t.y, t.z)
            quat[i] = (r.w, r.x, r.y, r.z)
            sc[i] = (s.x, s.y, s.z)
            if pb.rotation_mode == "AXIS_ANGLE":
                aa[i] = (r.angle, r.axis.x, r.axis.y, r.axis.z)
            elif pb.rotation_mode != "QUATERNION":
                e = m.to_euler(pb.rotation_euler.order)
                eul[i] = (e.x, e.y, e.z)

        try:
            _write_channels(pb, curves, frames, loc, quat, eul, aa, sc)
        except KeyError:
            # 通道布局与预期不一致（自定义 action/slot），退回安全路径
            return _write_keys_fallback(armature, bone_names, raw, start, end)

    return "bulk"


def _write_keys_fallback(armature, bone_names, raw, start, end):
    """慢但稳的逐帧插入，批量路径遇到未知通道布局时使用。"""
    pose_index = {pb.name: i for i, pb in enumerate(armature.pose.bones)}
    for i, frame in enumerate(range(start, end + 1)):
        for name in bone_names:
            pb = armature.pose.bones.get(name)
            if pb is None:
                continue
            bi = pose_index[name]
            pb.matrix_basis = Matrix(raw[i, bi].reshape(4, 4).tolist()).transposed()
            pb.keyframe_insert(data_path="location", frame=frame)
            if pb.rotation_mode == "QUATERNION":
                pb.keyframe_insert(data_path="rotation_quaternion", frame=frame)
            elif pb.rotation_mode == "AXIS_ANGLE":
                pb.keyframe_insert(data_path="rotation_axis_angle", frame=frame)
            else:
                pb.keyframe_insert(data_path="rotation_euler", frame=frame)
            pb.keyframe_insert(data_path="scale", frame=frame)
    return "fallback"


# --------------------------------------------------------------------------- #
# 会话：建立一次物理世界，按时间片推进，最后统一写关键帧
# --------------------------------------------------------------------------- #
class BakeSession:
    def __init__(self, context, start, end, settings, root=None, preroll=None,
                 combined_substeps=True, write_keys=True):
        from ..realtime.physics import physics_world, pmx_data_reader

        self.context = context
        self.scene = context.scene
        self.start = int(start)
        self.end = int(end)
        self.combined_substeps = bool(combined_substeps)
        self.write_keys = bool(write_keys)
        if self.end < self.start:
            raise RuntimeError("结束帧必须不小于起始帧")
        self.preroll = int(getattr(settings, "bake_preroll", 0)) if preroll is None else int(preroll)

        if root is None:
            root = pmx_data_reader.find_root_object(context.active_object)
        if root is None:
            raise RuntimeError("请先选中 MMD 模型根对象")

        fps = _scene_fps(self.scene)
        seconds_per_frame = 1.0 / fps
        self.substeps = max(1, round(seconds_per_frame / _timestep(settings)))
        self.dt = seconds_per_frame / self.substeps
        self.time_scale = max(0.0, float(getattr(settings, "time_scale", 1.0)))

        self.frame_before = self.scene.frame_current
        self.scene.frame_set(self.start)

        self.world = physics_world.PhysicsWorld()
        self.finished = False
        try:
            _initialize(self.world, context, root, settings)
            self.armature = self.world.model.armature
            if self.armature is None:
                raise RuntimeError("选中的模型没有骨架")

            names = list(self.world.dynamic_bone_names())
            pose_names = [pb.name for pb in self.armature.pose.bones]
            self.pose_index = {name: i for i, name in enumerate(pose_names)}
            self.bone_names = [n for n in names if n in self.pose_index]
            if not self.bone_names:
                raise RuntimeError("模型里没有受物理驱动的骨骼")

            self.n_bones = len(pose_names)
            self.n_frames = self.end - self.start + 1
            self.raw = np.empty((self.n_frames, self.n_bones, 16), dtype=np.float32)
            self.buffer = np.empty(self.n_bones * 16, dtype=np.float32)

            # 预热：只推进物理，不写关键帧
            self.scene.frame_set(self.start)
            self.world.flush_depsgraph()
            for _ in range(self.preroll):
                for _ in range(self.substeps):
                    self.world.step(self.dt * self.time_scale, 1)
            self.world.flush_depsgraph()

            self.index = 0
            self.step_seconds = 0.0
            self.t_start = time.perf_counter()
        except Exception:
            self.world.destroy()
            self.scene.frame_set(self.frame_before)
            raise

    # ---- 逐帧推进 ----
    def _sample_one(self):
        frame = self.start + self.index
        self.scene.frame_set(frame)
        self.world.flush_depsgraph()
        if self.combined_substeps:
            # 一次调用推进整帧：Bullet 内部按 max_substeps 分子步，
            # 但 bpy 侧的 kinematic 收集与姿态写回只做一次（原来是每个子步一次）。
            self.world.step(self.dt * self.substeps * self.time_scale, self.substeps)
        else:
            for _ in range(self.substeps):
                self.world.step(self.dt * self.time_scale, 1)
        # 这里刻意不再 flush_depsgraph：解算后写的是 matrix_basis（属性本身，不是求值结果），
        # 读它不需要重算依赖图；而这一步会触发整条骨架重算，实测约 15 ms/帧。
        # 下一帧的 frame_set 本来就会做完整求值，所以省掉它不影响结果。
        try:
            self.armature.pose.bones.foreach_get("matrix_basis", self.buffer)
            self.raw[self.index] = self.buffer.reshape(self.n_bones, 16)
        except Exception:
            # foreach_get 不可用（或缓冲类型不匹配）时退回逐骨读取
            for j, pb in enumerate(self.armature.pose.bones):
                flat = [v for row in pb.matrix_basis for v in row]
                self.buffer[j * 16:(j + 1) * 16] = flat
            self.raw[self.index] = self.buffer.reshape(self.n_bones, 16)
        self.index += 1

    def advance(self, budget_seconds=0.05):
        """在时间预算内尽量多推进几帧，返回是否已经采完。"""
        deadline = time.perf_counter() + budget_seconds
        while self.index < self.n_frames:
            t0 = time.perf_counter()
            self._sample_one()
            self.step_seconds += time.perf_counter() - t0
            if time.perf_counter() >= deadline:
                break
        return self.index >= self.n_frames

    # ---- 收尾 ----
    def finish(self):
        perf = dict(getattr(self.world, "performance", {}) or {})
        if self.write_keys:
            t_write = time.perf_counter()
            mode = _write_keys(self.armature, self.bone_names, self.raw, self.start, self.end)
            write_s = time.perf_counter() - t_write
        else:
            mode = "probe"
            write_s = 0.0
        total_s = time.perf_counter() - self.t_start

        stats = {
            "frames": self.n_frames,
            "bones": len(self.bone_names),
            "substeps": self.substeps,
            "mode": mode,
            "substeps_mode": "combined" if self.combined_substeps else "per-step",
            "sample_ms_per_frame": self.step_seconds * 1000.0 / max(1, self.n_frames),
            "native_ms": float(perf.get("avg_native_ms", 0.0)),
            "collect_ms": float(perf.get("avg_collect_ms", 0.0)),
            "readback_ms": float(perf.get("avg_readback_ms", 0.0)),
            "apply_ms": float(perf.get("avg_apply_ms", 0.0)),
            "flush_ms": float(perf.get("avg_flush_ms", 0.0)),
            "write_s": write_s,
            "total_s": total_s,
            "body_count": int(perf.get("body_count", 0)),
            "joint_count": int(perf.get("joint_count", 0)),
        }
        self.close()
        return stats

    def close(self):
        if self.finished:
            return
        self.finished = True
        try:
            self.world.destroy()
        finally:
            self.scene.frame_set(self.frame_before)


def summary_text(stats):
    return (
        f"{stats['frames']} 帧 × {stats['bones']} 骨（{stats['body_count']} 刚体/{stats['joint_count']} 关节，"
        f"{stats['substeps']} 子步/{stats['substeps_mode']}）："
        f"采样 {stats['sample_ms_per_frame']:.1f} ms/帧 "
        f"[解算 {stats['native_ms']:.1f} / 收集 {stats['collect_ms']:.1f} / "
        f"写回 {stats['apply_ms'] + stats['readback_ms']:.1f} / 刷新 {stats['flush_ms']:.1f}]，"
        f"写关键帧 {stats['write_s']:.2f}s，总 {stats['total_s']:.2f}s（{stats['mode']}）"
    )


# --------------------------------------------------------------------------- #
# 操作符：模态驱动，界面不假死，ESC 可取消
# --------------------------------------------------------------------------- #
class MMDSTUDIO_OT_bake_inprocess(bpy.types.Operator):
    """不依赖 mmdbake，直接用包里的 Bullet 库在进程内烘焙物理（实验）"""

    bl_idname = "mmd_studio.bake_inprocess"
    bl_label = "进程内烘焙（实验）"
    bl_options = {"REGISTER", "INTERNAL"}

    combined_substeps: bpy.props.BoolProperty(
        name="合并子步",
        description="整帧只做一次姿态收集与写回，子步交给 Bullet 内部拆分（更快）",
        default=True,
    )
    probe: bpy.props.BoolProperty(name="只测速", default=False, options={"SKIP_SAVE"})

    _timer = None
    _session = None
    _last_update = 0.0

    def execute(self, context):
        settings = getattr(context.scene, "pmx_physics", None)
        if settings is None:
            self.report({"ERROR"}, "实时物理模块未加载，无法获取物理参数")
            return {"CANCELLED"}

        from . import backend as shared_backend

        allowed, reason = shared_backend.claim_bake(context)
        if not allowed:
            self.report({"ERROR"}, reason)
            return {"CANCELLED"}

        start = int(settings.bake_start)
        end = int(settings.bake_end)
        if self.probe:
            end = min(end, start + 29)

        try:
            self._session = BakeSession(
                context,
                start,
                end,
                settings,
                root=getattr(settings, "model_root", None),
                preroll=int(getattr(settings, "bake_preroll", 0)),
                combined_substeps=self.combined_substeps,
                write_keys=not self.probe,
            )
        except Exception as exc:
            shared_backend.release_bake(context)
            self.report({"ERROR"}, f"初始化失败：{exc}")
            return {"CANCELLED"}

        wm = context.window_manager
        wm.progress_begin(0, 100)
        self._last_update = 0.0
        self._timer = wm.event_timer_add(0.02, window=context.window)
        wm.modal_handler_add(self)
        self.report({"INFO"}, "进程内烘焙开始，ESC 可取消")
        return {"RUNNING_MODAL"}

    def modal(self, context, event):
        if event.type == "ESC":
            return self._abort(context, "已取消进程内烘焙")
        if event.type != "TIMER":
            return {"PASS_THROUGH"}

        try:
            done = self._session.advance(0.05)
        except Exception as exc:
            return self._abort(context, f"解算中断：{exc}")

        now = time.perf_counter()
        if now - self._last_update > 0.2:
            self._last_update = now
            pct = int(self._session.index * 100 / max(1, self._session.n_frames))
            context.window_manager.progress_update(pct)
            try:
                context.workspace.status_text_set(
                    f"进程内烘焙 {self._session.index}/{self._session.n_frames}"
                )
            except Exception:
                pass

        if not done:
            return {"RUNNING_MODAL"}
        return self._finish(context)

    def _finish(self, context):
        from . import backend as shared_backend

        session = self._session
        try:
            stats = session.finish()
        except Exception as exc:
            session.close()
            return self._teardown(context, f"写关键帧失败：{exc}")
        text = summary_text(stats)
        context.scene["mmd_studio_last_bake"] = text
        return self._teardown(context, text)

    def _abort(self, context, message):
        if self._session is not None:
            self._session.close()
        return self._teardown(context, message)

    def _teardown(self, context, message):
        from . import backend as shared_backend

        wm = context.window_manager
        if self._timer is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None
        wm.progress_end()
        try:
            context.workspace.status_text_set(None)
        except Exception:
            pass
        shared_backend.release_bake(context)
        self._session = None

        level = "INFO" if not message.startswith(("解算中断", "写关键帧失败", "已取消")) else "WARNING"
        self.report({level}, message)
        return {"FINISHED"}


def bake(context, start, end, settings, root=None, preroll=None, progress=None,
         combined_substeps=True, write_keys=True):
    """同步版本，供脚本或测试直接调用。"""
    session = BakeSession(context, start, end, settings, root=root, preroll=preroll,
                          combined_substeps=combined_substeps, write_keys=write_keys)
    try:
        while not session.advance(0.2):
            if progress is not None:
                progress(session.index, session.n_frames, start + session.index)
        return session.finish()
    finally:
        session.close()

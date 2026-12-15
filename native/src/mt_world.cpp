#include "mt_world.h"

#include <chrono>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <unordered_map>
#include <utility>

// 诊断输出统一写到固定文件，避免 Blender 后台模式下 stderr 被吞。
// 只有显式设置 PMX_MT_LOG 才写日志：正式运行没有任何文件 I/O。
static void mtDiagLog(const char* fmt, ...)
{
    const char* path = std::getenv("PMX_MT_LOG");
    if (!path) {
        return;
    }
    FILE* fp = std::fopen(path, "a");
    if (!fp) {
        return;
    }
    va_list args;
    va_start(args, fmt);
    std::vfprintf(fp, fmt, args);
    va_end(args);
    std::fclose(fp);
}

#include "BulletCollision/CollisionDispatch/btSimulationIslandManager.h"

namespace
{
bool mtDebugEnabled();
void mtDebugAdd(const char* label, double ms);
} // namespace

#if defined(_MSC_VER) && defined(PMX_MT_SEH_DIAG)
#include <windows.h>
#pragma comment(lib, "kernel32.lib")

namespace
{
    // 诊断用：把结构化异常（AV 等）的故障指令地址、故障地址与栈回溯打到 stderr，
    // 供事后用 pmx_bullet.map 离线定位到具体函数。
    int mtDumpException(const EXCEPTION_POINTERS* info, int batchIndex, int worker,
                        int bodyCount, int manifoldCount, int constraintCount)
    {
        const EXCEPTION_RECORD* rec = info->ExceptionRecord;
        HMODULE module = 0;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCSTR>(rec->ExceptionAddress), &module);
        const auto base = reinterpret_cast<unsigned long long>(module);
        const auto addr = reinterpret_cast<unsigned long long>(rec->ExceptionAddress);
        mtDiagLog(
                     "[mt] AV code=0x%08lX addr=0x%llX fault=0x%llX base=0x%llX rva=0x%llX batch=%d worker=%d bodies=%d manifolds=%d constraints=%d\n",
                     static_cast<unsigned long>(rec->ExceptionCode), addr,
                     rec->NumberParameters > 1 ? static_cast<unsigned long long>(rec->ExceptionInformation[1]) : 0ULL,
                     base, addr - base, batchIndex, worker, bodyCount, manifoldCount, constraintCount);
        void* frames[24] = {};
        const USHORT count = RtlCaptureStackBackTrace(1, 24, frames, 0);
        for (USHORT i = 0; i < count; ++i) {
            const auto pc = reinterpret_cast<unsigned long long>(frames[i]);
            mtDiagLog( "[mt]   #%d 0x%llX rva=0x%llX\n", i, pc, pc - base);
        }
        std::fflush(stderr);
        return EXCEPTION_EXECUTE_HANDLER;
    }
} // namespace
#endif

namespace mmdstudio
{

namespace
{

SIMD_FORCE_INLINE int constraintIslandId(const btTypedConstraint* constraint)
{
    const btCollisionObject& bodyA = constraint->getRigidBodyA();
    const btCollisionObject& bodyB = constraint->getRigidBodyB();
    return bodyA.getIslandTag() >= 0 ? bodyA.getIslandTag() : bodyB.getIslandTag();
}

class ConstraintIslandPredicate
{
public:
    bool operator()(const btTypedConstraint* lhs, const btTypedConstraint* rhs) const
    {
        return constraintIslandId(lhs) < constraintIslandId(rhs);
    }
};

// 一批：若干岛合并后交给一次 solveGroup 的刚体 / 接触流形 / 关节。
struct SolveBatch
{
    btAlignedObjectArray<btCollisionObject*> bodies;
    btAlignedObjectArray<btPersistentManifold*> manifolds;
    btAlignedObjectArray<btTypedConstraint*> constraints;

    int size() const { return bodies.size() + manifolds.size() + constraints.size(); }
    void clear()
    {
        bodies.resize(0);
        manifolds.resize(0);
        constraints.resize(0);
    }
};

// 与单线程 InplaceSolverIslandCallback 完全相同的合批规则，只是不立即求解，
// 而是把最终批次存起来，交给线程池并行解。
class MtIslandCallback : public btSimulationIslandManager::IslandCallback
{
public:
    MtIslandCallback(
        btContactSolverInfo* solverInfo,
        btAlignedObjectArray<btTypedConstraint*>& sortedConstraints,
        btDispatcher* dispatcher)
        : solverInfo_(solverInfo), sorted_(sortedConstraints), dispatcher_(dispatcher)
    {
        current_.bodies.resize(0);
        current_.manifolds.resize(0);
        current_.constraints.resize(0);
    }

    void processIsland(
        btCollisionObject** bodies,
        int numBodies,
        btPersistentManifold** manifolds,
        int numManifolds,
        int islandId) override
    {
        // Bullet 的 btSimulationIslandManager 每处理完一个岛就把 m_islandBodies 清空、
        // 并只把本岛的流形段（startManifold / numIslandManifolds）交给回调：
        // bodies 与 manifolds 都已经是"本岛"的互斥切片，不能再按累计前缀二次切片。
        // （旧实现按累计前缀切片，第二个岛起 sliceCount 变负、刚体数为 0 而流形非空，
        //  求解器拿不到对应 solver body，解引用空指针直接 AV——多线程才走到这条路。）
        if (islandId < 0) {
            // 不拆岛：所有东西一次解完，单线程也是这条路径。
            SolveBatch batch;
            append(batch, bodies, numBodies, manifolds, numManifolds,
                   sorted_.size() ? &sorted_[0] : 0, sorted_.size());
            batches_.push_back(std::move(batch));
            return;
        }

        btTypedConstraint** startConstraint = 0;
        int numCurConstraints = 0;
        int i = 0;
        for (; i < sorted_.size(); ++i) {
            if (constraintIslandId(sorted_[i]) == islandId) {
                startConstraint = &sorted_[i];
                break;
            }
        }
        for (; i < sorted_.size(); ++i) {
            if (constraintIslandId(sorted_[i]) == islandId) {
                ++numCurConstraints;
            }
        }

        btCollisionObject** islandBodies = bodies;
        const int islandBodyCount = numBodies > 0 ? numBodies : 0;

        if (solverInfo_->m_minimumSolverBatchSize <= 1) {
            SolveBatch batch;
            append(batch, islandBodies, islandBodyCount, manifolds, numManifolds, startConstraint, numCurConstraints);
            batches_.push_back(std::move(batch));
            return;
        }

        append(current_, islandBodies, islandBodyCount, manifolds, numManifolds, startConstraint, numCurConstraints);
        if (current_.constraints.size() + current_.manifolds.size() > solverInfo_->m_minimumSolverBatchSize) {
            flushCurrent();
        }
    }

    void finish()
    {
        flushCurrent();
    }

    std::vector<SolveBatch>& batches() { return batches_; }

private:
    static void append(
        SolveBatch& batch,
        btCollisionObject** bodies,
        int numBodies,
        btPersistentManifold** manifolds,
        int numManifolds,
        btTypedConstraint** constraints,
        int numConstraints)
    {
        for (int i = 0; i < numBodies; ++i) {
            batch.bodies.push_back(bodies[i]);
        }
        for (int i = 0; i < numManifolds; ++i) {
            batch.manifolds.push_back(manifolds[i]);
        }
        for (int i = 0; i < numConstraints; ++i) {
            batch.constraints.push_back(constraints[i]);
        }
    }

    void flushCurrent()
    {
        if (current_.size() == 0) {
            return;
        }
        batches_.push_back(std::move(current_));
        current_ = SolveBatch();
        current_.bodies.resize(0);
        current_.manifolds.resize(0);
        current_.constraints.resize(0);
    }

    btContactSolverInfo* solverInfo_;
    btAlignedObjectArray<btTypedConstraint*>& sorted_;
    btDispatcher* dispatcher_;
    SolveBatch current_;
    std::vector<SolveBatch> batches_;
};

} // namespace

btMtDiscreteDynamicsWorld::btMtDiscreteDynamicsWorld(
    btDispatcher* dispatcher,
    btBroadphaseInterface* pairCache,
    btConstraintSolver* mainSolver,
    btCollisionConfiguration* configuration,
    int threads)
    : btDiscreteDynamicsWorld(dispatcher, pairCache, mainSolver, configuration),
      pool_(threads < 2 ? 2 : threads)
{
    for (int i = 0; i < pool_.threadCount(); ++i) {
        threadSolvers_.push_back(std::make_unique<btSequentialImpulseConstraintSolver>());
    }
    // 每个线程的求解器沿用主求解器的求解器模式与种子，避免行为差异。
    static_cast<btSequentialImpulseConstraintSolver*>(mainSolver);
}

namespace
{

bool mtDebugEnabled()
{
    static const bool enabled = std::getenv("PMX_MT_DEBUG") != 0;
    return enabled;
}

void mtDebugAdd(const char* label, double ms)
{
    struct Slot
    {
        const char* label;
        double total;
        int calls;
    };
    static Slot slots[] = {{"collision", 0.0, 0}, {"solve", 0.0, 0}, {"integrate", 0.0, 0}, {"other", 0.0, 0}};
    for (Slot& slot : slots) {
        if (std::strcmp(slot.label, label) == 0) {
            slot.total += ms;
            ++slot.calls;
            if (slot.calls % 60 == 0) {
                mtDiagLog( "[mt] %s avg_ms=%.3f calls=%d\n", label, slot.total / slot.calls, slot.calls);
            }
            return;
        }
    }
}

} // namespace

btMtDiscreteDynamicsWorld::~btMtDiscreteDynamicsWorld() = default;

void btMtDiscreteDynamicsWorld::predictUnconstraintMotion(btScalar timeStep)
{
    btDiscreteDynamicsWorld::predictUnconstraintMotion(timeStep);
    if (mtDebugEnabled()) {
        // 记录本子步"预测结束"的时点，用来量出碰撞检测（含预测性接触）的耗时
        lastPredictClock_ = std::chrono::steady_clock::now();
        predictStampValid_ = true;
    }
}

void btMtDiscreteDynamicsWorld::calculateSimulationIslands()
{
    if (mtDebugEnabled() && predictStampValid_) {
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - lastPredictClock_).count();
        mtDebugAdd("collision", ms);
        predictStampValid_ = false;
    }
    btDiscreteDynamicsWorld::calculateSimulationIslands();
}

void btMtDiscreteDynamicsWorld::integrateTransforms(btScalar timeStep)
{
    if (!mtDebugEnabled()) {
        btDiscreteDynamicsWorld::integrateTransforms(timeStep);
        return;
    }
    const auto start = std::chrono::steady_clock::now();
    btDiscreteDynamicsWorld::integrateTransforms(timeStep);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    mtDebugAdd("integrate", ms);
}

void btMtDiscreteDynamicsWorld::solveConstraints(btContactSolverInfo& solverInfo)
{
    BT_PROFILE("solveConstraints(mt)");

    static const bool debug = std::getenv("PMX_MT_DEBUG") != 0;
    static int debugCalls = 0;
    static double debugBatchSum = 0.0;
    static double debugSolveMs = 0.0;
    const auto timeStart = std::chrono::steady_clock::now();

    btConstraintSolver* mainSolver = getConstraintSolver();

    btAlignedObjectArray<btTypedConstraint*> sortedConstraints;
    sortedConstraints.resize(getNumConstraints());
    for (int i = 0; i < getNumConstraints(); ++i) {
        sortedConstraints[i] = getConstraint(i);
    }
    // 与单线程同样的 quickSort（不稳定排序也要一致，否则批内顺序会变）。
    sortedConstraints.quickSort(ConstraintIslandPredicate());

    btDispatcher* dispatcher = getDispatcher();
    MtIslandCallback callback(&solverInfo, sortedConstraints, dispatcher);

    mainSolver->prepareSolve(getCollisionWorld()->getNumCollisionObjects(), dispatcher->getNumManifolds());
    getSimulationIslandManager()->buildAndProcessIslands(dispatcher, getCollisionWorld(), &callback);
    callback.finish();

    std::vector<SolveBatch>& batches = callback.batches();
    const int batchCount = static_cast<int>(batches.size());

    // 诊断：同一刚体是否被多个批次同时解 —— 并行求解不允许（companionId 与冲量写回会互相踩）。
    static const bool dupDiag = std::getenv("PMX_MT_DUP") != 0;
    if (dupDiag) {
        std::unordered_map<const btCollisionObject*, int> seen;
        long long totalBodies = 0;
        for (int i = 0; i < batchCount; ++i) {
            for (int b = 0; b < batches[i].bodies.size(); ++b) {
                const btCollisionObject* body = batches[i].bodies[b];
                ++seen[body];
                ++totalBodies;
            }
        }
        int dupBodies = 0;
        int dupDynamic = 0;
        int shown = 0;
        for (const auto& kv : seen) {
            if (kv.second <= 1) {
                continue;
            }
            ++dupBodies;
            const btRigidBody* rb = btRigidBody::upcast(kv.first);
            const bool dynamic = rb && rb->getInvMass() > 0.0f;
            if (dynamic) {
                ++dupDynamic;
            }
            if (shown < 5) {
                mtDiagLog( "[mt] dup body=%p count=%d invMass=%g kinematic=%d\n", (const void*)kv.first,
                             kv.second, rb ? rb->getInvMass() : -1.0f, rb ? (rb->isKinematicObject() ? 1 : 0) : -1);
                ++shown;
            }
        }
        mtDiagLog( "[mt] batches=%d bodies=%lld unique=%zu dup=%d dupDynamic=%d\n", batchCount, totalBodies,
                     seen.size(), dupBodies, dupDynamic);
    }

    // 诊断开关：PMX_MT_SERIAL=1 时在 mt 世界里串行求解（保留多线程世界与岛拆分，
    // 只去掉并发），用来区分"并发数据竞争"和"岛/批划分本身"的问题。
    static const bool serialSolve = std::getenv("PMX_MT_SERIAL") != 0;

    auto runBatch = [this, &batches, &solverInfo, dispatcher](int index, int worker) {
        SolveBatch& batch = batches[index];
        btConstraintSolver* solver = threadSolvers_[worker].get();
#if defined(_MSC_VER) && defined(PMX_MT_SEH_DIAG)
        __try {
#endif
            solver->solveGroup(
                batch.bodies.size() ? &batch.bodies[0] : 0,
                batch.bodies.size(),
                batch.manifolds.size() ? &batch.manifolds[0] : 0,
                batch.manifolds.size(),
                batch.constraints.size() ? &batch.constraints[0] : 0,
                batch.constraints.size(),
                solverInfo,
                getDebugDrawer(),
                dispatcher);
#if defined(_MSC_VER) && defined(PMX_MT_SEH_DIAG)
        }
        __except (mtDumpException(GetExceptionInformation(), index, worker,
                                  static_cast<int>(batch.bodies.size()),
                                  static_cast<int>(batch.manifolds.size()),
                                  static_cast<int>(batch.constraints.size()))) {
            std::abort();
        }
#endif
        batch.clear();
    };

    if (serialSolve) {
        for (int index = 0; index < batchCount; ++index) {
            runBatch(index, 0);
        }
    }
    else {
        pool_.parallelFor(batchCount, runBatch);
    }

    mainSolver->allSolved(solverInfo, getDebugDrawer());

    if (debug) {
        const auto timeEnd = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(timeEnd - timeStart).count();
        debugBatchSum += batchCount;
        debugSolveMs += ms;
        ++debugCalls;
        if (debugCalls % 60 == 0) {
            std::fprintf(
                stderr,
                "[mt] calls=%d avg_batches=%.2f avg_solve_ms=%.3f threads=%d\n",
                debugCalls,
                debugBatchSum / debugCalls,
                debugSolveMs / debugCalls,
                getThreadCount());
        }
    }
}

} // namespace mmdstudio




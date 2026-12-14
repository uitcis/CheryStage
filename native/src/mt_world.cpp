#include "mt_world.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "BulletCollision/CollisionDispatch/btSimulationIslandManager.h"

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
        if (islandId < 0) {
            // 不拆岛：所有东西一次解完，单线程也是这条路径。
            SolveBatch batch;
            append(batch, bodies, numBodies, manifolds, numManifolds, &sorted_[0], sorted_.size());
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

        if (solverInfo_->m_minimumSolverBatchSize <= 1) {
            SolveBatch batch;
            append(batch, bodies, numBodies, manifolds, numManifolds, startConstraint, numCurConstraints);
            batches_.push_back(std::move(batch));
            return;
        }

        append(current_, bodies, numBodies, manifolds, numManifolds, startConstraint, numCurConstraints);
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

btMtDiscreteDynamicsWorld::~btMtDiscreteDynamicsWorld() = default;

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

    pool_.parallelFor(batchCount, [this, &batches, &solverInfo, dispatcher](int index, int worker) {
        SolveBatch& batch = batches[index];
        btConstraintSolver* solver = threadSolvers_[worker].get();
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
        batch.clear();
    });

    mainSolver->allSolved(solverInfo, getDebugDrawer());

    if (debug) {
        const auto timeEnd = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(timeEnd - timeStart).count();
        debugBatchSum += batchCount;
        debugSolveMs += ms;
        ++debugCalls;
        if (debugCalls % 120 == 0) {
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

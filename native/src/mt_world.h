// 实时物理的岛级多线程求解（Bullet 2.82，不改变批量划分，结果与单线程逐位一致）。
//
// Bullet 2.82 的 btDiscreteDynamicsWorld::solveConstraints 会把"岛"合并成若干批
// （m_minimumSolverBatchSize，默认 128 条约束/接触），再逐批调用 solveGroup。
// 这些批次之间刚体集合互不相交，所以按批并行求解在数学上是等价的：
// 只要批的划分与顺序和单线程完全一致，各批的求解结果就逐位相同。
//
// 这里的做法：
//   1. 复刻单线程的排序（quickSort by island id）与合批规则，得到完全相同的批；
//   2. 每个工作线程持有自己的 btSequentialImpulseConstraintSolver（该对象有内部
//      缓存，不能共享），按批并行 solveGroup；
//   3. 主线程也参与取任务，批数少于线程数时不浪费。
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "btBulletDynamicsCommon.h"

#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"
#include "BulletCollision/CollisionDispatch/btManifoldResult.h"

namespace mmdstudio
{

class IslandJobPool
{
public:
    explicit IslandJobPool(int threads)
    {
        for (int i = 1; i < threads; ++i) {
            workers_.emplace_back([this, i]() { workerLoop(i); });
        }
    }

    ~IslandJobPool()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_ = true;
        }
        wake_.notify_all();
        for (auto& worker : workers_) {
            worker.join();
        }
    }

    int threadCount() const { return static_cast<int>(workers_.size()) + 1; }

    // fn(index, workerId)。workerId 0 = 主线程。
    template <typename Fn>
    void parallelFor(int count, Fn fn)
    {
        if (count <= 0) {
            return;
        }
        if (workers_.empty() || count == 1) {
            for (int i = 0; i < count; ++i) {
                fn(i, 0);
            }
            return;
        }
        std::function<void(int, int)> job = [&fn](int index, int worker) { fn(index, worker); };
        {
            std::lock_guard<std::mutex> lock(mutex_);
            job_ = &job;
            count_ = count;
            next_.store(0, std::memory_order_relaxed);
            active_ = static_cast<int>(workers_.size());
            ++generation_;
        }
        wake_.notify_all();
        drain(0);
        {
            std::unique_lock<std::mutex> lock(mutex_);
            done_.wait(lock, [this]() { return active_ == 0; });
            job_ = nullptr;
        }
    }

private:
    void drain(int workerId)
    {
        for (;;) {
            int index = next_.fetch_add(1, std::memory_order_relaxed);
            if (index >= count_) {
                return;
            }
            (*job_)(index, workerId);
        }
    }

    void workerLoop(int workerId)
    {
        int seen = 0;
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [this, &seen]() { return quit_ || generation_ != seen; });
                if (quit_) {
                    return;
                }
                seen = generation_;
            }
            drain(workerId);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (--active_ == 0) {
                    done_.notify_one();
                }
            }
        }
    }

    std::vector<std::thread> workers_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::condition_variable done_;
    const std::function<void(int, int)>* job_ = nullptr;
    int count_ = 0;
    std::atomic<int> next_{0};
    int generation_ = 0;
    int active_ = 0;
    bool quit_ = false;
};

class btMtDiscreteDynamicsWorld : public btDiscreteDynamicsWorld
{
public:
    btMtDiscreteDynamicsWorld(
        btDispatcher* dispatcher,
        btBroadphaseInterface* pairCache,
        btConstraintSolver* mainSolver,
        btCollisionConfiguration* configuration,
        int threads);

    ~btMtDiscreteDynamicsWorld() override;

    void solveConstraints(btContactSolverInfo& solverInfo) override;

    void predictUnconstraintMotion(btScalar timeStep) override;

    void calculateSimulationIslands() override;

    void integrateTransforms(btScalar timeStep) override;

    int getThreadCount() const { return pool_.threadCount(); }

private:
    IslandJobPool pool_;
    std::vector<std::unique_ptr<btSequentialImpulseConstraintSolver>> threadSolvers_;
    std::chrono::steady_clock::time_point lastPredictClock_{};
    bool predictStampValid_ = false;
};

} // namespace mmdstudio

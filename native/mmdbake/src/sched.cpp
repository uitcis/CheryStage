#include "sched.h"

#include "LinearMath/btThreads.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

// profiling counters (env MMDBAKE_PROF=1 prints them at the end through sched::GetStats)
static bool g_prof = false;
static long long g_calls = 0;
static double g_wall = 0;
static double g_wait = 0;
static int g_par = 0;
static long long g_chunks = 0;

// bullet3 只在 btThreads.cpp 内部定义这两个函数、没写进头文件，这里按外部链接声明后直接用。
void btPushThreadsAreRunning();
void btPopThreadsAreRunning();

namespace
{
	constexpr int kMaxThreads = 32;



	/// 一次 parallelFor / parallelSum 调用的作业描述。栈上分配，主线程要等所有
	/// 抓到它的线程都退出引用后才能析构（refs 见 Execute / WorkerLoop）。
	struct Job
	{
		const btIParallelForBody* forBody = nullptr;
		const btIParallelSumBody* sumBody = nullptr;
		int begin = 0;
		int end = 0;
		int grain = 1;
		int chunkCount = 0;
		std::atomic<int> next{0};
		std::atomic<int> done{0};
		std::vector<btScalar> partial;  // parallelSum 用，按块号存
		std::mutex doneMutex;
		std::condition_variable doneCv;
	};

	/// 同一线程内的嵌套调用（Bullet 内部偶尔会在任务里再发任务）一律串行，避免自锁。
	thread_local int t_depth = 0;

	void RunChunks(Job& job)
	{
		++t_depth;
		for (;;)
		{
			const int i = job.next.fetch_add(1, std::memory_order_relaxed);
			if (i >= job.chunkCount) break;
			const int b = job.begin + i * job.grain;
			const int e = std::min(b + job.grain, job.end);
			if (job.forBody)
				job.forBody->forLoop(b, e);
			else
				job.partial[i] = job.sumBody->sumLoop(b, e);
			if (job.done.fetch_add(1, std::memory_order_acq_rel) + 1 == job.chunkCount)
			{
				std::lock_guard<std::mutex> lock(job.doneMutex);
				job.doneCv.notify_all();
			}
		}
		--t_depth;
	}

	class ThreadPoolScheduler : public btITaskScheduler
	{
	public:
		explicit ThreadPoolScheduler(int threads)
			: btITaskScheduler("mmdbake-threadpool")
		{
			m_numThreads = std::max(1, std::min(kMaxThreads, threads));
			StartWorkers(m_numThreads - 1);
		}

		~ThreadPoolScheduler() override { StopWorkers(); }

		int getMaxNumThreads() const override { return kMaxThreads; }
		int getNumThreads() const override { return m_numThreads; }

		void setNumThreads(int numThreads) override
		{
			const int n = std::max(1, std::min(kMaxThreads, numThreads));
			if (n == m_numThreads) return;
			StopWorkers();
			m_numThreads = n;
			StartWorkers(n - 1);
		}

		void parallelFor(int iBegin, int iEnd, int grainSize, const btIParallelForBody& body) override
		{
			if (!ShouldParallelize(iBegin, iEnd, grainSize))
			{
				body.forLoop(iBegin, iEnd);
				return;
			}
			Job job;
			job.forBody = &body;
			Fill(&job, iBegin, iEnd, grainSize);
			if (g_prof) { ++g_par; g_chunks += job.chunkCount; }
			Execute(job);
		}

		btScalar parallelSum(int iBegin, int iEnd, int grainSize, const btIParallelSumBody& body) override
		{
			if (!ShouldParallelize(iBegin, iEnd, grainSize))
				return body.sumLoop(iBegin, iEnd);

			Job job;
			job.sumBody = &body;
			Fill(&job, iBegin, iEnd, grainSize);
			job.partial.assign(job.chunkCount, btScalar(0));
			Execute(job);

			// 按块号顺序累加：同一输入每次跑出的结果完全一致。
			btScalar sum = btScalar(0);
			for (int i = 0; i < job.chunkCount; ++i) sum += job.partial[i];
			return sum;
		}

	private:
		static void Fill(Job* job, int iBegin, int iEnd, int grainSize)
		{
			job->begin = iBegin;
			job->end = iEnd;
			job->grain = grainSize;
			job->chunkCount = (iEnd - iBegin + grainSize - 1) / grainSize;
		}

		bool ShouldParallelize(int iBegin, int iEnd, int grainSize) const
		{
			if (m_numThreads <= 1 || m_workers.empty()) return false;
			if (t_depth > 0) return false;
			return (iEnd - iBegin) > grainSize;
		}

		void Execute(Job& job)
		{
			using clk = std::chrono::steady_clock;
			const auto t0 = g_prof ? clk::now() : clk::time_point();
			btPushThreadsAreRunning();
			{
				std::lock_guard<std::mutex> lock(m_jobMutex);
				m_job = &job;
				++m_generation;
				m_jobCv.notify_all();
			}

			RunChunks(job);  // 主线程也干活

			{
				auto w0 = g_prof ? clk::now() : clk::time_point();
				// 先看一把原子计数，绝大多数时候不用进锁；真要等再走条件变量
				if (job.done.load(std::memory_order_acquire) < job.chunkCount)
				{
					std::unique_lock<std::mutex> lock(job.doneMutex);
					job.doneCv.wait(lock, [&] { return job.done.load(std::memory_order_acquire) >= job.chunkCount; });
				}
				if (g_prof) g_wait += std::chrono::duration<double>(clk::now() - w0).count();
			}

			// 关掉分发口，之后不会再有工作线程抓到这个 job。
			// m_busy 只在 m_jobMutex 保护下加，所以这一步之后它不会再增加。
			{
				std::lock_guard<std::mutex> lock(m_jobMutex);
				m_job = nullptr;
			}
			// 等抓到它的线程全部从 RunChunks 里退出来，才能让调用方析构 Job（否则读到的就是已释放的栈）。
			if (m_busy.load(std::memory_order_acquire) != 0)
			{
				auto w0 = g_prof ? clk::now() : clk::time_point();
				std::unique_lock<std::mutex> lock(m_busyMutex);
				m_busyCv.wait(lock, [&] { return m_busy.load(std::memory_order_acquire) == 0; });
				if (g_prof) g_wait += std::chrono::duration<double>(clk::now() - w0).count();
			}
			btPopThreadsAreRunning();
			if (g_prof)
			{
				g_wall += std::chrono::duration<double>(clk::now() - t0).count();
				++g_calls;
			}
		}

		void WorkerLoop()
		{
			std::uint64_t seen = 0;
			for (;;)
			{
				Job* job = nullptr;
				{
					std::unique_lock<std::mutex> lock(m_jobMutex);
					if (m_stop) return;
					m_jobCv.wait(lock, [&] { return m_stop || m_generation.load(std::memory_order_acquire) != seen; });
					if (m_stop) return;
					seen = m_generation.load(std::memory_order_acquire);
					job = m_job;
					if (job) m_busy.fetch_add(1, std::memory_order_acq_rel);  // 锁内加，主线程靠它判断能否析构
				}
				if (!job) continue;

				RunChunks(*job);
				// 到这里为止不再碰 job 的任何成员；出锁后再减计数并叫醒主线程。
				{
					std::lock_guard<std::mutex> lock(m_busyMutex);
					m_busy.fetch_sub(1, std::memory_order_acq_rel);
				}
				m_busyCv.notify_all();
			}
		}

		void StartWorkers(int count)
		{
			if (count <= 0) return;
			m_stop = false;
			m_workers.reserve(count);
			for (int i = 0; i < count; ++i)
				m_workers.emplace_back([this] { WorkerLoop(); });
		}

		void StopWorkers()
		{
			{
				std::lock_guard<std::mutex> lock(m_jobMutex);
				m_stop = true;
			}
			m_jobCv.notify_all();
			for (auto& t : m_workers)
				if (t.joinable()) t.join();
			m_workers.clear();
			m_stop = false;
		}

		int m_numThreads = 1;
		std::vector<std::thread> m_workers;
		std::mutex m_jobMutex;
		std::condition_variable m_jobCv;
		Job* m_job = nullptr;
		std::atomic<std::uint64_t> m_generation{0};
		bool m_stop = false;
		std::atomic<int> m_busy{0};          // 正在跑当前 job 的线程数
		std::mutex m_busyMutex;
		std::condition_variable m_busyCv;
	};
}

btITaskScheduler* mmdbake::CreateThreadPoolScheduler(int threads)
{
	if (threads <= 1) return nullptr;
	if (const char* p = std::getenv("MMDBAKE_PROF")) g_prof = (p[0] == '1');
	return new ThreadPoolScheduler(threads);
}

bool mmdbake::GetStats(long long* calls, double* wall, double* wait, int* parallelCalls, long long* chunks)
{
	if (calls) *calls = g_calls;
	if (wall) *wall = g_wall;
	if (wait) *wait = g_wait;
	if (parallelCalls) *parallelCalls = g_par;
	if (chunks) *chunks = g_chunks;
	return g_prof;
}

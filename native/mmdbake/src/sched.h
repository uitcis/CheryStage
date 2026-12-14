// mmdbake: 自带的任务调度器（替代 Bullet 的 Win32/pthread 版）
//
// 背景：bullet3 自带的 btCreateDefaultTaskScheduler() 在 Windows 上走
// btThreadSupportWin32，实测在 i5-13400F 上创建第 5 个工作线程时直接访问冲突，
// 且崩溃发生在工作线程里，主线程 __try/__except 拦不住。这里用标准库自己实现
// 一个等价的 btITaskScheduler，跨平台同一份代码，也不再依赖 Bullet 的线程池。
#pragma once

class btITaskScheduler;

namespace mmdbake
{
	// threads = 总线程数（含主线程），1 表示纯单线程（返回 nullptr，由调用方自行串行）。
	// 返回的调度器交给 btSetTaskScheduler() 持有，进程生命周期内不释放。
	btITaskScheduler* CreateThreadPoolScheduler(int threads);

	// 打点结果（仅 MMDBAKE_PROF=1 时有意义）：parallelFor 调用数、累计墙钟、其中等 worker 的时间
	bool GetStats(long long* calls, double* wall, double* wait, int* parallelCalls, long long* chunks = nullptr);
}

#include "stream_io.h"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <cerrno>
#include <chrono>
#include <csignal>
#include <thread>
#include <unistd.h>
#endif

namespace streamio
{
    static bool g_on = false;

#ifdef _WIN32
    static HANDLE g_parent = nullptr;

    static bool ParentGone()
    {
        return g_parent != nullptr && WaitForSingleObject(g_parent, 0) == WAIT_OBJECT_0;
    }
#else
    // POSIX 没有“取父进程句柄”这种对象，用 kill(pid, 0) 探活：
    // 返回 0 或 EPERM（进程在但无权发信号）都算活着，ESRCH 才算没了。
    static long g_parent_pid = 0;

    static bool ParentGone()
    {
        if (g_parent_pid <= 0) return false;
        if (kill(static_cast<pid_t>(g_parent_pid), 0) == 0) return false;
        return errno == ESRCH;
    }
#endif

    void Enable(unsigned long parentPid)
    {
#ifdef _WIN32
        g_parent = parentPid ? OpenProcess(SYNCHRONIZE, FALSE, (DWORD)parentPid) : nullptr;
        g_on = g_parent != nullptr;   // writer already gone (or unknown): plain reads, never wait
#else
        // 管道 EOF 本身已是兜底：Blender 退出后读端拿到 0，循环自然结束。
        g_parent_pid = static_cast<long>(parentPid);
        g_on = parentPid != 0;
#endif
    }

    std::size_t Read(void* dst, std::size_t size, std::size_t count, std::FILE* f)
    {
        if (!g_on) return std::fread(dst, size, count, f);
        const std::size_t want = size * count;
        std::size_t got = 0;
        char* p = static_cast<char*>(dst);
        while (got < want)
        {
            got += std::fread(p + got, 1, want - got, f);
            if (got == want || std::ferror(f)) break;
            std::clearerr(f);   // at the current end of file: wait for the writer
            if (ParentGone()) break;
#ifdef _WIN32
            Sleep(1);
#else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
#endif
        }
        return size ? got / size : 0;
    }
}

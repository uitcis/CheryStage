// mmdbake - bake MMD physics (Bullet, MMD-style) for a PMX model + VMD motion (or a pose
// sampled from Blender) and write the per-frame bone transforms to a .mbk file for the add-on.
//
// Usage: mmdbake <model.pmx> <motion.vmd | -> <out.mbk> [options]
//   --pose F.mbp     drive the model with poses sampled from Blender instead of the VMD
//                    (frames come from the file; --start/--end are ignored)
//   --stream PID     pose / collider files are still being written by process PID: wait for data
//   --dt S           seconds per frame (default 1/30); use 1/scene_fps for Blender input
//   --start N        first frame (default 0)
//   --end N          last frame (default: last key in the VMD)
//   --warmup N       frames used to blend from rest pose into the first pose (default 60)
//   --settle N       extra frames holding the first pose before recording (default 60)
//   --fps F          physics internal step rate, Hz (default 120)
//   --substeps N     max physics sub steps per frame (default 10)
//   --threads N      physics worker threads (default: 1 = bit-identical to 1.0.0; 4 is the fastest)
//   --fields F.mbf   Blender force fields (see fields.h), armature object space
//   --no-interp      bone-driven bodies jump to each frame's pose at once (MMD behaviour) instead of
//                    moving with the physics sub steps (see ticks.h)
//
// .mbk layout (little endian):
//   char[8] "MMDBAKE1"; u32 version(=1); u32 boneCount; u32 frameCount; i32 firstFrame
//   per bone: u32 nameLen; utf8 name; u8 physicsType (0 none, 1 dynamic, 2 dynamic+bone); i32 parentIndex;
//             f32[3] rest head position (Blender axes, MMD units)
//   per frame, per bone: f32[7] = skinning transform in Blender axes, MMD units
//                        (qw, qx, qy, qz, tx, ty, tz)

#include <Saba/Model/MMD/PMXModel.h>
#include <Saba/Model/MMD/PMXFile.h>
#include <Saba/Model/MMD/VMDFile.h>
#include <Saba/Model/MMD/VMDAnimation.h>
#include <Saba/Model/MMD/MMDPhysics.h>
#include <Saba/Base/Path.h>
#include <Saba/Base/UnicodeUtil.h>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <chrono>
#include <thread>
#include <unordered_map>
#if defined(_MSC_VER)
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#endif
#include <LinearMath/btThreads.h>
#include <btBulletCollisionCommon.h>
#include <btBulletDynamicsCommon.h>
#include <BulletCollision/CollisionDispatch/btCollisionDispatcherMt.h>
#include <BulletDynamics/Dynamics/btDiscreteDynamicsWorldMt.h>
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolverMt.h>
#include "stream_io.h"
#include "fields.h"
#include "ticks.h"
#include "sched.h"
#include "smooth.h"
#include "diag.h"

namespace saba { extern int g_mmdPhysicsThreads; }

// ---- profiling (env MMDBAKE_PROF=1): split one frame's physics into activation / step / sync ----
// ticks::Install already owns the *pre* tick callback, so only the post tick is used here: the gap
// between two post ticks is one sub step (the first one is measured from the start of Update()).
static bool g_prof = false;
static double g_subStep = 0;
static long long g_subStepCount = 0;
static std::chrono::steady_clock::time_point g_tickT;
static void ProfPostTick(btDynamicsWorld*, btScalar)
{
	auto n = std::chrono::steady_clock::now();
	g_subStep += std::chrono::duration<double>(n - g_tickT).count();
	g_tickT = n;
	++g_subStepCount;
}

// 线程调度器：不用 Bullet 自带的 btCreateDefaultTaskScheduler()。
// 它在 Windows 上走 btThreadSupportWin32，实测 i5-13400F 建到第 5 个工作线程时
// 直接访问冲突，而且崩在工作线程里、主线程拦不住。改用自带的 std::thread 池
// （src/sched.cpp），Windows / Linux 同一份代码。返回实际线程数（1 = 单线程）。
static int SetupTaskScheduler(int threads)
{
    if (threads <= 1) return 1;
    if (btITaskScheduler* ts = mmdbake::CreateThreadPoolScheduler(threads))
    {
        btSetTaskScheduler(ts);
        return ts->getNumThreads();
    }
    return 1;
}

static std::string ToUtf8(const wchar_t* w)
{
    std::string out;
    saba::TryToUtf8String(std::wstring(w), out);
    return out;
}

static void Usage()
{
    std::fprintf(stderr,
        "usage: mmdbake <model.pmx> <motion.vmd> <out.mbk> [--start N] [--end N]\n"
        "               [--warmup N] [--settle N] [--fps F] [--substeps N] [--threads N]\n"
        "               [--iterations N] [--smooth W] [--follow F] [--boost N] [--diag]\n"
        "               [--pose file.mbp] [--dt seconds] [--stream pid] [--fields file.mbf] [--no-interp]\n");
}

int RunScene(const std::string& specPath, int warmup, int settle, float fps, int substeps, float dt, const std::string& fieldsPath, bool interp, float smooth, int boost);

int wmain(int argc, wchar_t** argv)
{
    if (argc < 3) { Usage(); return 2; }
    const bool sceneMode = ToUtf8(argv[1]) == "--scene";
    if (!sceneMode && argc < 4) { Usage(); return 2; }

    std::string modelPath = ToUtf8(argv[1]);
    std::string vmdPath   = ToUtf8(argv[2]);
    std::string outPath   = sceneMode ? std::string() : ToUtf8(argv[3]);
    int startFrame = 0, endFrame = -1, warmup = 60, settle = 60, substeps = 10;
    // 默认 1 线程：与 1.0.0 逐位一致。多线程会改变 island 分批，结果不同（见 README）。
    int threads = 1;
    float fps = 120.0f;
    float dt = 1.0f / 30.0f;
    std::string posePath, fieldsPath;
    bool interp = true;
    float follow = 0.0f;
    int iterations = 0;
    float smooth = 0.0f;   // 烘焙后时域平滑（0 = 关），只作用于物理骨，见文件末尾
    bool noSleep = false;
    int boost = 20;        // 每个关节的额外求解迭代（0 = 只按全局次数）；见 README「解算精度」
    if (const char* p = std::getenv("MMDBAKE_PROF")) g_prof = (p[0] == '1');

    for (int i = sceneMode ? 3 : 4; i < argc; i++)
    {
        std::string a = ToUtf8(argv[i]);
        auto next = [&](void) -> std::string {
            if (i + 1 >= argc) { Usage(); std::exit(2); }
            return ToUtf8(argv[++i]);
        };
        if (a == "--start") startFrame = std::stoi(next());
        else if (a == "--end") endFrame = std::stoi(next());
        else if (a == "--warmup") warmup = std::max(1, std::stoi(next()));
        else if (a == "--settle") settle = std::max(0, std::stoi(next()));
        else if (a == "--fps") fps = std::stof(next());
        else if (a == "--substeps") substeps = std::max(1, std::stoi(next()));
        else if (a == "--threads") threads = std::max(1, std::stoi(next()));
        else if (a == "--pose") posePath = next();
        else if (a == "--dt") dt = std::stof(next());
        else if (a == "--stream") streamio::Enable(std::stoul(next()));
        else if (a == "--fields") fieldsPath = next();
        else if (a == "--no-interp") interp = false;
        else if (a == "--follow") follow = std::stof(next());
        else if (a == "--iterations") iterations = std::stoi(next());
        else if (a == "--smooth") smooth = std::min(1.0f, std::max(0.0f, std::stof(next())));
        else if (a == "--diag") diag::On() = true;
        else if (a == "--boost") boost = std::max(0, std::stoi(next()));
        else { std::fprintf(stderr, "unknown option: %s\n", a.c_str()); Usage(); return 2; }
    }
    ticks::SetOptions(follow, iterations);
    if (follow > 0 || iterations > 0) std::printf("follow %.2f, solver iterations %d\n", follow, iterations);

    // Enough sub steps for one frame at the physics rate (+1 for Bullet's leftover time). With fewer,
    // Bullet drops the rest of the frame time and the physics runs in slow motion (looks weightless).
    {
        int need = (int)std::ceil(fps * dt - 1e-3f) + 1;
        if (substeps < need)
        {
            std::printf("substeps: %d -> %d (%.0f Hz at %.4f s per frame)\n", substeps, need, fps, dt);
            substeps = need;
        }
    }

    if (sceneMode)
    {
        // Multithreaded Bullet world (must be set up before the models create their physics).
        if (threads > 1)
        {
            // 实测单个角色可并行的 island 数有限：4 线程最快，8 线程反而退化，超过就夹到 4
            threads = std::min(threads, std::min(4, (int)BT_MAX_THREAD_COUNT));
            saba::g_mmdPhysicsThreads = SetupTaskScheduler(threads);
        }
        std::printf("physics threads: %d\n", std::max(1, saba::g_mmdPhysicsThreads));
        int rc = RunScene(vmdPath /* = spec file */, warmup, settle, fps, substeps, dt, fieldsPath, interp, smooth, boost);
        // Rigid bodies were moved between worlds: skip teardown, all output is already on disk.
        std::fflush(stdout); std::fflush(stderr);
        std::_Exit(rc);
    }

    auto t0 = std::chrono::steady_clock::now();
    std::printf("STAGE load\n");
    std::fflush(stdout);

    // Raw PMX, for rigid body operation types per bone.
    saba::PMXFile pmx;
    if (!saba::ReadPMXFile(&pmx, modelPath.c_str()))
    {
        std::fprintf(stderr, "ERROR: failed to read PMX: %s\n", modelPath.c_str());
        return 1;
    }

    // Multithreaded Bullet world (must be set up before the model creates its physics).
    if (threads > 1)
    {
        threads = std::min(threads, std::min(4, (int)BT_MAX_THREAD_COUNT));
        saba::g_mmdPhysicsThreads = SetupTaskScheduler(threads);
    }
    std::printf("physics threads: %d\n", std::max(1, saba::g_mmdPhysicsThreads));
    std::fflush(stdout);

    auto model = std::make_shared<saba::PMXModel>();
    std::string dataDir = saba::PathUtil::GetDirectoryName(modelPath);
    if (!model->Load(modelPath, dataDir))
    {
        std::fprintf(stderr, "ERROR: failed to load PMX model: %s\n", modelPath.c_str());
        return 1;
    }
    model->GetMMDPhysics()->SetFPS(fps);
    model->GetMMDPhysics()->SetMaxSubStepCount(substeps);
    model->InitializeAnimation();

    // 解算精度：MMD 的 6DOF 关节是"弹簧 + 限位"，全局迭代次数对它们几乎无效（实测 20→40 次，
    // 角度超限只从 17.1° 降到 16.7°，耗时却 +72%）。按关节给的迭代次数才真正生效。
    {
        auto* world = model->GetMMDPhysics()->GetDynamicsWorld();
        if (boost > 0)
        {
            for (int i = 0; i < world->getNumConstraints(); i++)
                if (btTypedConstraint* c = world->getConstraint(i)) c->setOverrideNumSolverIterations(boost);
            std::printf("joint solver iterations: %d on %d constraints\n", boost, world->getNumConstraints());
        }
    }

    auto* nodeMan = model->GetNodeManager();
    const size_t boneCount = nodeMan->GetNodeCount();

    // saba node space = MMD space with Z flipped. Blender (mmd_tools) = (x, -z, y) of that.
    const glm::mat3 C(glm::vec3(1, 0, 0), glm::vec3(0, 0, 1), glm::vec3(0, -1, 0)); // columns
    const glm::mat3 Ct = glm::transpose(C);

    const bool poseMode = !posePath.empty();
    std::unique_ptr<saba::VMDAnimation> anim;

    // ---- pose input (sampled in Blender) ----
    FILE* pfp = nullptr;
    uint32_t pNb = 0, pNf = 0;
    std::vector<int> pMap;                 // pose bone -> model node (-1: unmatched)
    std::vector<float> pFrame, pFirst;     // current / first frame, pNb * 7
    float pScale = 0.08f;
    std::vector<size_t> order;             // nodes, parents first
    std::vector<glm::mat4> restGlobal(boneCount), restLocal(boneCount);
    if (poseMode)
    {
        std::wstring wp; saba::TryToWString(posePath, wp);
        pfp = _wfopen(wp.c_str(), L"rb");
        char magic[8];
        uint32_t ver = 0; int32_t first = 0;
        if (!pfp || streamio::Read(magic, 1, 8, pfp) != 8 || std::memcmp(magic, "MMDPOSE1", 8) != 0
            || streamio::Read(&ver, 4, 1, pfp) != 1 || streamio::Read(&pNb, 4, 1, pfp) != 1
            || streamio::Read(&pNf, 4, 1, pfp) != 1 || streamio::Read(&first, 4, 1, pfp) != 1 || ver != 1)
        {
            std::fprintf(stderr, "ERROR: bad pose file: %s\n", posePath.c_str());
            return 1;
        }
        std::unordered_map<std::string, size_t> byName;
        for (size_t i = 0; i < boneCount; i++) byName.emplace(nodeMan->GetMMDNode(i)->GetName(), i);
        pMap.assign(pNb, -1);
        std::vector<glm::vec3> heads(pNb);
        size_t matched = 0;
        for (uint32_t i = 0; i < pNb; i++)
        {
            uint32_t len = 0; streamio::Read(&len, 4, 1, pfp);
            std::string name(len, '\0'); streamio::Read(name.data(), 1, len, pfp);
            streamio::Read(&heads[i], 4, 3, pfp);
            auto it = byName.find(name);
            if (it != byName.end()) { pMap[i] = (int)it->second; matched++; }
        }
        // scale (Blender units per MMD unit) from rest heads, least squares
        glm::dvec3 mb(0), mm(0); size_t n = 0;
        std::vector<std::pair<glm::dvec3, glm::dvec3>> pairs;
        for (uint32_t i = 0; i < pNb; i++) if (pMap[i] >= 0)
        {
            glm::vec3 r = glm::vec3(glm::inverse(nodeMan->GetMMDNode(pMap[i])->GetInverseInitTransform())[3]);
            glm::dvec3 m(C * r), b(heads[i]);
            pairs.emplace_back(b, m); mb += b; mm += m; n++;
        }
        if (n) { mb /= (double)n; mm /= (double)n; }
        double num = 0, den = 0;
        for (auto& pr : pairs) { glm::dvec3 db = pr.first - mb, dm = pr.second - mm; num += glm::dot(db, dm); den += glm::dot(dm, dm); }
        if (den > 0 && num > 0) pScale = (float)(num / den);
        startFrame = first;
        endFrame = first + (int)pNf - 1;
        pFrame.resize(pNb * 7); pFirst.resize(pNb * 7);
        std::printf("pose input: %u bones (%zu matched), %u frames from %d, scale %.5f, dt %.5f\n",
            pNb, matched, pNf, first, pScale, dt);
        // parents-first order and rest transforms
        std::vector<int> depth(boneCount, 0);
        for (size_t i = 0; i < boneCount; i++)
            for (auto* p = nodeMan->GetMMDNode(i)->GetParent(); p; p = p->GetParent()) depth[i]++;
        order.resize(boneCount);
        for (size_t i = 0; i < boneCount; i++) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return depth[a] < depth[b]; });
        for (size_t i = 0; i < boneCount; i++)
        {
            auto* nd = nodeMan->GetMMDNode(i);
            restGlobal[i] = glm::inverse(nd->GetInverseInitTransform());
            restLocal[i] = glm::translate(glm::mat4(1), nd->GetInitialTranslate()) * glm::mat4_cast(nd->GetInitialRotate());
        }
    }
    else
    {
        saba::VMDFile vmd;
        if (!saba::ReadVMDFile(&vmd, vmdPath.c_str()))
        {
            std::fprintf(stderr, "ERROR: failed to read VMD: %s\n", vmdPath.c_str());
            return 1;
        }
        anim = std::make_unique<saba::VMDAnimation>();
        if (!anim->Create(model) || !anim->Add(vmd))
        {
            std::fprintf(stderr, "ERROR: failed to build animation from VMD\n");
            return 1;
        }
        if (endFrame < 0) endFrame = anim->GetMaxKeyTime();
        if (endFrame < startFrame) endFrame = startFrame;
    }
    const int frameCount = endFrame - startFrame + 1;

    std::vector<uint8_t> physType(boneCount, 0);
    for (const auto& rb : pmx.m_rigidbodies)
    {
        if (rb.m_boneIndex < 0 || (size_t)rb.m_boneIndex >= boneCount) continue;
        uint8_t t = 0;
        if (rb.m_op == saba::PMXRigidbody::Operation::Dynamic) t = 1;
        else if (rb.m_op == saba::PMXRigidbody::Operation::DynamicAndBoneMerge) t = 2;
        if (t == 1 || (t == 2 && physType[rb.m_boneIndex] == 0)) physType[rb.m_boneIndex] = t;
    }
    size_t physCount = std::count_if(physType.begin(), physType.end(), [](uint8_t t) { return t != 0; });

    std::printf("model bones: %zu, physics bones: %zu, rigid bodies: %zu, joints: %zu\n",
        boneCount, physCount, pmx.m_rigidbodies.size(), pmx.m_joints.size());
    std::printf("frames: %d..%d (%d)\n", startFrame, endFrame, frameCount);
    std::fflush(stdout);

    FILE* fp = nullptr;
    {
        std::wstring wout;
        saba::TryToWString(outPath, wout);
        fp = _wfopen(wout.c_str(), L"wb");
    }
    if (!fp)
    {
        std::fprintf(stderr, "ERROR: cannot open output: %s\n", outPath.c_str());
        return 1;
    }
    auto w32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, fp); };
    std::fwrite("MMDBAKE1", 1, 8, fp);
    w32(1);
    w32((uint32_t)boneCount);
    w32((uint32_t)frameCount);
    int32_t ff = startFrame; std::fwrite(&ff, 4, 1, fp);
    for (size_t i = 0; i < boneCount; i++)
    {
        auto* node = nodeMan->GetMMDNode(i);
        const std::string& name = node->GetName();
        w32((uint32_t)name.size());
        std::fwrite(name.data(), 1, name.size(), fp);
        std::fwrite(&physType[i], 1, 1, fp);
        int32_t parent = node->GetParent() ? (int32_t)node->GetParent()->GetIndex() : -1;
        std::fwrite(&parent, 4, 1, fp);
        // rest head position, Blender axes, MMD units
        glm::vec3 p = glm::vec3(glm::inverse(node->GetInverseInitTransform())[3]);
        float rest[3] = { p.x, -p.z, p.y };
        std::fwrite(rest, sizeof(float), 3, fp);
    }

    // Warm up: blend from the rest pose into the first pose, then hold it so cloth settles.
    // Per-phase timers (seconds)
    using clk = std::chrono::steady_clock;
    double tEval = 0, tMorph = 0, tNode = 0, tPhys = 0, tOut = 0;
    double tAct = 0, tStepIn = 0, tRef = 0, tLoc = 0, tGlob = 0;
    auto since = [](clk::time_point a) { return std::chrono::duration<double>(clk::now() - a).count(); };
    auto dur = [](clk::time_point a, clk::time_point b) { return std::chrono::duration<double>(b - a).count(); };
    double tLoad = since(t0);

    // Same work as PMXModel::UpdatePhysicsAnimation, split into its four parts (profiling only).
    auto updatePhysicsTimed = [&](float elapsed) {
        auto* ph = model->GetMMDPhysics();
        auto* rbs = model->GetPhysicsManager()->GetRigidBodys();
        auto a = clk::now();
        for (auto& rb : *rbs) rb->SetActivation(true);
        auto b = clk::now(); tAct += dur(a, b);
        g_tickT = b;
        ph->Update(elapsed);
        auto c = clk::now(); tStepIn += dur(b, c);
        for (auto& rb : *rbs) rb->ReflectGlobalTransform();
        auto d = clk::now(); tRef += dur(c, d);
        for (auto& rb : *rbs) rb->CalcLocalTransform();
        auto e = clk::now(); tLoc += dur(d, e);
        for (size_t i = 0; i < nodeMan->GetNodeCount(); i++)
        {
            auto* nd = nodeMan->GetMMDNode(i);
            if (nd->GetParent() == nullptr) nd->UpdateGlobalTransform();
        }
        tGlob += dur(e, clk::now());
    };

    // One animation + physics step (same as MMDModel::UpdateAllAnimation, but timed).
    // weight < 1 blends from the saved base pose (used for warm-up, like SyncPhysics).
    auto step = [&](float frame, float weight) {
        auto a = clk::now();
        model->BeginAnimation();
        anim->Evaluate(frame, weight);
        auto b = clk::now(); tEval += std::chrono::duration<double>(b - a).count();
        model->UpdateMorphAnimation();
        auto c = clk::now(); tMorph += std::chrono::duration<double>(c - b).count();
        model->UpdateNodeAnimation(false);
        auto d = clk::now(); tNode += std::chrono::duration<double>(d - c).count();
        ticks::BeginFrame(dt);
        if (g_prof) updatePhysicsTimed(dt); else model->UpdatePhysicsAnimation(dt);
        diag::Sample(model->GetMMDPhysics()->GetDynamicsWorld());
        auto e = clk::now(); tPhys += std::chrono::duration<double>(e - d).count();
        model->UpdateNodeAnimation(true);
        model->EndAnimation();
        tNode += since(e);
    };

    // Pose mode: set every node from a Blender pose (weight < 1 blends from the rest pose), then physics.
    std::vector<glm::mat4> G(boneCount);
    std::vector<char> hasPose(boneCount, 0);
    std::vector<glm::mat4> S_b(boneCount);
    auto stepPose = [&](const std::vector<float>& fr, float weight) {
        auto a = clk::now();
        std::fill(hasPose.begin(), hasPose.end(), 0);
        for (uint32_t i = 0; i < pNb; i++)
        {
            int ni = pMap[i];
            if (ni < 0) continue;
            const float* v = &fr[i * 7];
            glm::quat qb(v[0], v[1], v[2], v[3]);
            glm::mat3 Rs = Ct * glm::mat3_cast(qb) * C;
            glm::vec3 ts = Ct * glm::vec3(v[4], v[5], v[6]) / pScale;
            glm::quat qs = glm::quat_cast(Rs);
            if (weight < 1.0f) { qs = glm::slerp(glm::quat(1, 0, 0, 0), qs, weight); ts *= weight; }
            glm::mat4 S = glm::translate(glm::mat4(1), ts) * glm::mat4_cast(glm::normalize(qs));
            S_b[ni] = S; hasPose[ni] = 1;
        }
        for (size_t ni : order)
        {
            auto* nd = nodeMan->GetMMDNode(ni);
            auto* par = nd->GetParent();
            glm::mat4 pg = par ? G[par->GetIndex()] : glm::mat4(1);
            G[ni] = hasPose[ni] ? S_b[ni] * restGlobal[ni] : pg * restLocal[ni];
            nd->SetLocalTransform(par ? glm::inverse(pg) * G[ni] : G[ni]);
            nd->SetGlobalTransform(G[ni]);
        }
        auto d = clk::now(); tNode += std::chrono::duration<double>(d - a).count();
        ticks::BeginFrame(dt);
        if (g_prof) updatePhysicsTimed(dt); else model->UpdatePhysicsAnimation(dt);
        tPhys += since(d);
    };
    auto readPoseFrame = [&](std::vector<float>& dst) -> bool {
        return streamio::Read(dst.data(), sizeof(float), dst.size(), pfp) == dst.size();
    };

    ticks::Install(model->GetMMDPhysics()->GetDynamicsWorld(), interp);
    if (g_prof) model->GetMMDPhysics()->GetDynamicsWorld()->setInternalTickCallback(ProfPostTick, nullptr, false);

    // Force fields: VMD input has no Blender pose to measure the scale, MMD Tools imports at 0.08
    if (!fieldsPath.empty())
    {
        if (!fields::Load(fieldsPath, poseMode ? pScale : 0.08f)) { std::fprintf(stderr, "ERROR: bad force field file: %s\n", fieldsPath.c_str()); return 1; }
        std::printf("force fields: %u\n", fields::Count());
        std::fflush(stdout);
    }

    // Warm up: blend from the rest pose into the first pose, then hold it so cloth settles.
    const int warmTotal = warmup + settle;
    if (poseMode)
    {
        if (!readPoseFrame(pFirst)) { std::fprintf(stderr, "ERROR: pose file truncated\n"); return 1; }
        for (int i = 0; i < warmTotal; i++)
        {
            stepPose(pFirst, i < warmup ? float(1 + i) / float(warmup) : 1.0f);
            std::printf("WARMUP %d/%d\n", i + 1, warmTotal);
            std::fflush(stdout);
        }
    }
    else
    {
        model->SaveBaseAnimation();
        for (int i = 0; i < warmTotal; i++)
        {
            step((float)startFrame, i < warmup ? float(1 + i) / float(warmup) : 1.0f);
            std::printf("WARMUP %d/%d\n", i + 1, warmTotal);
            std::fflush(stdout);
        }
    }

    std::vector<float> buf(boneCount * 7);
    // 平滑开启时先把整段动画缓进内存（120 帧 × 600 骨 ≈ 2 MB，1000 帧 ≈ 17 MB），
    // 否则维持原来的逐帧直写，不动内存占用。
    std::vector<float> allFrames;
    if (smooth > 0.0f) allFrames.reserve((size_t)frameCount * boneCount * 7);
    int lastPct = -1;
    for (int f = 0; f < frameCount; f++)
    {
        if (!fields::SetFrame((unsigned)f)) { std::fprintf(stderr, "ERROR: force field file truncated\n"); return 1; }
        if (poseMode)
        {
            if (f == 0) pFrame = pFirst;
            else if (!readPoseFrame(pFrame)) { std::fprintf(stderr, "ERROR: pose file truncated at frame %d\n", f); return 1; }
            stepPose(pFrame, 1.0f);
        }
        else step((float)(startFrame + f), 1.0f);

        auto o0 = clk::now();
        for (size_t i = 0; i < boneCount; i++)
        {
            auto* node = nodeMan->GetMMDNode(i);
            glm::mat4 S = node->GetGlobalTransform() * node->GetInverseInitTransform();
            glm::mat3 R = C * glm::mat3(S) * Ct;
            glm::vec3 t = C * glm::vec3(S[3]);
            glm::quat q = glm::normalize(glm::quat_cast(R));
            float* o = &buf[i * 7];
            o[0] = q.w; o[1] = q.x; o[2] = q.y; o[3] = q.z;
            o[4] = t.x; o[5] = t.y; o[6] = t.z;
        }
        if (smooth > 0.0f) allFrames.insert(allFrames.end(), buf.begin(), buf.end());
        else std::fwrite(buf.data(), sizeof(float), buf.size(), fp);
        tOut += since(o0);

        int pct = (int)((f + 1) * 200LL / frameCount);
        if (pct != lastPct)
        {
            lastPct = pct;
            std::printf("PROGRESS %d/%d\n", f + 1, frameCount);
            std::fflush(stdout);
        }
    }
    if (smooth > 0.0f)
    {
        auto s0 = clk::now();
        size_t n = SmoothPhysicsFrames(allFrames, frameCount, boneCount, physType, smooth);
        std::fwrite(allFrames.data(), sizeof(float), allFrames.size(), fp);
        tOut += since(s0);
        std::printf("smooth: w=%.2f on %zu physics bones (%d frames)\n", smooth, n, frameCount);
    }
    std::fclose(fp);
    if (pfp) std::fclose(pfp);

    double sec = since(t0);
    std::printf("TIMING load=%.2f eval=%.2f morph=%.2f node=%.2f physics=%.2f output=%.2f\n",
        tLoad, tEval, tMorph, tNode, tPhys, tOut);
    if (g_prof)
    {
        long long calls = 0; double wall = 0, wait = 0; int par = 0; long long chunks = 0;
        if (mmdbake::GetStats(&calls, &wall, &wait, &par, &chunks))
            std::printf("SCHED parallelFor=%d chunks=%lld (avg %.1f) wall=%.3f wait=%.3f s (wait %.1f%% of physics)\n",
                par, chunks, par ? (double)chunks / par : 0.0, wall, wait, tPhys > 0 ? wait * 100.0 / tPhys : 0.0);
        // islands of the last step: how many solve tasks the world actually hands out
        {
            std::map<int, int> isl;
            for (auto& rb : *model->GetPhysicsManager()->GetRigidBodys())
                if (!rb->GetRigidBody()->isStaticOrKinematicObject())
                    ++isl[rb->GetRigidBody()->getIslandTag()];
            std::vector<std::pair<int, int>> v(isl.begin(), isl.end());
            std::sort(v.begin(), v.end(), [](auto& a, auto& b) { return a.second > b.second; });
            std::printf("ISLANDS ");
            for (size_t i = 0; i < v.size() && i < 8; i++) std::printf("%d ", v[i].second);
            std::printf("\n");
        }
        std::printf("PROF act=%.3f substeps=%.3f other_step=%.3f reflect=%.3f local=%.3f global=%.3f | substeps=%lld avg=%.3f ms\n",
            tAct, g_subStep, tStepIn - g_subStep, tRef, tLoc, tGlob,
            g_subStepCount, g_subStepCount ? g_subStep * 1000.0 / (double)g_subStepCount : 0.0);
    }
    std::printf("DONE %d frames in %.1f s -> %s\n", frameCount, sec, outPath.c_str());
    if (diag::On())
    {
        auto& fr = diag::Frames();
        std::vector<float> p, a, l, j;
        for (auto& f : fr) { p.push_back(f.pen); a.push_back(f.ang); l.push_back(f.lin); j.push_back(f.jit); }
        auto sp = diag::Summarize(p), sa = diag::Summarize(a), sl = diag::Summarize(l);
        auto sj = diag::Summarize(j);
        std::printf("ACCURACY frames=%zu\n", fr.size());
        std::printf("  penetration  mean=%.3f p99=%.3f max=%.3f mm\n", sp.mean, sp.p99, sp.max);
        std::printf("  joint angle  mean=%.3f p99=%.3f max=%.3f deg\n", sa.mean, sa.p99, sa.max);
        std::printf("  joint linear mean=%.3f p99=%.3f max=%.3f mm\n", sl.mean, sl.p99, sl.max);
        std::printf("  jitter(pre-smooth) mean=%.3f p99=%.3f max=%.3f deg\n", sj.mean, sj.p99, sj.max);
    }
    return 0;
}

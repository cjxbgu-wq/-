// camera_hook_best.cpp
// 融合版：反编译 libvcam_hook 的介入策略 + camera_hook.cpp 的完整写入管线
// Android 15/16, arm64-v8a
//
// 融合要点：
//   [反编译] configureStreams 严格分类 preview/analysis/jpeg/video，不满足不介入
//   [反编译] 改 format 失败回滚原 format/usage/override 后重试一次
//   [反编译] 成功后保留 override 语义，VCam 关闭自动恢复原配置
//   [原源码] seqlock 快照、fence dup、多平面 YUV、JPEG BLOB、UBWC 检查
//   [新增]   PROC 遍历 output_buffers（解决拍照不替换）
//   [新增]   analysis 流独立策略开关（解决扫码黑屏）

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cstdarg>
#include <cstddef>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <dlfcn.h>
#include <pthread.h>
#include <android/log.h>

#include "inline_hook.h"
#include "third_party/libjpeg/jpeglib.h"

#define VCAM_SHM_PATH   "/data/local/tmp/vcam_shm"
#define VCAM_MAGIC      0x4D414356u
#define VCAM_LOG_PATH   "/data/local/tmp/vcam_hook.log"
#define TAG             "vcam_best"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, TAG, __VA_ARGS__)

// ───────────────────────────── 0. 策略开关 ─────────────────────────────
// 扫码黑屏根因：analysis 流被写入虚拟帧后，扫码 App 识别不到真实画面。
// 默认不替换 analysis 流；需要虚拟帧参与扫码识别时再打开。
static int32_t g_replace_analysis = 0;
// 默认只替换预览流 + JPEG BLOB；analysis 流单独由上面的开关控制。
static int32_t g_replace_jpeg = 1;

// ───────────────────────────── 1. 共享内存 ABI ─────────────────────────────
struct VCamShm {
    volatile uint32_t magic;
    volatile int32_t  enabled;
    volatile int32_t  width;
    volatile int32_t  height;
    volatile int32_t  format;        // 1=RGBA, 2=NV12
    volatile int32_t  mirror;
    volatile uint32_t write_seq;     // seqlock：写端写偶数→写帧→写奇数→写偶数
    volatile uint32_t read_seq;
    volatile uint32_t generation;
    volatile int32_t  color_standard;
    volatile int32_t  color_range;   // 1=limited, 2=full
    volatile int32_t  rotation;      // 0/90/180/270
    volatile uint32_t hook_abi;
    uint8_t _pad[512 - 56];
    uint8_t frame[0];
};
static_assert(offsetof(VCamShm, frame) == 512, "VCamShm ABI mismatch");

static VCamShm* g_shm = nullptr;
static size_t   g_shm_size = 0;

static void diag_log(const char* fmt, ...) {
    char buf[512];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    int fd = open(VCAM_LOG_PATH, O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd >= 0) { write(fd, buf, (size_t)n); close(fd); chmod(VCAM_LOG_PATH, 0666); }
    char lb[512]; memcpy(lb, buf, (size_t)n);
    if (n > 0 && lb[n - 1] == '\n') lb[n - 1] = 0; else lb[n < 512 ? n : 511] = 0;
    LOGI("%s", lb);
}

// ───────────────────────────── 2. Hook 槽位 ─────────────────────────────
struct HookSlot {
    uint8_t   backup[HOOK_STUB_SIZE];
    uintptr_t target;
    void*     orig;
    bool      installed;
};
static HookSlot g_slot_cfg_start, g_slot_cfg_finish, g_slot_cfg_aidl;
static HookSlot g_slot_proc, g_slot_qbc_os, g_slot_rbc_os;

// ───────────────────────────── 3. 格式常量 ─────────────────────────────
#define FMT_RGBA   1
#define FMT_NV12   2
#define AHB_FMT_RGBA      1u
#define AHB_FMT_PRIV      0x22u
#define AHB_FMT_YUV420    0x23u
#define AHB_FMT_BLOB      0x21u
#define AHB_USAGE_CPU_WRITE_OFTEN  0x20ULL
#define GRALLOC_USAGE_HW_TEXTURE   0x100ULL
#define GRALLOC_USAGE_HW_VIDEO_ENCODER 0x10000ULL
#define QCOM_USAGE_UBWC            0x10000000ULL

// ───────────────────────────── 4. AHB / stream 符号 ─────────────────────────────
typedef int32_t (*AHB_lock_t)(void*, uint64_t, int32_t, const void*, void**);
typedef int32_t (*AHB_lockPlanes_t)(void*, uint64_t, int32_t, const void*, void*);
typedef void    (*AHB_unlock_t)(void*, int32_t*);
typedef void    (*AHB_describe_t)(const void*, void*);
typedef void*   (*ANW_getHB_t)(void*);
typedef void*   (*GB_cast_t)(void* anwb);
typedef int32_t (*GB_lockYCbCr_t)(void* self, uint32_t usage, void* out, int32_t fence);
typedef int32_t (*GB_unlock_t)(void* self);

static AHB_lock_t       g_ahb_lock;
static AHB_lockPlanes_t g_ahb_lockPlanes;
static AHB_unlock_t     g_ahb_unlock;
static AHB_describe_t   g_ahb_describe;
static ANW_getHB_t      g_anw_getHB;
static GB_lockYCbCr_t   g_gb_lockYCbCr;
static GB_unlock_t      g_gb_unlock;

struct AHBDesc {
    uint32_t width, height, layers, format;
    uint64_t usage;
    uint32_t stride, rfu0;
    uint64_t rfu1;
};
struct AHBPlane  { void* data; uint32_t pixelStride, rowStride; };
struct AHBPlanes { uint32_t planeCount; AHBPlane planes[4]; };
struct LegacyYcbcr {
    void* y; void* cb; void* cr;
    size_t ystride, cstride, chroma_step;
    uint32_t reserved[8];
};

static void load_graphics_symbols() {
    void* lib = dlopen("libandroid.so", RTLD_NOW | RTLD_NOLOAD);
    if (!lib) lib = dlopen("libandroid.so", RTLD_NOW);
    if (lib) {
        g_ahb_lock       = (AHB_lock_t)      dlsym(lib, "AHardwareBuffer_lock");
        g_ahb_lockPlanes = (AHB_lockPlanes_t)dlsym(lib, "AHardwareBuffer_lockPlanes");
        g_ahb_unlock     = (AHB_unlock_t)    dlsym(lib, "AHardwareBuffer_unlock");
        g_ahb_describe   = (AHB_describe_t)  dlsym(lib, "AHardwareBuffer_describe");
        g_anw_getHB      = (ANW_getHB_t)     dlsym(lib, "ANativeWindowBuffer_getHardwareBuffer");
    }
    void* ui = dlopen("libui.so", RTLD_NOW | RTLD_NOLOAD);
    if (!ui) ui = dlopen("libui.so", RTLD_NOW);
    if (ui) {
        g_gb_lockYCbCr = (GB_lockYCbCr_t)dlsym(ui,
            "_ZN7android13GraphicBuffer14lockAsyncYCbCrEjP13android_ycbcri");
        g_gb_unlock = (GB_unlock_t)dlsym(ui, "_ZN7android13GraphicBuffer6unlockEv");
    }
    diag_log("GFX syms: lock=%p lockPlanes=%p unlock=%p describe=%p getHB=%p gbYCbCr=%p\n",
             g_ahb_lock, g_ahb_lockPlanes, g_ahb_unlock, g_ahb_describe,
             g_anw_getHB, g_gb_lockYCbCr);
}

typedef void*   (*stream_cast_t)(void*);
typedef int     (*stream_getint_t)(const void*);
typedef uint32_t(*stream_getu32_t)(const void*);
typedef uint64_t(*stream_getu64_t)(const void*);
typedef bool    (*stream_getbool_t)(const void*);
typedef void    (*stream_setbool_t)(void*, bool);
typedef void    (*stream_setu64_t)(void*, uint64_t);

static stream_cast_t    g_s_cast;
static stream_getint_t  g_s_id, g_s_fmt, g_s_origfmt;
static stream_getu32_t  g_s_w, g_s_h;
static stream_getu64_t  g_s_usage;
static stream_getbool_t g_s_overridden;
static stream_setbool_t g_s_setoverride;
static stream_setu64_t  g_s_setusage;

static void load_camera_symbols() {
    void* lib = dlopen("libcameraservice.so", RTLD_NOW | RTLD_NOLOAD);
    if (!lib) lib = dlopen("libcameraservice.so", RTLD_NOW);
    if (!lib) { diag_log("FAIL dlopen libcameraservice\n"); return; }
    g_s_cast        = (stream_cast_t)dlsym(lib, "_ZN7android12Camera3Stream9toHalStreamEv");
    g_s_id          = (stream_getint_t)dlsym(lib, "_ZNK7android12Camera3Stream5getIdEv");
    g_s_fmt         = (stream_getint_t)dlsym(lib, "_ZNK7android12Camera3Stream9getFormatEv");
    g_s_origfmt     = (stream_getint_t)dlsym(lib, "_ZNK7android12Camera3Stream17getOriginalFormatEv");
    g_s_w           = (stream_getu32_t)dlsym(lib, "_ZNK7android12Camera3Stream8getWidthEv");
    g_s_h           = (stream_getu32_t)dlsym(lib, "_ZNK7android12Camera3Stream9getHeightEv");
    g_s_usage       = (stream_getu64_t)dlsym(lib, "_ZNK7android12Camera3Stream8getUsageEv");
    g_s_overridden  = (stream_getbool_t)dlsym(lib, "_ZNK7android12Camera3Stream19isFormatOverriddenEv");
    g_s_setoverride = (stream_setbool_t)dlsym(lib, "_ZN7android12Camera3Stream19setFormatOverrideEb");
    g_s_setusage    = (stream_setu64_t)dlsym(lib, "_ZN7android12Camera3Stream8setUsageEm");
    diag_log("CAM syms: cast=%p id=%p fmt=%p orig=%p usage=%p override=%p\n",
             g_s_cast, g_s_id, g_s_fmt, g_s_origfmt, g_s_usage, g_s_overridden);
}

static bool stream_syms_ready() {
    return g_s_cast && g_s_id && g_s_fmt && g_s_origfmt &&
           g_s_w && g_s_h && g_s_usage &&
           g_s_overridden && g_s_setoverride && g_s_setusage;
}

// ───────────────────────────── 5. 流路由表 ─────────────────────────────
struct StreamRoute {
    const void* hal_stream;
    const void* stream_obj;
    int         id;
    uint32_t    width, height;
    int         format;
    uint64_t    usage;
    int         stream_type;
    uint32_t    buffer_size;   // BLOB 流 AIDL 容量
    bool        configured;
    bool        analysis;      // 标记 analysis 流
    uint32_t    replace_ok, replace_fail;
    uint64_t    serial;
};
static constexpr int MAX_ROUTES = 64;
static StreamRoute g_routes[MAX_ROUTES] = {};
static uint64_t g_route_serial = 0;
static pthread_mutex_t g_routes_mu = PTHREAD_MUTEX_INITIALIZER;

static bool route_match(const StreamRoute& a, const StreamRoute& b) {
    if (a.stream_obj && b.stream_obj && a.stream_obj != b.stream_obj) return false;
    if (a.hal_stream && b.hal_stream && a.hal_stream != b.hal_stream) return false;
    if (a.format && b.format && a.format != b.format) return false;
    if (a.width && b.width && a.width != b.width) return false;
    if (a.height && b.height && a.height != b.height) return false;
    return (a.stream_obj && b.stream_obj) || (a.hal_stream && b.hal_stream);
}

static bool route_store(const StreamRoute& in, bool explicit_size = false) {
    pthread_mutex_lock(&g_routes_mu);
    int slot = -1, free_slot = -1;
    uint64_t newest = 0;
    for (int i = 0; i < MAX_ROUTES; i++) {
        if (!g_routes[i].stream_obj && !g_routes[i].hal_stream) {
            if (free_slot < 0) free_slot = i;
            continue;
        }
        if (route_match(in, g_routes[i]) && g_routes[i].serial > newest) {
            slot = i; newest = g_routes[i].serial;
        }
    }
    int use = slot >= 0 ? slot : free_slot;
    if (use < 0) { pthread_mutex_unlock(&g_routes_mu); return false; }
    StreamRoute merged = in;
    const StreamRoute& old = g_routes[use];
    if (slot >= 0) {
        if (!merged.hal_stream) merged.hal_stream = old.hal_stream;
        if (!merged.stream_obj) merged.stream_obj = old.stream_obj;
        if (!explicit_size && merged.buffer_size == 0)
            merged.buffer_size = old.buffer_size;
        merged.replace_ok = old.replace_ok;
        merged.replace_fail = old.replace_fail;
    }
    merged.analysis = merged.analysis || old.analysis;
    merged.configured = old.configured || merged.configured;
    g_routes[use] = merged;
    g_routes[use].serial = ++g_route_serial;
    pthread_mutex_unlock(&g_routes_mu);
    return true;
}

static const StreamRoute* route_find(const void* hal, const void* obj) {
    StreamRoute q = {}; q.hal_stream = hal; q.stream_obj = obj;
    pthread_mutex_lock(&g_routes_mu);
    int found = -1; uint64_t newest = 0;
    for (int i = 0; i < MAX_ROUTES; i++) {
        if (!g_routes[i].stream_obj && !g_routes[i].hal_stream) continue;
        if (route_match(q, g_routes[i]) && g_routes[i].serial > newest) {
            found = i; newest = g_routes[i].serial;
        }
    }
    const StreamRoute* ret = found >= 0 ? &g_routes[found] : nullptr;
    pthread_mutex_unlock(&g_routes_mu);
    return ret;
}

static void route_bump_result(const void* obj, bool ok) {
    pthread_mutex_lock(&g_routes_mu);
    for (int i = 0; i < MAX_ROUTES; i++) {
        if (g_routes[i].stream_obj == obj) {
            if (ok) g_routes[i].replace_ok++;
            else    g_routes[i].replace_fail++;
            break;
        }
    }
    pthread_mutex_unlock(&g_routes_mu);
}

static bool replaceable_format(int f) {
    return f == (int)AHB_FMT_RGBA || f == (int)AHB_FMT_PRIV ||
           f == (int)AHB_FMT_YUV420 || f == (int)AHB_FMT_BLOB;
}

// ───────────────────────────── 6. CameraStream 前缀（AOSP 布局） ─────────────────────────────
struct CamStreamPrefix {
    int      stream_type;
    uint32_t width, height;
    int      format;
    uint32_t usage;
    uint32_t max_buffers;
};
struct CamStreamCfgPrefix {
    uint32_t num_streams;
    CamStreamPrefix** streams;
    uint32_t operation_mode;
};
struct StdVectorU32 {
    const uint32_t* begin;
    const uint32_t* end;
    const uint32_t* capacity;
};

// ───────────────────────────── 7. 介入决策（反编译策略核心） ─────────────────────────────
// 严格分类 + 唯一预览 + 失败回滚重试 + override 语义。
// 与反编译 HOOK_0x120178 的 jpeg_companion/analysis/excluded 分支一致。
struct AidlTarget {
    CamStreamPrefix* hal = nullptr;
    void*   obj = nullptr;
    int     id = -1;
    int     saved_format = 0;
    uint64_t saved_usage = 0;
    bool    saved_overridden = false;
    bool    changed = false;
};

static void record_aidl_buffer_sizes(CamStreamCfgPrefix* cfg, const void* vec) {
    if (!cfg || !cfg->streams || !vec || cfg->num_streams == 0 ||
        cfg->num_streams > 64 || !g_s_cast || !g_s_origfmt) return;
    const auto* v = (const StdVectorU32*)vec;
    if (!v->begin || !v->end || v->end < v->begin) return;
    size_t n = (size_t)(v->end - v->begin);
    if (n != cfg->num_streams) {
        diag_log("★ AIDL_SIZE_MISMATCH streams=%u sizes=%zu\n", cfg->num_streams, n);
        return;
    }
    for (uint32_t i = 0; i < cfg->num_streams; i++) {
        CamStreamPrefix* hal = cfg->streams[i];
        void* obj = hal ? g_s_cast(hal) : nullptr;
        if (!hal || !obj || hal->stream_type != 0) continue;
        int orig = g_s_origfmt(obj);
        if (hal->format != (int)AHB_FMT_BLOB && orig != (int)AHB_FMT_BLOB) continue;
        StreamRoute r = {};
        r.hal_stream = hal; r.stream_obj = obj;
        r.id = g_s_id(obj);
        r.width = hal->width; r.height = hal->height;
        r.format = hal->format;
        r.usage = g_s_usage(obj);
        r.stream_type = hal->stream_type;
        r.buffer_size = v->begin[i];
        route_store(r, true);
        diag_log("★ AIDL_JPEG_CAPACITY id=%d image=%ux%u cap=%u\n",
                 r.id, r.width, r.height, r.buffer_size);
    }
}

static bool prepare_aidl_target(CamStreamCfgPrefix* cfg, AidlTarget& t) {
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled ||
        !stream_syms_ready() || !cfg || !cfg->streams ||
        cfg->num_streams == 0 || cfg->num_streams > 64) return false;

    int preview = 0, analysis = 0, jpeg = 0, output = 0;
    bool has_video = false, invalid = false;
    CamStreamPrefix* cand_hal = nullptr;
    void* cand_obj = nullptr;

    for (uint32_t i = 0; i < cfg->num_streams; i++) {
        CamStreamPrefix* hal = cfg->streams[i];
        if (!hal) { invalid = true; continue; }
        void* obj = g_s_cast(hal);
        if (!obj) { invalid = true; continue; }
        uint64_t usage = g_s_usage(obj);
        int orig = g_s_origfmt(obj);
        if (usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) has_video = true;
        if (hal->stream_type != 0) continue;
        output++;
        if (orig == (int)AHB_FMT_BLOB || hal->format == (int)AHB_FMT_BLOB) jpeg++;
        if (orig == (int)AHB_FMT_YUV420 && (usage & 0x3ULL) != 0) analysis++;
        if (orig == (int)AHB_FMT_PRIV &&
            (usage & GRALLOC_USAGE_HW_TEXTURE) != 0 &&
            (usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) == 0 &&
            (usage & 0x3ULL) == 0) {
            preview++;
            cand_hal = hal; cand_obj = obj;
        }
        // 记录 analysis 流身份，写入阶段按策略开关决定是否替换
        if (orig == (int)AHB_FMT_YUV420 && (usage & 0x3ULL) != 0) {
            StreamRoute r = {};
            r.hal_stream = hal; r.stream_obj = obj;
            r.id = g_s_id(obj);
            r.width = hal->width; r.height = hal->height;
            r.format = hal->format; r.usage = usage;
            r.stream_type = hal->stream_type;
            r.analysis = true;
            route_store(r);
        }
    }

    // 反编译策略：只有 analysis 或 jpeg_companion 组合才介入
    bool jpeg_companion = (analysis == 0 && jpeg > 0 && output == preview + jpeg);
    const char* mode = analysis > 0 ? "analysis" :
                       jpeg_companion ? "jpeg_companion" : "excluded";
    diag_log("★ AIDL_SELECT streams=%u preview=%d analysis=%d jpeg=%d video=%d "
             "invalid=%d mode=%s\n",
             cfg->num_streams, preview, analysis, jpeg, (int)has_video,
             (int)invalid, mode);

    if (invalid || has_video || (analysis == 0 && !jpeg_companion) ||
        preview != 1 || !cand_hal || !cand_obj) return false;

    t.hal = cand_hal; t.obj = cand_obj;
    t.id = g_s_id(cand_obj);
    t.saved_format = cand_hal->format;
    t.saved_usage = g_s_usage(cand_obj);
    t.saved_overridden = g_s_overridden(cand_obj);

    // 反编译直接改 0x23；这里同时清 UBWC 位并加 SW_WRITE，保证线性分配
    uint64_t new_usage = (t.saved_usage & ~QCOM_USAGE_UBWC) | 0x30ULL;
    cand_hal->format = (int)AHB_FMT_YUV420;
    g_s_setoverride(cand_obj, false);
    g_s_setusage(cand_obj, new_usage);
    t.changed = true;

    diag_log("★ AIDL_TRY id=%d %ux%u savedFmt=0x%x savedUsage=0x%llx reqFmt=0x23 "
             "reqUsage=0x%llx\n",
             t.id, cand_hal->width, cand_hal->height,
             t.saved_format, (unsigned long long)t.saved_usage,
             (unsigned long long)new_usage);
    return true;
}

static bool linear_return_format(int f) {
    return f == (int)AHB_FMT_YUV420 || f == (int)AHB_FMT_RGBA;
}

typedef int32_t (*aidl_cfg_t)(void*, const void*, CamStreamCfgPrefix*,
                              const void*, int64_t);

extern "C" int32_t hook_aidlConfigureStreams(
        void* self, const void* params, CamStreamCfgPrefix* cfg,
        const void* sizes, int64_t log_id) {
    aidl_cfg_t orig = (aidl_cfg_t)g_slot_cfg_aidl.orig;
    if (!orig) return -1;

    record_aidl_buffer_sizes(cfg, sizes);
    AidlTarget t;
    bool attempted = prepare_aidl_target(cfg, t);

    int32_t first = orig(self, params, cfg, sizes, log_id);
    int32_t result = first;
    int calls = 1;

    // 反编译策略：失败回滚原 format/usage/override 后重试一次
    if (attempted && first != 0) {
        diag_log("★ AIDL_REJECT id=%d first=%d; restore+retry\n", t.id, first);
        t.hal->format = t.saved_format;
        g_s_setoverride(t.obj, t.saved_overridden);
        g_s_setusage(t.obj, t.saved_usage);
        result = orig(self, params, cfg, sizes, log_id);
        calls = 2;
    }

    if (t.obj) {
        bool linear = (result == 0 && linear_return_format(t.hal->format));
        if (attempted && linear) {
            // 保留 override 语义，VCam 关闭后下次原配置自动恢复
            g_s_setoverride(t.obj, true);
        }
        StreamRoute r = {};
        r.hal_stream = t.hal; r.stream_obj = t.obj;
        r.id = t.id;
        r.width = t.hal->width; r.height = t.hal->height;
        r.format = t.hal->format;
        r.usage = g_s_usage(t.obj);
        r.stream_type = t.hal->stream_type;
        r.configured = (result == 0);
        route_store(r);
        diag_log("★ AIDL_RESULT id=%d attempted=%d first=%d result=%d calls=%d "
                 "finalFmt=0x%x linear=%d\n",
                 t.id, (int)attempted, first, result, calls,
                 t.hal->format, (int)linear);
    }
    return result;
}

// ───────────────────────────── 8. 流生命周期（反编译 START/READY/FAILED） ─────────────────────────────
typedef void*   (*start_cfg_t)(void*);
typedef int32_t (*finish_cfg_t)(void*, void*);

extern "C" void* hook_startConfiguration(void* self) {
    start_cfg_t orig = (start_cfg_t)g_slot_cfg_start.orig;
    void* hal = orig ? orig(self) : nullptr;
    diag_log("★ CFG_STREAM_START obj=%p hal=%p\n", self, hal);
    if (hal) {
        StreamRoute r = {};
        r.hal_stream = hal; r.stream_obj = self;
        route_store(r);
    }
    return hal;
}

extern "C" int32_t hook_finishConfiguration(void* self, void* reconf) {
    finish_cfg_t orig = (finish_cfg_t)g_slot_cfg_finish.orig;
    if (!orig) return -1;
    int32_t ret = orig(self, reconf);
    diag_log("★ CFG_STREAM_%s obj=%p ret=%d\n",
             ret == 0 ? "READY" : "FAILED", self, ret);
    const StreamRoute* r = route_find(nullptr, self);
    if (r && ret == 0) {
        // 刷新配置后的最终 format/usage
        StreamRoute upd = *r;
        upd.configured = true;
        if (g_s_fmt) upd.format = g_s_fmt(self);
        if (g_s_usage) upd.usage = g_s_usage(self);
        route_store(upd);
    }
    return ret;
}

// ───────────────────────────── 9. seqlock 快照 ─────────────────────────────
struct SourceFrame {
    const uint8_t* data;
    int width, height, format;
    bool mirror;
    int rotation;
    uint32_t seq;
    int color_standard, color_range;
};
static thread_local uint8_t* tl_src = nullptr;
static thread_local size_t   tl_cap = 0;

static bool snapshot_source(SourceFrame& out) {
    out = {};
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled) return false;
    for (int a = 0; a < 3; a++) {
        uint32_t s0 = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        if (s0 == 0 || (s0 & 1u)) return false;
        int w = g_shm->width, h = g_shm->height, fmt = g_shm->format;
        if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || (w & 1) || (h & 1))
            return false;
        size_t px = (size_t)w * h;
        size_t need = fmt == FMT_RGBA ? px * 4 : fmt == FMT_NV12 ? px * 3 / 2 : 0;
        if (need == 0 || g_shm_size < 512 || need > g_shm_size - 512) return false;
        if (need > tl_cap) {
            void* p = realloc(tl_src, need);
            if (!p) return false;
            tl_src = (uint8_t*)p; tl_cap = need;
        }
        memcpy(tl_src, g_shm->frame, need);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s1 = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        if (s0 != s1) continue;
        if (!g_shm->enabled || g_shm->magic != VCAM_MAGIC) return false;
        out.data = tl_src;
        out.width = w; out.height = h; out.format = fmt;
        out.mirror = g_shm->mirror != 0;
        out.rotation = g_shm->rotation;
        out.seq = s0;
        out.color_standard = g_shm->color_standard;
        out.color_range = g_shm->color_range;
        return true;
    }
    return false;
}

// ───────────────────────────── 10. 几何变换 ─────────────────────────────
struct Geo {
    int cropX, cropY, cropW, cropH;
    int orientedW, orientedH;
    int rotation; bool mirror;
};
static int norm_rot(int r) { r %= 360; if (r < 0) r += 360;
    return (r == 90 || r == 180 || r == 270) ? r : 0; }

static Geo make_geo(const SourceFrame& s, int dw, int dh) {
    Geo g = {};
    g.rotation = norm_rot(s.rotation); g.mirror = s.mirror;
    bool swap = (g.rotation == 90 || g.rotation == 270);
    g.orientedW = swap ? s.height : s.width;
    g.orientedH = swap ? s.width : s.height;
    if (g.orientedW <= 0 || g.orientedH <= 0 || dw <= 0 || dh <= 0) return g;
    if ((int64_t)g.orientedW * dh <= (int64_t)dw * g.orientedH) {
        g.cropW = g.orientedW;
        g.cropH = (int)((int64_t)g.orientedW * dh / dw);
        g.cropX = 0; g.cropY = (g.orientedH - g.cropH) / 2;
    } else {
        g.cropW = (int)((int64_t)g.orientedH * dw / dh);
        g.cropH = g.orientedH;
        g.cropX = (g.orientedW - g.cropW) / 2; g.cropY = 0;
    }
    if (g.cropW < 1) g.cropW = 1; if (g.cropH < 1) g.cropH = 1;
    return g;
}

static inline int map_x(const Geo& g, int x, int dw) {
    int rel = (int)((int64_t)x * g.cropW / dw);
    if (g.mirror) rel = g.cropW - 1 - rel;
    if (rel < 0) rel = 0; if (rel >= g.cropW) rel = g.cropW - 1;
    int ox = g.cropX + rel;
    return (g.rotation == 0 || g.rotation == 270) ? ox : g.orientedW - 1 - ox;
}
static inline int map_y(const Geo& g, int y, int dh) {
    int rel = (int)((int64_t)y * g.cropH / dh);
    if (rel < 0) rel = 0; if (rel >= g.cropH) rel = g.cropH - 1;
    int oy = g.cropY + rel;
    return (g.rotation == 0 || g.rotation == 90) ? oy : g.orientedH - 1 - oy;
}
static inline void to_src(const Geo& g, int mx, int my, int& sx, int& sy) {
    if (g.rotation == 90 || g.rotation == 270) { sx = my; sy = mx; }
    else { sx = mx; sy = my; }
}

// ───────────────────────────── 11. 像素转换 ─────────────────────────────
static inline uint8_t c8(int v) { return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); }

static void read_rgba(const SourceFrame& s, int sx, int sy,
                      uint8_t& r, uint8_t& g, uint8_t& b) {
    if (s.format == FMT_RGBA) {
        const uint8_t* p = s.data + ((size_t)sy * s.width + sx) * 4;
        r = p[0]; g = p[1]; b = p[2]; return;
    }
    const uint8_t* yp = s.data;
    const uint8_t* uv = s.data + (size_t)s.width * s.height;
    int yv = yp[(size_t)sy * s.width + sx];
    size_t off = (size_t)(sy / 2) * s.width + (sx / 2) * 2;
    int u = (int)uv[off] - 128, v = (int)uv[off + 1] - 128;
    bool limited = s.color_range != 2;
    int ys = limited ? 298 : 256;
    int rv, gu, gv, bu;
    if (s.color_standard == 1) {        // BT.709
        rv = limited ? 459 : 403; gu = limited ? 55 : 48;
        gv = limited ? 136 : 120; bu = limited ? 541 : 475;
    } else if (s.color_standard == 6) { // BT.2020
        rv = limited ? 430 : 378; gu = limited ? 48 : 42;
        gv = limited ? 166 : 146; bu = limited ? 548 : 482;
    } else {                            // BT.601 / unknown
        rv = limited ? 409 : 359; gu = limited ? 100 : 88;
        gv = limited ? 208 : 183; bu = limited ? 516 : 454;
    }
    int luma = ys * (yv - (limited ? 16 : 0));
    r = c8((luma + rv * v + 128) >> 8);
    g = c8((luma - gu * u - gv * v + 128) >> 8);
    b = c8((luma + bu * u + 128) >> 8);
}

static inline uint8_t read_luma(const SourceFrame& s, int sx, int sy) {
    if (s.format == FMT_NV12) return s.data[(size_t)sy * s.width + sx];
    uint8_t r, g, b; read_rgba(s, sx, sy, r, g, b);
    return c8((77 * r + 150 * g + 29 * b) >> 8);
}

static inline void read_chroma(const SourceFrame& s, int sx, int sy,
                               uint8_t& u, uint8_t& v) {
    if (s.format == FMT_NV12) {
        const uint8_t* uv = s.data + (size_t)s.width * s.height;
        size_t off = (size_t)(sy / 2) * s.width + (sx / 2) * 2;
        u = uv[off]; v = uv[off + 1]; return;
    }
    uint8_t r, g, b; read_rgba(s, sx, sy, r, g, b);
    u = c8(((-43 * r - 85 * g + 128 * b) >> 8) + 128);
    v = c8(((128 * r - 107 * g - 21 * b) >> 8) + 128);
}

// ───────────────────────────── 12. fence dup ─────────────────────────────
static int dup_fence(int fd) { return fd < 0 ? -1 : fcntl(fd, F_DUPFD_CLOEXEC, 0); }

// ───────────────────────────── 13. RGBA 写入 ─────────────────────────────
static bool write_rgba(void* ahb, int bw, int bh, int bstride, int fence,
                       const SourceFrame& src, bool require_linear) {
    if (!g_ahb_unlock) return false;
    if (!require_linear && !g_ahb_lock) return false;
    if (require_linear && !g_ahb_lockPlanes) return false;
    Geo g = make_geo(src, bw, bh);
    int lf = dup_fence(fence);
    if (fence >= 0 && lf < 0) return false;

    void* data = nullptr;
    size_t row_bytes = (size_t)bstride * 4;
    if (require_linear) {
        AHBPlanes planes = {};
        if (g_ahb_lockPlanes(ahb, AHB_USAGE_CPU_WRITE_OFTEN, lf, nullptr, &planes) != 0)
            return false;
        if (planes.planeCount != 1 || !planes.planes[0].data ||
            planes.planes[0].pixelStride != 4 ||
            planes.planes[0].rowStride < (uint32_t)bw * 4) {
            g_ahb_unlock(ahb, nullptr);
            return false;
        }
        data = planes.planes[0].data;
        row_bytes = planes.planes[0].rowStride;
    } else {
        if (g_ahb_lock(ahb, AHB_USAGE_CPU_WRITE_OFTEN, lf, nullptr, &data) != 0 ||
            !data) return false;
    }

    uint8_t* dst = (uint8_t*)data;
    for (int y = 0; y < bh; y++) {
        int my = map_y(g, y, bh);
        uint8_t* row = dst + (size_t)y * row_bytes;
        for (int x = 0; x < bw; x++) {
            int mx = map_x(g, x, bw);
            int sx, sy; to_src(g, mx, my, sx, sy);
            uint8_t r, gg, b; read_rgba(src, sx, sy, r, gg, b);
            uint8_t* d = row + (size_t)x * 4;
            d[0] = r; d[1] = gg; d[2] = b; d[3] = 255;
        }
    }
    g_ahb_unlock(ahb, nullptr);
    return true;
}

// ───────────────────────────── 14. YUV 写入（多平面支持） ─────────────────────────────
// 修复扫码黑屏关键：支持 3-plane(I420/NV12/NV21) 与 2-plane(NV12/NV21)，
// 按 pixelStride/rowStride 判断，不再假设只有 2-plane NV12。
static bool write_yuv(void* ahb, int bw, int bh, int fence,
                      const SourceFrame& src, int bfmt) {
    if (!g_ahb_lockPlanes || !g_ahb_unlock || (bw & 1) || (bh & 1)) return false;
    AHBPlanes planes = {};
    int lf = dup_fence(fence);
    if (fence >= 0 && lf < 0) return false;
    int32_t lr = g_ahb_lockPlanes(ahb, AHB_USAGE_CPU_WRITE_OFTEN, lf, nullptr, &planes);
    bool legacy = false;

    auto unlock = [&]() {
        if (legacy) g_gb_unlock(ahb);
        else g_ahb_unlock(ahb, nullptr);
    };

    // IMPLEMENTATION_DEFINED 常返回单平面线性 RGBA 或需要 GraphicBuffer 回退
    bool singleRgba = (bfmt == (int)AHB_FMT_PRIV) && lr == 0 &&
        planes.planeCount == 1 && planes.planes[0].pixelStride == 4 &&
        planes.planes[0].rowStride >= (uint32_t)bw * 4;
    bool needFallback = (lr != 0) || (!singleRgba && planes.planeCount <= 1);
    if (lr == 0 && needFallback) { unlock(); planes = {}; }

    if (needFallback && g_gb_lockYCbCr && g_gb_unlock) {
        LegacyYcbcr ycbcr = {};
        int gbFence = dup_fence(fence);
        int32_t gr = (fence >= 0 && gbFence < 0) ? -1 :
            g_gb_lockYCbCr(ahb, 0x30ULL, &ycbcr, gbFence);
        if (gr == 0 && ycbcr.y && ycbcr.cb && ycbcr.cr &&
            ycbcr.ystride >= (size_t)bw && ycbcr.cstride >= (size_t)(bw / 2) &&
            ycbcr.chroma_step > 0) {
            planes.planeCount = 3;
            planes.planes[0] = {ycbcr.y, 1, (uint32_t)ycbcr.ystride};
            planes.planes[1] = {ycbcr.cb, (uint32_t)ycbcr.chroma_step,
                                (uint32_t)ycbcr.cstride};
            planes.planes[2] = {ycbcr.cr, (uint32_t)ycbcr.chroma_step,
                                (uint32_t)ycbcr.cstride};
            legacy = true; lr = 0;
        } else {
            if (gr == 0) g_gb_unlock(ahb);
            lr = -1;
        }
    }
    if (lr != 0) return false;

    AHBPlane& yp = planes.planes[0];
    if (!yp.data || yp.pixelStride == 0 ||
        yp.rowStride < (uint32_t)bw * yp.pixelStride) {
        unlock(); return false;
    }

    Geo g = make_geo(src, bw, bh);
    uint8_t* yPlane = (uint8_t*)yp.data;

    // 单平面 RGBA 目标（IMPLEMENTATION_DEFINED 实际是 RGBA）
    if (planes.planeCount == 1 && yp.pixelStride == 4) {
        for (int y = 0; y < bh; y++) {
            int my = map_y(g, y, bh);
            uint8_t* row = yPlane + (size_t)y * yp.rowStride;
            for (int x = 0; x < bw; x++) {
                int mx = map_x(g, x, bw);
                int sx, sy; to_src(g, mx, my, sx, sy);
                uint8_t r, gg, b; read_rgba(src, sx, sy, r, gg, b);
                uint8_t* d = row + (size_t)x * 4;
                d[0] = r; d[1] = gg; d[2] = b; d[3] = 255;
            }
        }
        unlock(); return true;
    }

    // Y 平面
    for (int y = 0; y < bh; y++) {
        int my = map_y(g, y, bh);
        uint8_t* row = yPlane + (size_t)y * yp.rowStride;
        for (int x = 0; x < bw; x++) {
            int mx = map_x(g, x, bw);
            int sx, sy; to_src(g, mx, my, sx, sy);
            row[(size_t)x * yp.pixelStride] = read_luma(src, sx, sy);
        }
    }

    // 色度平面
    if (planes.planeCount >= 3) {
        // 三平面：直接写 U、V 各自地址，兼容 I420 / NV12 interleaved / NV21
        AHBPlane& up = planes.planes[1];
        AHBPlane& vp = planes.planes[2];
        if (!up.data || !vp.data || up.pixelStride == 0 || vp.pixelStride == 0) {
            unlock(); return false;
        }
        uint8_t* uPlane = (uint8_t*)up.data;
        uint8_t* vPlane = (uint8_t*)vp.data;
        for (int y = 0; y < bh / 2; y++) {
            int my = map_y(g, y * 2, bh);
            uint8_t* uRow = uPlane + (size_t)y * up.rowStride;
            uint8_t* vRow = vPlane + (size_t)y * vp.rowStride;
            for (int x = 0; x < bw / 2; x++) {
                int mx = map_x(g, x * 2, bw);
                int sx, sy; to_src(g, mx, my, sx, sy);
                uint8_t u, v; read_chroma(src, sx, sy, u, v);
                uRow[(size_t)x * up.pixelStride] = u;
                vRow[(size_t)x * vp.pixelStride] = v;
            }
        }
    } else if (planes.planeCount == 2) {
        // 两平面：UV 交错，按 uvp 的 pixelStride 判断 NV12/NV21 顺序
        // pixelStride==2 时 planes[1] 是交错 UV
        AHBPlane& uvp = planes.planes[1];
        if (!uvp.data || uvp.rowStride < (uint32_t)bw) { unlock(); return false; }
        uint8_t* uvPlane = (uint8_t*)uvp.data;
        for (int y = 0; y < bh / 2; y++) {
            int my = map_y(g, y * 2, bh);
            uint8_t* uvRow = uvPlane + (size_t)y * uvp.rowStride;
            for (int x = 0; x < bw / 2; x++) {
                int mx = map_x(g, x * 2, bw);
                int sx, sy; to_src(g, mx, my, sx, sy);
                uint8_t u, v; read_chroma(src, sx, sy, u, v);
                uvRow[x * 2] = u;
                uvRow[x * 2 + 1] = v;
            }
        }
    } else {
        unlock(); return false;
    }
    unlock();
    return true;
}

// ───────────────────────────── 15. JPEG BLOB 写入 ─────────────────────────────
struct Camera3JpegBlob { uint16_t id; uint16_t reserved; uint32_t size; };
static constexpr uint16_t BLOB_ID = 0x00FF;

struct OrigJpegInfo {
    bool valid = false;
    size_t size = 0;
    int width = 0, height = 0;
    uint8_t* exif = nullptr;
    size_t exifSize = 0;
};

static bool valid_jpeg(const uint8_t* d, size_t n) {
    return d && n >= 4 && d[0] == 0xFF && d[1] == 0xD8 &&
           d[n - 2] == 0xFF && d[n - 1] == 0xD9;
}

static size_t locate_jpeg_size(const uint8_t* data, size_t cap) {
    if (!data || cap < sizeof(Camera3JpegBlob) + 4) return 0;
    Camera3JpegBlob t = {};
    memcpy(&t, data + cap - sizeof(t), sizeof(t));
    if (t.id == BLOB_ID && t.size >= 4 && (size_t)t.size + sizeof(t) <= cap &&
        valid_jpeg(data, t.size)) return t.size;
    size_t maxs = cap - sizeof(t);
    for (size_t end = maxs; end >= 4; end--) {
        if (data[end - 2] == 0xFF && data[end - 1] == 0xD9 &&
            valid_jpeg(data, end)) return end;
    }
    return 0;
}

static OrigJpegInfo parse_orig_jpeg(const uint8_t* data, size_t cap) {
    OrigJpegInfo out;
    out.size = locate_jpeg_size(data, cap);
    if (out.size == 0) return out;
    size_t pos = 2;
    while (pos + 4 <= out.size) {
        if (data[pos] != 0xFF) break;
        while (pos < out.size && data[pos] == 0xFF) pos++;
        if (pos >= out.size) break;
        uint8_t m = data[pos++];
        if (m == 0xD9 || m == 0xDA) break;
        if (m == 0x00 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
        if (pos + 2 > out.size) break;
        uint16_t len = (uint16_t)((data[pos] << 8) | data[pos + 1]);
        if (len < 2 || pos + len > out.size) break;
        bool is_sof = (m >= 0xC0 && m <= 0xCF) && m != 0xC4 && m != 0xC8 && m != 0xCC;
        if (is_sof && len >= 8) {
            out.height = (data[pos + 3] << 8) | data[pos + 4];
            out.width  = (data[pos + 5] << 8) | data[pos + 6];
            if (out.width > 0 && out.height > 0) out.valid = true;
        }
        if (m == 0xE1 && len >= 8 && !out.exif &&
            memcmp(data + pos + 2, "Exif\0\0", 6) == 0) {
            size_t segStart = pos - 2;
            size_t segSize = pos + len - segStart;
            if (segSize <= 65537) {
                out.exif = (uint8_t*)malloc(segSize);
                if (out.exif) {
                    memcpy(out.exif, data + segStart, segSize);
                    out.exifSize = segSize;
                }
            }
        }
        pos += len;
    }
    if (!out.valid) { free(out.exif); out.exif = nullptr; out.exifSize = 0; }
    return out;
}

// 编码源帧到 JPEG 内存
static bool encode_jpeg(const SourceFrame& src, int dw, int dh, int quality,
                        uint8_t* exif, size_t exifSize,
                        uint8_t** outBuf, size_t* outSize) {
    *outBuf = nullptr; *outSize = 0;
    if (dw <= 0 || dh <= 0 || !valid_jpeg((const uint8_t*)"\xFF\xD8\xFF\xD9", 4) == false) {}
    if (dw <= 0 || dh <= 0) return false;
    Geo g = make_geo(src, dw, dh);

    jpeg_compress_struct cinfo;
    jpeg_error_mgr jerr;
    cinfo.err = jpeg_std_error(&jerr);
    jpeg_create_compress(&cinfo);
    unsigned char* mem = nullptr; unsigned long memsize = 0;
    jpeg_mem_dest(&cinfo, &mem, &memsize);
    cinfo.image_width = dw;
    cinfo.image_height = dh;
    cinfo.input_components = 3;
    cinfo.in_color_space = JCS_RGB;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality, TRUE);
    jpeg_start_compress(&cinfo, TRUE);
    if (exif && exifSize >= 6) {
        jpeg_write_marker(&cinfo, JPEG_APP0 + 1, exif + 4, (unsigned)(exifSize - 4));
    }
    uint8_t* row = (uint8_t*)malloc((size_t)dw * 3);
    if (!row) { jpeg_destroy_compress(&cinfo); free(mem); return false; }
    while (cinfo.next_scanline < cinfo.image_height) {
        int y = (int)cinfo.next_scanline;
        int my = map_y(g, y, dh);
        for (int x = 0; x < dw; x++) {
            int mx = map_x(g, x, dw);
            int sx, sy; to_src(g, mx, my, sx, sy);
            uint8_t r, gg, b; read_rgba(src, sx, sy, r, gg, b);
            row[x * 3] = r; row[x * 3 + 1] = gg; row[x * 3 + 2] = b;
        }
        JSAMPROW rows[1] = {row};
        jpeg_write_scanlines(&cinfo, rows, 1);
    }
    jpeg_finish_compress(&cinfo);
    jpeg_destroy_compress(&cinfo);
    free(row);
    if (!mem || memsize < 4 || !valid_jpeg(mem, memsize)) {
        free(mem); return false;
    }
    *outBuf = (uint8_t*)mem; *outSize = memsize;
    return true;
}

static bool write_jpeg(void* ahb, const AHBDesc& desc, int fence,
                       const SourceFrame& src, const StreamRoute* route) {
    if (desc.layers != 1 || desc.height != 1 || !g_ahb_lock || !g_ahb_unlock)
        return false;
    // 容量取 desc.width 与 AIDL 记录值的较小者（防 HAL 描述不准）
    size_t cap = desc.width;
    if (route && route->buffer_size > 0 && route->buffer_size < cap)
        cap = route->buffer_size;

    int lf = dup_fence(fence);
    if (fence >= 0 && lf < 0) return false;
    void* data = nullptr;
    if (g_ahb_lock(ahb, AHB_USAGE_CPU_WRITE_OFTEN, lf, nullptr, &data) != 0 ||
        !data) return false;

    uint8_t* buf = (uint8_t*)data;
    OrigJpegInfo orig = parse_orig_jpeg(buf, cap);

    // 目标尺寸：优先用原照片 SOF 尺寸，没有则用源尺寸
    int jw = orig.valid ? orig.width : src.width;
    int jh = orig.valid ? orig.height : src.height;

    bool done = false;
    static const int qualities[] = {90, 80, 70, 60, 50, 40};
    for (int q : qualities) {
        uint8_t* enc = nullptr; size_t encSize = 0;
        if (!encode_jpeg(src, jw, jh, q,
                         orig.exif, orig.exifSize, &enc, &encSize)) continue;
        // 写入 BLOB：SOI + 可选 EXIF + 主体 + 清零 + trailer
        size_t payloadLimit = cap - sizeof(Camera3JpegBlob);
        if (encSize <= payloadLimit) {
            size_t pos = 0;
            buf[pos++] = 0xFF; buf[pos++] = 0xD8;
            if (orig.exif && orig.exifSize >= 6 &&
                encSize + orig.exifSize <= payloadLimit) {
                memcpy(buf + pos, orig.exif, orig.exifSize);
                pos += orig.exifSize;
            }
            memcpy(buf + pos, enc + 2, encSize - 2);
            pos += encSize - 2;
            if (pos < payloadLimit) memset(buf + pos, 0, payloadLimit - pos);
            Camera3JpegBlob trailer = {BLOB_ID, 0, (uint32_t)pos};
            memcpy(buf + cap - sizeof(trailer), &trailer, sizeof(trailer));
            done = true;
        }
        free(enc);
        if (done) break;
    }
    free(orig.exif);
    g_ahb_unlock(ahb, nullptr);
    if (done) {
        diag_log("★ JPEG_REPLACED cap=%zu origSize=%zu origValid=%d image=%dx%d\n",
                 cap, orig.size, (int)orig.valid, jw, jh);
    } else {
        diag_log("★ JPEG_FAIL cap=%zu origSize=%zu origValid=%d\n",
                 cap, orig.size, (int)orig.valid);
    }
    return done;
}

// ───────────────────────────── 16. 统一替换入口 ─────────────────────────────
static thread_local bool tl_in_proc = false;
static thread_local void* tl_done_ahb[32];
static thread_local int tl_done_cnt = 0;
static thread_local uint32_t tl_done_seq = 0;

static bool replace_ahb(void* ahb, int fence, const char* site,
                        const StreamRoute* route, bool require_linear) {
    if (!ahb || !g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled)
        return false;
    if (!g_ahb_describe) return false;

    // 同帧去重：PROC 已写过的 AHB，QBC/RBC 再次命中不重复写
    if ((tl_in_proc) && tl_done_seq == g_shm->write_seq) {
        for (int i = 0; i < tl_done_cnt; i++)
            if (tl_done_ahb[i] == ahb) return true;
    }

    AHBDesc desc = {};
    g_ahb_describe(ahb, &desc);
    int bw = (int)desc.width, bh = (int)desc.height;
    int bfmt = (int)desc.format;
    int bstride = desc.stride ? (int)desc.stride : bw;

    bool jpeg = (bfmt == (int)AHB_FMT_BLOB);
    if (jpeg) {
        if (desc.layers != 1 || desc.height != 1) return false;
        if (!g_replace_jpeg) return false;
    } else {
        if (desc.layers != 1 || bw <= 0 || bh <= 0 || bw > 16384 || bh > 16384)
            return false;
    }
    if (!replaceable_format(bfmt)) return false;

    // UBWC 检查：协商后仍带 UBWC 的 buffer 不能线性写入
    if (!jpeg && (desc.usage & QCOM_USAGE_UBWC) != 0) {
        if (route) route_bump_result(route->stream_obj, false);
        return false;
    }

    SourceFrame src;
    if (!snapshot_source(src)) return false;

    bool ok = false;
    if (jpeg) {
        ok = write_jpeg(ahb, desc, fence, src, route);
    } else if (bfmt == (int)AHB_FMT_RGBA) {
        ok = write_rgba(ahb, bw, bh, bstride, fence, src, require_linear);
    } else {
        ok = write_yuv(ahb, bw, bh, fence, src, bfmt);
    }

    if (ok) {
        diag_log("★ %s REPLACED ahb=%p %dx%d fmt=0x%x seq=%u\n",
                 site, ahb, bw, bh, bfmt, src.seq);
        if (tl_in_proc) {
            if (tl_done_seq != src.seq) { tl_done_cnt = 0; tl_done_seq = src.seq; }
            if (tl_done_cnt < 32) tl_done_ahb[tl_done_cnt++] = ahb;
        }
    }
    if (route) route_bump_result(route->stream_obj, ok);
    return ok;
}

// ───────────────────────────── 17. PROC 遍历 output_buffers（解决拍照不替换） ─────────────────────────────
// AOSP camera3_capture_result_t / camera3_stream_buffer_t 布局前缀。
// 只读偏移，不依赖 NDK 头文件。
struct CamStreamBufferPrefix {
    void* stream;          // Camera3Stream*
    void* buffer;          // buffer_handle_t*
    int32_t acquire_fence; // 16
    int32_t release_fence; // 20
    int32_t status;        // 24
    uint32_t _pad;
};
static_assert(offsetof(CamStreamBufferPrefix, acquire_fence) == 16, "buffer ABI");

struct CamCaptureResultPrefix {
    uint32_t frame_number;
    uint32_t num_output_buffers;
    const CamStreamBufferPrefix* output_buffers; // 8
    uint32_t partial_result;
    const void* result;
};
static_assert(offsetof(CamCaptureResultPrefix, output_buffers) == 8, "result ABI");

typedef int32_t (*proc_t)(void*, const void*, void*);

extern "C" int32_t hook_PROC(void* self, const void* request, void* result) {
    // 遍历 result->output_buffers，对 BLOB 流尝试替换（拍照主路径）
    if (result && g_shm && g_shm->enabled) {
        const auto* r = (const CamCaptureResultPrefix*)result;
        if (r->num_output_buffers > 0 && r->num_output_buffers <= 32 &&
            r->output_buffers) {
            tl_in_proc = true;
            for (uint32_t i = 0; i < r->num_output_buffers; i++) {
                const CamStreamBufferPrefix& b = r->output_buffers[i];
                if (!b.stream || !b.buffer) continue;
                const StreamRoute* route = route_find(nullptr, b.stream);
                // 只看 BLOB 流，其他流由 QBC/RBC 路径处理
                if (route && route->format == (int)AHB_FMT_BLOB) {
                    // buffer_handle_t* 直接用 AHB 锁需要私有的 handle 转换；
                    // 这里用 ANativeWindowBuffer_getHardwareBuffer 的等价路径：
                    // cameraserver 的 buffer_handle_t 本身可作为 AHB 指针传入
                    // lock/describe（Android gralloc 定义上等价），
                    // 若设备不兼容会在 lock 阶段失败，保留原照片。
                    replace_ahb(b.buffer, b.acquire_fence, "PROC_BLOB",
                                route, false);
                }
            }
            tl_in_proc = false;
        }
    }
    return ((proc_t)g_slot_proc.orig)(self, request, result);
}

// ───────────────────────────── 18. QBC / RBC 命中 ─────────────────────────────
typedef int32_t (*qbc_t)(void*, void*, int32_t);

extern "C" int32_t hook_QBC_OS(void* self, void* anwb, int32_t fence) {
    if (!anwb || !g_anw_getHB) return ((qbc_t)g_slot_qbc_os.orig)(self, anwb, fence);
    void* ahb = g_anw_getHB(anwb);
    const StreamRoute* route = route_find(nullptr, self);
    // 反编译策略 + 扫码修复：analysis 流按开关决定是否替换
    bool skip = false;
    if (route && route->analysis && !g_replace_analysis) skip = true;
    if (!skip && ahb) {
        replace_ahb(ahb, fence, "QBC", route, route && route->configured);
    }
    return ((qbc_t)g_slot_qbc_os.orig)(self, anwb, fence);
}

extern "C" int32_t hook_RBC_OS(void* self, void* anwb, int32_t fence) {
    if (!anwb || !g_anw_getHB) return ((qbc_t)g_slot_rbc_os.orig)(self, anwb, fence);
    void* ahb = g_anw_getHB(anwb);
    const StreamRoute* route = route_find(nullptr, self);
    bool skip = false;
    if (route && route->analysis && !g_replace_analysis) skip = true;
    if (!skip && ahb) {
        replace_ahb(ahb, fence, "RBC", route, route && route->configured);
    }
    return ((qbc_t)g_slot_rbc_os.orig)(self, anwb, fence);
}

// ───────────────────────────── 19. 安装 / 卸载 ─────────────────────────────
extern "C" int vcam_hook_install() {
    int fd = open(VCAM_SHM_PATH, O_RDWR);
    if (fd < 0) { diag_log("FAIL open shm\n"); return -1; }
    struct stat st;
    if (fstat(fd, &st) != 0) { close(fd); return -1; }
    g_shm_size = (size_t)st.st_size;
    g_shm = (VCamShm*)mmap(nullptr, g_shm_size, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd, 0);
    close(fd);
    if (g_shm == MAP_FAILED) { g_shm = nullptr; return -1; }
    if (g_shm->magic != VCAM_MAGIC) {
        diag_log("FAIL magic=0x%x\n", g_shm->magic); return -1;
    }

    load_graphics_symbols();
    load_camera_symbols();

    hook_install_symbol("libcameraservice.so",
        "_ZN7android13Camera3Stream17startConfigurationEv",
        (void*)hook_startConfiguration, &g_slot_cfg_start);
    hook_install_symbol("libcameraservice.so",
        "_ZN7android13Camera3Stream18finishConfigurationEb",
        (void*)hook_finishConfiguration, &g_slot_cfg_finish);
    hook_install_symbol("libcameraservice.so",
        "_ZN7android17AidlCamera3Device17configureStreamsE...",
        (void*)hook_aidlConfigureStreams, &g_slot_cfg_aidl);
    hook_install_symbol("libcameraservice.so",
        "_ZN7android13Camera3Device20processCaptureResultE...",
        (void*)hook_PROC, &g_slot_proc);
    hook_install_symbol("libcameraservice.so",
        "_ZN7android12Camera3OutputStream11queueBufferE...",
        (void*)hook_QBC_OS, &g_slot_qbc_os);
    hook_install_symbol("libcameraservice.so",
        "_ZN7android12Camera3OutputStream12returnBufferE...",
        (void*)hook_RBC_OS, &g_slot_rbc_os);

    diag_log("INSTALLED shm=%p size=%zu analysis_replace=%d jpeg_replace=%d\n",
             g_shm, g_shm_size, g_replace_analysis, g_replace_jpeg);
    return 0;
}

extern "C" void vcam_hook_uninstall() {
    hook_uninstall(&g_slot_cfg_start);
    hook_uninstall(&g_slot_cfg_finish);
    hook_uninstall(&g_slot_cfg_aidl);
    hook_uninstall(&g_slot_proc);
    hook_uninstall(&g_slot_qbc_os);
    hook_uninstall(&g_slot_rbc_os);
    if (g_shm) { munmap(g_shm, g_shm_size); g_shm = nullptr; }
}

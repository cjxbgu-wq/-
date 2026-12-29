// camera_hook.cpp
// 注入 cameraserver，替换相机帧为虚拟相机画面
// Android 15/16, arm64-v8a
//
// 支持 AHB 格式：
//   0x1  RGBA_8888        → replace_anwb_rgba
//   0x23 YCbCr_420_888    → replace_anwb_yuv（Android 16 相机主流）
//   0x22 IMPLEMENTATION_DEFINED → 同 0x23
//   0x21 BLOB                → replace_anwb_jpeg（真 JPEG + camera3_jpeg_blob）

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cstdarg>
#include <cstddef>
#include <cerrno>
#include <csetjmp>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <dlfcn.h>
#include <elf.h>
#include <pthread.h>
#include <android/log.h>

#include "inline_hook.h"
#include "third_party/libjpeg/jpeglib.h"

#define VCAM_SHM_PATH   "/data/local/tmp/vcam_shm"
#define VCAM_MAGIC      0x4D414356u
#define VCAM_HOOK_ABI   3u
#define VCAM_LOG_PATH   "/data/local/tmp/vcam_hook.log"

#define VCAM_FMT_RGBA   1
#define VCAM_FMT_NV12   2

// MediaFormat 的色彩元数据数值。未知范围按视频常见的 limited 处理，
// 未知矩阵按 BT.601 处理；一旦解码器声明则严格使用声明值。
#define VCAM_COLOR_STANDARD_UNKNOWN  0
#define VCAM_COLOR_STANDARD_BT709    1
#define VCAM_COLOR_STANDARD_BT601_PAL  2
#define VCAM_COLOR_STANDARD_BT601_NTSC 4
#define VCAM_COLOR_STANDARD_BT2020   6
#define VCAM_COLOR_RANGE_UNKNOWN     0
#define VCAM_COLOR_RANGE_LIMITED     1
#define VCAM_COLOR_RANGE_FULL        2

#define AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM            1
#define AHARDWAREBUFFER_FORMAT_IMPLEMENTATION_DEFINED    0x22
#define AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420              0x23
#define AHARDWAREBUFFER_FORMAT_BLOB                      0x21
// NDK usage 与 legacy GraphicBuffer usage 不是同一组数值。
// 每帧都写，必须声明 CPU_WRITE_OFTEN；旧值 2 实际是 CPU_READ_RARELY。
#define AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN            0x20ULL
#define GRALLOC_USAGE_SW_WRITE_OFTEN                     0x30ULL
#define GRALLOC_USAGE_HW_TEXTURE                         0x100ULL
#define GRALLOC_USAGE_HW_VIDEO_ENCODER                   0x10000ULL
// Qualcomm 公开 gralloc 定义中的 UBWC 分配位；只用于本次目标请求协商。
#define QCOM_USAGE_PRIVATE_ALLOC_UBWC                    0x10000000ULL
#define VCAM_MAX_FRAME_PIXELS (1920LL * 1080LL)
#define VCAM_MAX_PHOTO_BYTES (4u * 1024u * 1024u)
#define VCAM_PHOTO_OFFSET (512u + (size_t)VCAM_MAX_FRAME_PIXELS * 3u / 2u)

struct VCamShm {
    volatile uint32_t magic;
    volatile int32_t  enabled;
    volatile int32_t  width;
    volatile int32_t  height;
    volatile int32_t  format;      // 1=RGBA, 2=NV12
    volatile int32_t  mirror;
    volatile uint32_t write_seq;
    volatile uint32_t read_seq;
    volatile uint32_t generation;
    volatile int32_t  color_standard;
    volatile int32_t  color_range;
    volatile int32_t  rotation;     // 用户显示旋转：0/90/180/270，先旋转再镜像
    volatile uint32_t hook_abi;     // 当前加载的 Hook 与帧头 ABI 版本
    volatile int32_t  hook_pid;     // 实际 mmap 此 inode 的 cameraserver pid
    volatile uint32_t photo_write_seq;
    volatile uint32_t photo_size;
    volatile int32_t  photo_width;
    volatile int32_t  photo_height;
    uint8_t  _pad[440];
    uint8_t  frame[0];
};
static_assert(offsetof(VCamShm, rotation) == 44, "VCamShm rotation ABI mismatch");
static_assert(offsetof(VCamShm, hook_abi) == 48, "VCamShm hook ABI mismatch");
static_assert(offsetof(VCamShm, hook_pid) == 52, "VCamShm hook pid mismatch");
static_assert(offsetof(VCamShm, photo_write_seq) == 56, "VCamShm photo seq mismatch");
static_assert(offsetof(VCamShm, photo_size) == 60, "VCamShm photo size mismatch");
static_assert(offsetof(VCamShm, photo_width) == 64, "VCamShm photo width mismatch");
static_assert(offsetof(VCamShm, photo_height) == 68, "VCamShm photo height mismatch");
static_assert(offsetof(VCamShm, frame) == 512, "VCamShm ABI mismatch");

#define TAG "vcam_hook"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  TAG, __VA_ARGS__)

static void diag_log(const char* fmt, ...) {
    char buf[512];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(buf)) n = sizeof(buf);

    int fd = open(VCAM_LOG_PATH, O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd >= 0) {
        write(fd, buf, (size_t)n);
        close(fd);
        chmod(VCAM_LOG_PATH, 0666);   // 让 adb shell 非 root 可读
    }

    char lbuf[512];
    memcpy(lbuf, buf, (size_t)n);
    if (n > 0 && lbuf[n - 1] == '\n') lbuf[n - 1] = 0;
    else if (n < (int)sizeof(lbuf)) lbuf[n] = 0;
    LOGI("%s", lbuf);
}

static VCamShm* g_shm      = nullptr;
static size_t   g_shm_size = 0;

struct HookSlot {
    uint8_t   backup[HOOK_STUB_SIZE];
    uintptr_t target_addr;
    void*     orig_fn;
    bool      installed;
};

static HookSlot g_slot_proc;
static HookSlot g_slot_qbc_os;
static HookSlot g_slot_qbc_ss;
static HookSlot g_slot_rbc_os;
static HookSlot g_slot_rbc_os_no_readout;
static HookSlot g_slot_rbc_os_legacy;
static HookSlot g_slot_rbc_ss;
static HookSlot g_slot_cfg_start;
static HookSlot g_slot_cfg_finish;
static HookSlot g_slot_cfg_aidl;

// ─── AHB 符号 ────────────────────────────────────────────────────────────
typedef int32_t (*AHB_lock_t)       (void* ahb, uint64_t usage, int32_t fence,
                                      const void* rect, void** vaddr);
typedef int32_t (*AHB_lockPlanes_t) (void* ahb, uint64_t usage, int32_t fence,
                                      const void* rect, void* out_planes);
typedef void    (*AHB_unlock_t)     (void* ahb, int32_t* fence);
typedef void    (*AHB_describe_t)   (const void* ahb, void* outDesc);
typedef void*   (*ANW_getHB_t)      (void* anwb);
// AHardwareBuffer 在 AOSP 中就是 GraphicBuffer 的包装。仅当 NDK 对
// IMPLEMENTATION_DEFINED 返回非 YUV 单平面时，回退到带 fence 的 YCbCr 锁。
typedef int32_t (*GB_lockAsyncYCbCr_t)(void* self, uint32_t usage,
                                       void* ycbcr, int32_t fenceFd);
typedef int32_t (*GB_unlock_t)        (void* self);

static AHB_lock_t       g_ahb_lock       = nullptr;
static AHB_lockPlanes_t g_ahb_lockPlanes = nullptr;
static AHB_unlock_t     g_ahb_unlock     = nullptr;
static AHB_describe_t   g_ahb_describe   = nullptr;
static ANW_getHB_t      g_anw_getHB      = nullptr;
static GB_lockAsyncYCbCr_t g_gb_lockAsyncYCbCr = nullptr;
static GB_unlock_t      g_gb_unlock      = nullptr;

// 只读流信息：仅用于关联 QBC/PROC 与实际 Buffer，不参与流配置。
typedef void*   (*StreamCast_t)(void* halStream);
typedef int     (*StreamGetInt_t)(const void* stream);
typedef uint32_t(*StreamGetUint_t)(const void* stream);
typedef uint64_t(*StreamGetUsage_t)(const void* stream);
typedef bool    (*StreamIsFormatOverridden_t)(const void* stream);
typedef void    (*StreamSetFormatOverride_t)(void* stream, bool overridden);
typedef void    (*StreamSetUsage_t)(void* stream, uint64_t usage);
static StreamCast_t     g_stream_cast      = nullptr;
static StreamGetInt_t   g_stream_getId     = nullptr;
static StreamGetInt_t   g_stream_getFormat = nullptr;
static StreamGetUint_t  g_stream_getWidth  = nullptr;
static StreamGetUint_t  g_stream_getHeight = nullptr;
static StreamGetUsage_t g_stream_getUsage  = nullptr;
static StreamGetInt_t   g_stream_getOriginalFormat = nullptr;
static StreamIsFormatOverridden_t g_stream_isFormatOverridden = nullptr;
static StreamSetFormatOverride_t  g_stream_setFormatOverride = nullptr;
static StreamSetUsage_t           g_stream_setUsage = nullptr;

struct AHBDesc {
    uint32_t width;
    uint32_t height;
    uint32_t layers;
    uint32_t format;
    uint64_t usage;
    uint32_t stride;
    uint32_t rfu0;
    uint64_t rfu1;
};

// NDK AHardwareBuffer_Plane(s) 的 arm64 ABI 布局。
// 使用每平面真实 rowStride/pixelStride，不能再把 desc.stride 套到所有平面。
struct AHBPlane {
    void*    data;
    uint32_t pixelStride;
    uint32_t rowStride;
};
struct AHBPlanes {
    uint32_t planeCount;
    AHBPlane planes[4];
};
static_assert(sizeof(AHBPlane) == 16, "AHBPlane ABI mismatch");
static_assert(offsetof(AHBPlanes, planes[0].data) == 8, "AHBPlanes ABI mismatch");

// system/graphics.h 的 android_ycbcr arm64 布局。
struct LegacyYcbcr {
    void* y;
    void* cb;
    void* cr;
    size_t ystride;
    size_t cstride;
    size_t chroma_step;
    uint32_t reserved[8];
};
static_assert(sizeof(LegacyYcbcr) == 80, "android_ycbcr ABI mismatch");

static void load_ahb_symbols() {
    void* lib = dlopen("libandroid.so", RTLD_NOW | RTLD_NOLOAD);
    if (!lib) lib = dlopen("libandroid.so", RTLD_NOW);
    if (!lib) { diag_log("FAIL dlopen libandroid.so\n"); return; }

    g_ahb_lock       = (AHB_lock_t)       dlsym(lib, "AHardwareBuffer_lock");
    g_ahb_lockPlanes = (AHB_lockPlanes_t) dlsym(lib, "AHardwareBuffer_lockPlanes");
    g_ahb_unlock     = (AHB_unlock_t)     dlsym(lib, "AHardwareBuffer_unlock");
    g_ahb_describe   = (AHB_describe_t)   dlsym(lib, "AHardwareBuffer_describe");
    g_anw_getHB      = (ANW_getHB_t)      dlsym(lib, "ANativeWindowBuffer_getHardwareBuffer");

    void* ui = dlopen("libui.so", RTLD_NOW | RTLD_NOLOAD);
    if (!ui) ui = dlopen("libui.so", RTLD_NOW);
    if (ui) {
        g_gb_lockAsyncYCbCr = (GB_lockAsyncYCbCr_t)dlsym(ui,
            "_ZN7android13GraphicBuffer14lockAsyncYCbCrEjP13android_ycbcri");
        g_gb_unlock = (GB_unlock_t)dlsym(ui,
            "_ZN7android13GraphicBuffer6unlockEv");
    }

    diag_log("AHB syms: lock=%p lockPlanes=%p unlock=%p describe=%p getHB=%p GB_YCbCr=%p/%p\n",
             g_ahb_lock, g_ahb_lockPlanes, g_ahb_unlock, g_ahb_describe, g_anw_getHB,
             g_gb_lockAsyncYCbCr, g_gb_unlock);
}

// 每个“流 + 命中点”只打印一次，避免首条全局日志被另一条流占掉。
static void log_stream_info(const void* stream, const char* site) {
    if (!stream || !g_stream_getId || !g_stream_getFormat ||
        !g_stream_getWidth || !g_stream_getHeight || !g_stream_getUsage) return;

    struct SeenStream {
        const void* stream;
        const char* site;
    };
    static SeenStream seen[32];
    static int seenCount = 0;
    for (int i = 0; i < seenCount && i < 32; i++) {
        if (seen[i].stream == stream && strcmp(seen[i].site, site) == 0) return;
    }
    int slot = __atomic_fetch_add(&seenCount, 1, __ATOMIC_RELAXED);
    if (slot >= 32) return;
    seen[slot] = {stream, site};

    diag_log("★ STREAM %s obj=%p id=%d %ux%u cfgFmt=0x%x usage=0x%llx\n",
             site, stream, g_stream_getId(stream),
             g_stream_getWidth(stream), g_stream_getHeight(stream),
             g_stream_getFormat(stream),
             (unsigned long long)g_stream_getUsage(stream));
}

// ─── 频率统计 ────────────────────────────────────────────────────────────
static int64_t now_ms() {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}
static int64_t now_us() {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}
struct FreqCounter {
    const char* name;
    int count = 0;
    int64_t first_ms = 0;
    int64_t last_log_ms = 0;
    void tick() {
        count++;
        if (count == 1) first_ms = now_ms();
        int64_t now = now_ms();
        if (count == 1 || count == 3 || count == 10 || count == 30) {
            int64_t e = now - first_ms;
            if (e > 0) diag_log("★ [%s] %d calls/%lld ms = %.1f FPS\n",
                                name, count, (long long)e, count * 1000.0 / e);
            else diag_log("★ [%s] first call (t=0)\n", name);
            last_log_ms = now;
        } else if (count > 30 && now - last_log_ms > 5000) {
            last_log_ms = now;
            diag_log("★ [%s] cumulative %d calls\n", name, count);
        }
    }
};
static FreqCounter g_freq_qbc_os {"QBC_OS"};
static FreqCounter g_freq_qbc_ss {"QBC_SS"};
static FreqCounter g_freq_proc   {"PROC"};

// 每个实际 ANWB 的关键事件独立记录。旧实现用全局前 16/32 条日志限额，
// 系统相机会先耗尽额度，导致之后第三方 App 即使命中也没有格式或结果证据。
struct BufferLogKey {
    const char* site;
    const void* buffer;
    const char* reason;
    int a;
    int b;
    int c;
    volatile uint32_t ready;
};

static bool buffer_log_once(const char* site, const void* buffer, const char* reason,
                            int a = 0, int b = 0, int c = 0) {
    constexpr int MAX_LOG_KEYS = 128;
    static BufferLogKey seen[MAX_LOG_KEYS] = {};
    static int allocated = 0;
    int count = __atomic_load_n(&allocated, __ATOMIC_ACQUIRE);
    if (count > MAX_LOG_KEYS) count = MAX_LOG_KEYS;
    for (int i = 0; i < count; i++) {
        if (!__atomic_load_n(&seen[i].ready, __ATOMIC_ACQUIRE)) continue;
        if (seen[i].buffer == buffer && seen[i].a == a && seen[i].b == b &&
            seen[i].c == c && strcmp(seen[i].site, site) == 0 &&
            strcmp(seen[i].reason, reason) == 0) return false;
    }

    int slot = __atomic_fetch_add(&allocated, 1, __ATOMIC_ACQ_REL);
    if (slot >= MAX_LOG_KEYS) return false;
    seen[slot].site = site;
    seen[slot].buffer = buffer;
    seen[slot].reason = reason;
    seen[slot].a = a;
    seen[slot].b = b;
    seen[slot].c = c;
    __atomic_store_n(&seen[slot].ready, 1u, __ATOMIC_RELEASE);
    return true;
}

// ─── configureStreams 流清单与按 streamId 路由 ───────────────────────────
// configureStreamsLocked 通过 Camera3Stream::startConfiguration() 组成 HAL 流列表。
// 配置期间不修改任何列表、Surface 或格式，只记录流身份；配置完成及每次结果返回时
// 再刷新 format/usage，因为 HAL 可以覆盖 IMPLEMENTATION_DEFINED 的最终属性。
enum StreamRouteDecision {
    STREAM_ROUTE_REJECT = 0,
    STREAM_ROUTE_ALLOW = 1,
    // 仅用于厂商库缺少只读符号时保留旧链路；日志会明确标记，不能冒充按 ID 命中。
    STREAM_ROUTE_LEGACY = 2,
};

struct CameraStreamPrefix {
    int stream_type;
    uint32_t width;
    uint32_t height;
    int format;
    uint32_t usage;
    uint32_t max_buffers;
};
static_assert(offsetof(CameraStreamPrefix, width) == 4, "camera_stream width ABI");
static_assert(offsetof(CameraStreamPrefix, format) == 12, "camera_stream format ABI");
static_assert(offsetof(CameraStreamPrefix, usage) == 16, "camera_stream usage ABI");

// Android 16 AOSP device3/InFlightRequest.h 中
// camera3::camera_stream_configuration 的前缀，不是旧 HAL 的
// camera3_stream_configuration_t。后续 C++ 字段不进入本 Hook 的 ABI 声明。
struct CameraStreamConfigurationPrefix {
    uint32_t num_streams;
    CameraStreamPrefix** streams;
    uint32_t operation_mode;
};
static_assert(offsetof(CameraStreamConfigurationPrefix, num_streams) == 0,
              "camera_stream_configuration num_streams ABI");
static_assert(offsetof(CameraStreamConfigurationPrefix, streams) == 8,
              "camera_stream_configuration streams ABI");
static_assert(offsetof(CameraStreamConfigurationPrefix, operation_mode) == 16,
              "camera_stream_configuration operation_mode ABI");

// libc++ std::vector<uint32_t> 的 arm64 ABI 是 begin/end/capacity 三个指针。
// AidlCamera3Device::configureStreams 的第三参数按 streams 同序提供每流 bufferSize。
struct StdVectorU32Prefix {
    const uint32_t* begin;
    const uint32_t* end;
    const uint32_t* capacity;
};
static_assert(sizeof(StdVectorU32Prefix) == 24, "libc++ vector<uint32_t> ABI mismatch");

// 名称沿用 2.0.73；2.0.74 起同时标记协商返回的 RGBA/YUV 流。
// RGBA 需要额外 plane 布局验证；两种格式都必须拒绝仍带 UBWC usage 的 Buffer。
// 未标记的既有流继续走原写出路径，不改变系统相机行为。
static constexpr int MAX_RGBA_LAYOUT_CHECK_STREAMS = 64;
static const void* g_rgba_layout_check_streams[MAX_RGBA_LAYOUT_CHECK_STREAMS] = {};
static bool g_rgba_layout_check_all = false;
static pthread_mutex_t g_rgba_layout_check_mutex = PTHREAD_MUTEX_INITIALIZER;

static bool is_rgba_layout_check_required(const void* streamObj) {
    if (!streamObj) return false;
    pthread_mutex_lock(&g_rgba_layout_check_mutex);
    bool result = g_rgba_layout_check_all;
    if (!result) {
        for (int i = 0; i < MAX_RGBA_LAYOUT_CHECK_STREAMS; i++) {
            if (g_rgba_layout_check_streams[i] == streamObj) {
                result = true;
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_rgba_layout_check_mutex);
    return result;
}

static void set_rgba_layout_check_required(const void* streamObj, bool required) {
    if (!streamObj) return;
    pthread_mutex_lock(&g_rgba_layout_check_mutex);
    int freeSlot = -1;
    for (int i = 0; i < MAX_RGBA_LAYOUT_CHECK_STREAMS; i++) {
        if (g_rgba_layout_check_streams[i] == streamObj) {
            if (!required) g_rgba_layout_check_streams[i] = nullptr;
            pthread_mutex_unlock(&g_rgba_layout_check_mutex);
            return;
        }
        if (!g_rgba_layout_check_streams[i] && freeSlot < 0) freeSlot = i;
    }
    if (required) {
        if (freeSlot >= 0) g_rgba_layout_check_streams[freeSlot] = streamObj;
        else g_rgba_layout_check_all = true; // 表满时对所有 RGBA 失败关闭，绝不退回强写。
    }
    pthread_mutex_unlock(&g_rgba_layout_check_mutex);
}

struct StreamRouteInfo {
    const void* hal_stream;
    const void* stream_obj;
    int id;
    uint32_t width;
    uint32_t height;
    int format;
    uint64_t usage;
    int stream_type;
    uint32_t buffer_size; // AIDL configureStreams 对 BLOB 流传入的真实容量，含 trailer
    bool configured;
    bool runtime_recovery;
    bool analysis_candidate;
    bool rgba_layout_check;
    uint32_t proc_hits;
    uint32_t qbc_hits;
    uint32_t rbc_hits;
    // 仅用于跨 Buffer 周期诊断，不参与路由判定。
    uint32_t replace_attempts;
    uint32_t replace_ok;    // 真正完成目标像素写入的次数，不含同帧去重命中。
    uint32_t replace_dedup;
    uint32_t replace_fail;
};
struct StreamRouteEntry {
    StreamRouteInfo info;
    uint64_t serial;       // 地址复用时优先选择最近确认的完整身份。
    bool used;
};
static constexpr int MAX_STREAM_ROUTES = 64;
static StreamRouteEntry g_stream_routes[MAX_STREAM_ROUTES] = {};
static uint64_t g_stream_route_serial = 0;
static pthread_mutex_t g_stream_route_mutex = PTHREAD_MUTEX_INITIALIZER;

// 对象或 HAL 指针都可以单独用于关联，但已经记录的两侧身份不得互相矛盾。
// 摄像头重开后可能发生地址复用；旧实现用 OR 合并会把旧会话容量带给新流。
static bool stream_route_identity_compatible(const StreamRouteInfo& a,
                                             const StreamRouteInfo& b) {
    if (a.stream_obj && b.stream_obj && a.stream_obj != b.stream_obj) return false;
    if (a.hal_stream && b.hal_stream && a.hal_stream != b.hal_stream) return false;
    // 两侧指针都被新会话复用时，格式或图像尺寸变化仍可识别身份代际。
    // 只有指针的 QBC 查询这些字段为 0，不会被误排除。
    if (a.format != 0 && b.format != 0 && a.format != b.format) return false;
    if (a.width != 0 && b.width != 0 && a.width != b.width) return false;
    if (a.height != 0 && b.height != 0 && a.height != b.height) return false;
    return (a.stream_obj && b.stream_obj) || (a.hal_stream && b.hal_stream);
}

static bool replaceable_stream_format(int format) {
    return format == AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM ||
           format == AHARDWAREBUFFER_FORMAT_IMPLEMENTATION_DEFINED ||
           format == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 ||
           format == AHARDWAREBUFFER_FORMAT_BLOB;
}

static bool analysis_stream_candidate(int format, uint64_t usage) {
    // ImageAnalysis 常见为 YUV_420_888 + CPU_READ_RARELY/OFTEN。该标志只用于
    // 诊断，不作为白名单门槛，避免厂商 usage 差异再次把 Analysis 漏掉。
    return format != AHARDWAREBUFFER_FORMAT_BLOB &&
           replaceable_stream_format(format) && (usage & 0x3ULL) != 0;
}

static bool fill_stream_route(const void* halStream, const void* streamObj,
                              StreamRouteInfo& out) {
    out = {};
    out.id = -1;
    out.hal_stream = halStream;
    out.stream_type = 0; // QBC/RBC 的 self 本身一定是输出流。
    if (halStream) {
        const auto* hal = (const CameraStreamPrefix*)halStream;
        out.stream_type = hal->stream_type;
        if (out.stream_type != 0 && out.stream_type != 2) return false;
        if (g_stream_cast) streamObj = g_stream_cast((void*)halStream);
    }
    out.stream_obj = streamObj;
    if (!streamObj || !g_stream_getId || !g_stream_getFormat ||
        !g_stream_getWidth || !g_stream_getHeight || !g_stream_getUsage) return false;

    out.id = g_stream_getId(streamObj);
    out.width = g_stream_getWidth(streamObj);
    out.height = g_stream_getHeight(streamObj);
    out.format = g_stream_getFormat(streamObj);
    out.usage = g_stream_getUsage(streamObj);
    out.analysis_candidate = analysis_stream_candidate(out.format, out.usage);
    out.rgba_layout_check = is_rgba_layout_check_required(streamObj);
    return out.id >= 0 && out.width > 0 && out.height > 0;
}

// 以对象身份关联 ID，不能单独用 streamId 做全局键：不同摄像头/会话可复用数字 ID。
static bool store_stream_route(StreamRouteInfo& info, bool setConfigured,
                               bool configured, bool runtimeRecovery,
                               const char* hitSite, bool* wasKnown = nullptr,
                               bool bufferSizeExplicit = false) {
    pthread_mutex_lock(&g_stream_route_mutex);
    int found = -1;
    int freeSlot = -1;
    uint64_t newestSerial = 0;
    for (int i = 0; i < MAX_STREAM_ROUTES; i++) {
        if (!g_stream_routes[i].used) {
            if (freeSlot < 0) freeSlot = i;
            continue;
        }
        const StreamRouteInfo& old = g_stream_routes[i].info;
        if (stream_route_identity_compatible(info, old) &&
            (found < 0 || g_stream_routes[i].serial > newestSerial)) {
            found = i;
            newestSerial = g_stream_routes[i].serial;
        }
    }
    if (wasKnown) *wasKnown = found >= 0;
    int slot = found >= 0 ? found : freeSlot;
    if (slot < 0) {
        pthread_mutex_unlock(&g_stream_route_mutex);
        return false;
    }

    StreamRouteInfo old = {};
    if (found >= 0) old = g_stream_routes[slot].info;
    // QBC 只能提供 Camera3Stream*，不能抹掉 configure/PROC 已关联的 HAL 身份。
    if (!info.hal_stream) info.hal_stream = old.hal_stream;
    if (!info.stream_obj) info.stream_obj = old.stream_obj;
    // 普通 PROC/QBC 更新缺少容量字段时可继承；AIDL configureStreams 明确
    // 报告 0 则代表本次配置未提供容量，不能从同地址旧会话复活旧值。
    if (!bufferSizeExplicit && info.buffer_size == 0) info.buffer_size = old.buffer_size;
    info.configured = setConfigured ? configured : old.configured;
    info.runtime_recovery = old.runtime_recovery || (found < 0 && runtimeRecovery);
    info.proc_hits = old.proc_hits;
    info.qbc_hits = old.qbc_hits;
    info.rbc_hits = old.rbc_hits;
    info.replace_attempts = old.replace_attempts;
    info.replace_ok = old.replace_ok;
    info.replace_dedup = old.replace_dedup;
    info.replace_fail = old.replace_fail;
    if (hitSite) {
        if (strcmp(hitSite, "PROC") == 0) info.proc_hits++;
        else if (strncmp(hitSite, "QBC", 3) == 0) info.qbc_hits++;
        else if (strncmp(hitSite, "RBC", 3) == 0) info.rbc_hits++;
    }
    info.analysis_candidate = analysis_stream_candidate(info.format, info.usage);
    g_stream_routes[slot].info = info;
    g_stream_routes[slot].serial = ++g_stream_route_serial;
    if (g_stream_route_serial == 0) g_stream_route_serial = ++g_stream_route_serial;
    g_stream_routes[slot].used = true;
    pthread_mutex_unlock(&g_stream_route_mutex);
    return true;
}

static bool find_stream_route(const void* halStream, const void* streamObj,
                              StreamRouteInfo& out) {
    StreamRouteInfo query = {};
    query.hal_stream = halStream;
    query.stream_obj = streamObj;
    pthread_mutex_lock(&g_stream_route_mutex);
    int found = -1;
    uint64_t newestSerial = 0;
    for (int i = 0; i < MAX_STREAM_ROUTES; i++) {
        if (!g_stream_routes[i].used) continue;
        const StreamRouteInfo& info = g_stream_routes[i].info;
        if (stream_route_identity_compatible(query, info) &&
            (found < 0 || g_stream_routes[i].serial > newestSerial)) {
            found = i;
            newestSerial = g_stream_routes[i].serial;
        }
    }
    if (found >= 0) out = g_stream_routes[found].info;
    pthread_mutex_unlock(&g_stream_route_mutex);
    return found >= 0;
}

static void record_aidl_buffer_sizes(CameraStreamConfigurationPrefix* config,
                                     const void* bufferSizes) {
    if (!config || !config->streams || !bufferSizes || config->num_streams == 0 ||
        config->num_streams > 64 || !g_stream_cast || !g_stream_getOriginalFormat) return;
    const auto* sizes = (const StdVectorU32Prefix*)bufferSizes;
    if (!sizes->begin || !sizes->end || sizes->end < sizes->begin) return;
    size_t count = (size_t)(sizes->end - sizes->begin);
    if (count != config->num_streams) {
        diag_log("★ AIDL_BUFFER_SIZE_MISMATCH streams=%u sizes=%zu; JPEG capacity unavailable\n",
                 config->num_streams, count);
        return;
    }
    for (uint32_t i = 0; i < config->num_streams; i++) {
        CameraStreamPrefix* hal = config->streams[i];
        void* obj = hal ? g_stream_cast(hal) : nullptr;
        if (!hal || !obj || hal->stream_type != 0) continue;
        int originalFormat = g_stream_getOriginalFormat(obj);
        if (hal->format != AHARDWAREBUFFER_FORMAT_BLOB &&
            originalFormat != AHARDWAREBUFFER_FORMAT_BLOB) continue;
        StreamRouteInfo route = {};
        if (!fill_stream_route(hal, obj, route)) continue;
        route.buffer_size = sizes->begin[i];
        bool stored = store_stream_route(route, false, false, false, nullptr,
                                         nullptr, true);
        diag_log("★ AIDL_JPEG_CAPACITY index=%u id=%d image=%ux%u bufferSize=%u stored=%d\n",
                 i, route.id, route.width, route.height, route.buffer_size, (int)stored);
    }
}

static StreamRouteDecision route_stream_for_replace(const void* halStream,
        const void* streamObj, const char* site, StreamRouteInfo& route) {
    if (halStream) {
        int type = ((const CameraStreamPrefix*)halStream)->stream_type;
        if (type != 0 && type != 2) {
            if (buffer_log_once(site, halStream, "not-output", type)) {
                diag_log("★ STREAM %s skip non-output hal=%p type=%d\n",
                         site, halStream, type);
            }
            return STREAM_ROUTE_REJECT;
        }
    }
    if (!fill_stream_route(halStream, streamObj, route)) {
        if (buffer_log_once(site, streamObj ? streamObj : halStream,
                            "route-unavailable")) {
            diag_log("★ STREAM %s symbols/identity unavailable hal=%p obj=%p; legacy path\n",
                     site, halStream, streamObj);
        }
        return STREAM_ROUTE_LEGACY;
    }

    bool known = false;
    bool stored = store_stream_route(route, false, false, true, site, &known);
    if (!stored && buffer_log_once(site, route.stream_obj, "route-table-full", route.id)) {
        diag_log("★ STREAM %s route table full; use current stream id=%d\n",
                 site, route.id);
    }
    if (stored && !known && buffer_log_once("STREAM", route.stream_obj,
                                            "runtime-recovery", route.id, route.format)) {
        diag_log("★ STREAM_RUNTIME_RECOVERY %s obj=%p hal=%p id=%d %ux%u fmt=0x%x usage=0x%llx analysis=%d\n",
                 site, route.stream_obj, route.hal_stream, route.id,
                 route.width, route.height, route.format,
                 (unsigned long long)route.usage, (int)route.analysis_candidate);
    }
    if (!replaceable_stream_format(route.format)) {
        if (buffer_log_once(site, route.stream_obj, "stream-format-skip",
                            route.id, route.format)) {
            diag_log("★ STREAM %s skip id=%d fmt=0x%x (not replaceable)\n",
                     site, route.id, route.format);
        }
        return STREAM_ROUTE_REJECT;
    }
    return STREAM_ROUTE_ALLOW;
}

static void record_configured_stream(void* streamObj, void* halStream,
                                     bool configured, const char* site) {
    StreamRouteInfo route;
    if (!fill_stream_route(halStream, streamObj, route)) {
        diag_log("★ %s unable to resolve stream obj=%p hal=%p\n", site, streamObj, halStream);
        return;
    }
    store_stream_route(route, true, configured, false, nullptr);
    diag_log("★ %s obj=%p hal=%p id=%d type=%d %ux%u fmt=0x%x usage=0x%llx configured=%d analysis=%d\n",
             site, route.stream_obj, route.hal_stream, route.id, route.stream_type,
             route.width, route.height, route.format,
             (unsigned long long)route.usage, (int)route.configured,
             (int)route.analysis_candidate);
}

// 仅读取 Camera3Stream getter 与既有 camera_stream 前缀，不写配置字段。
// before/after 必须夹住原 finishConfiguration，才能区分原函数内部与外部变化。
struct ConfigFormatUsageState {
    bool streamValid;
    int id;
    int streamFormat;
    uint64_t streamUsage;
    bool halPresent;
    int halFormat;
    uint32_t halUsage;
};

static ConfigFormatUsageState capture_config_format_usage(
        void* streamObj, const void* halStream) {
    ConfigFormatUsageState out = {};
    out.id = -1;
    out.streamFormat = -1;
    out.halFormat = -1;
    StreamRouteInfo route = {};
    out.streamValid = fill_stream_route(halStream, streamObj, route);
    out.id = route.id;
    out.streamFormat = route.format;
    out.streamUsage = route.usage;
    if (halStream) {
        const auto* hal = (const CameraStreamPrefix*)halStream;
        out.halPresent = true;
        out.halFormat = hal->format;
        out.halUsage = hal->usage;
    }
    return out;
}

typedef void* (*start_configuration_t)(void* self);
typedef int32_t (*finish_configuration_t)(void* self, void* streamReconfigured);

extern "C" void* hook_startConfiguration(void* self) {
    start_configuration_t orig = (start_configuration_t)g_slot_cfg_start.orig_fn;
    int64_t beginUs = now_us();
    void* halStream = orig ? orig(self) : nullptr;
    int64_t endUs = now_us();
    ConfigFormatUsageState state = capture_config_format_usage(self, halStream);
    diag_log("★ CFG_ORIGINAL_START obj=%p hal=%p origNull=%d endUs=%lld durationUs=%lld "
             "streamValid=%d id=%d streamFmt=0x%x streamUsage=0x%llx "
             "halPresent=%d halFmt=0x%x halUsage=0x%x\n",
             self, halStream, (int)(orig == nullptr), (long long)endUs,
             (long long)(endUs - beginUs), (int)state.streamValid, state.id,
             state.streamFormat, (unsigned long long)state.streamUsage,
             (int)state.halPresent, state.halFormat, state.halUsage);
    if (halStream) record_configured_stream(self, halStream, false, "CFG_STREAM_START");
    return halStream;
}

extern "C" int32_t hook_finishConfiguration(void* self, void* streamReconfigured) {
    finish_configuration_t orig = (finish_configuration_t)g_slot_cfg_finish.orig_fn;
    if (!orig) return -1;
    StreamRouteInfo old = {};
    void* halStream = nullptr;
    if (find_stream_route(nullptr, self, old)) halStream = (void*)old.hal_stream;
    ConfigFormatUsageState before = capture_config_format_usage(self, halStream);
    int64_t beginUs = now_us();
    int32_t result = orig(self, streamReconfigured);
    int64_t endUs = now_us();
    ConfigFormatUsageState after = capture_config_format_usage(self, halStream);
    diag_log("★ CFG_ORIGINAL_FINISH obj=%p hal=%p result=%d endUs=%lld durationUs=%lld "
             "id=%d beforeFmt=0x%x beforeUsage=0x%llx beforeHalFmt=0x%x beforeHalUsage=0x%x "
             "afterFmt=0x%x afterUsage=0x%llx afterHalFmt=0x%x afterHalUsage=0x%x\n",
             self, halStream, result, (long long)endUs, (long long)(endUs - beginUs),
             after.id, before.streamFormat, (unsigned long long)before.streamUsage,
             before.halFormat, before.halUsage, after.streamFormat,
             (unsigned long long)after.streamUsage, after.halFormat, after.halUsage);
    record_configured_stream(self, halStream, result == 0,
                             result == 0 ? "CFG_STREAM_READY" : "CFG_STREAM_FAILED");
    return result;
}

// ─── Android 16 AIDL configureStreams：目标预览线性协商 ──────────────────
// 只修改 HAL 调用前的目标请求。HAL 拒绝时恢复保存的格式、override 和 mUsage，
// 再用原请求调用一次；绝不把 HAL 已返回的 UBWC 格式直接改写成线性格式。
typedef int32_t (*aidl_configure_streams_t)(
        void* self, const void* sessionParams,
        CameraStreamConfigurationPrefix* config,
        const void* bufferSizes, int64_t logId);

struct AidlLinearRequestState {
    CameraStreamPrefix* hal = nullptr;
    void* obj = nullptr;
    int id = -1;
    int savedFormat = 0;
    uint64_t savedUsage = 0;
    bool savedFormatOverridden = false;
    bool changed = false;
};

static bool aidl_linear_symbols_ready() {
    return g_stream_cast && g_stream_getId && g_stream_getFormat &&
           g_stream_getWidth && g_stream_getHeight && g_stream_getUsage &&
           g_stream_getOriginalFormat && g_stream_isFormatOverridden &&
           g_stream_setFormatOverride && g_stream_setUsage;
}

static void log_aidl_config_streams(CameraStreamConfigurationPrefix* config,
                                    const char* site, int32_t result) {
    if (!config || !config->streams || config->num_streams == 0 ||
        config->num_streams > 64 || !g_stream_cast || !g_stream_getId ||
        !g_stream_getFormat || !g_stream_getUsage) return;
    for (uint32_t i = 0; i < config->num_streams; i++) {
        CameraStreamPrefix* hal = config->streams[i];
        if (!hal) continue;
        void* obj = g_stream_cast(hal);
        if (!obj) continue;
        int originalFormat = g_stream_getOriginalFormat ?
                g_stream_getOriginalFormat(obj) : -1;
        bool overridden = g_stream_isFormatOverridden ?
                g_stream_isFormatOverridden(obj) : false;
        diag_log("★ AIDL_CFG_%s result=%d index=%u id=%d type=%d %ux%u "
                 "fmt=0x%x originalFmt=0x%x usage=0x%llx maxBuffers=%u "
                 "overridden=%d linearLayoutCheck=%d\n",
                 site, result, i, g_stream_getId(obj), hal->stream_type,
                 hal->width, hal->height, hal->format, originalFormat,
                 (unsigned long long)g_stream_getUsage(obj), hal->max_buffers,
                 (int)overridden, (int)is_rgba_layout_check_required(obj));
    }
}

static bool prepare_aidl_linear_request(CameraStreamConfigurationPrefix* config,
                                        AidlLinearRequestState& target) {
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled ||
        !aidl_linear_symbols_ready() || !config || !config->streams ||
        config->num_streams == 0 || config->num_streams > 64) return false;

    int previewCount = 0;
    int analysisCount = 0;
    int jpegCount = 0;
    int outputCount = 0;
    bool hasVideo = false;
    bool invalidIdentity = false;
    CameraStreamPrefix* candidateHal = nullptr;
    void* candidateObj = nullptr;

    for (uint32_t i = 0; i < config->num_streams; i++) {
        CameraStreamPrefix* hal = config->streams[i];
        if (!hal) { invalidIdentity = true; continue; }
        void* obj = g_stream_cast(hal);
        if (!obj) { invalidIdentity = true; continue; }
        uint64_t usage = g_stream_getUsage(obj);
        int originalFormat = g_stream_getOriginalFormat(obj);
        if ((usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) != 0) hasVideo = true;
        if (hal->stream_type != 0) continue;
        outputCount++;
        if (originalFormat == AHARDWAREBUFFER_FORMAT_BLOB ||
            hal->format == AHARDWAREBUFFER_FORMAT_BLOB) jpegCount++;

        if (originalFormat == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 &&
            (usage & 0x3ULL) != 0) {
            analysisCount++;
        }
        if (originalFormat == AHARDWAREBUFFER_FORMAT_IMPLEMENTATION_DEFINED &&
            (usage & GRALLOC_USAGE_HW_TEXTURE) != 0 &&
            (usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) == 0 &&
            (usage & 0x3ULL) == 0) {
            previewCount++;
            candidateHal = hal;
            candidateObj = obj;
        }
    }

    // 无 Analysis 时只扩展覆盖真机日志中的“单预览 + JPEG”首轮；出现其他输出
    // 流仍保持原请求。带 Analysis 的既有第三方路径不变。
    bool jpegCompanionOnly = analysisCount == 0 && jpegCount > 0 &&
                             outputCount == previewCount + jpegCount;
    const char* selectMode = analysisCount > 0 ? "analysis" :
                             jpegCompanionOnly ? "jpeg_companion" : "excluded";
    diag_log("★ AIDL_LINEAR_SELECT streams=%u preview=%d analysis=%d jpeg=%d video=%d "
             "invalidIdentity=%d enabled=%d mode=%s\n",
             config->num_streams, previewCount, analysisCount, jpegCount, (int)hasVideo,
             (int)invalidIdentity, (int)(g_shm && g_shm->enabled), selectMode);

    // 必须有且只有一个 GPU PRIV 预览，并有 CPU Analysis 或严格 JPEG 伴随组合；
    // 视频、身份不完整和多预览均不介入。
    if (invalidIdentity || hasVideo || (analysisCount == 0 && !jpegCompanionOnly) ||
        previewCount != 1 || !candidateHal || !candidateObj) return false;

    target.hal = candidateHal;
    target.obj = candidateObj;
    target.id = g_stream_getId(candidateObj);
    target.savedFormat = candidateHal->format;
    target.savedUsage = g_stream_getUsage(candidateObj);
    target.savedFormatOverridden = g_stream_isFormatOverridden(candidateObj);

    uint64_t requestedUsage =
            (target.savedUsage & ~QCOM_USAGE_PRIVATE_ALLOC_UBWC) |
            GRALLOC_USAGE_SW_WRITE_OFTEN;
    // PKR110 真机已明确以 -EINVAL 拒绝 RGBA 预览。改用与既有 Analysis
    // 写出相同的 YUV_420_888，HAL 若接受即可复用已验证的 NV12/NV21 路径。
    candidateHal->format = AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420;
    g_stream_setFormatOverride(candidateObj, false);
    g_stream_setUsage(candidateObj, requestedUsage);
    target.changed = true;

    diag_log("★ AIDL_LINEAR_TRY id=%d %ux%u savedFmt=0x%x savedUsage=0x%llx "
             "savedOverride=%d requestFmt=0x23 requestUsage=0x%llx\n",
             target.id, candidateHal->width, candidateHal->height,
             target.savedFormat, (unsigned long long)target.savedUsage,
             (int)target.savedFormatOverridden,
             (unsigned long long)requestedUsage);
    return true;
}

static bool is_aidl_linear_return_format(int format) {
    return format == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 ||
           format == AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM;
}

extern "C" int32_t hook_aidlConfigureStreams(
        void* self, const void* sessionParams,
        CameraStreamConfigurationPrefix* config,
        const void* bufferSizes, int64_t logId) {
    aidl_configure_streams_t orig =
            (aidl_configure_streams_t)g_slot_cfg_aidl.orig_fn;
    if (!orig) return -1;

    record_aidl_buffer_sizes(config, bufferSizes);
    AidlLinearRequestState target;
    bool attempted = prepare_aidl_linear_request(config, target);
    log_aidl_config_streams(config, "REQUEST", 0);

    int64_t beginUs = now_us();
    int32_t firstResult = orig(self, sessionParams, config, bufferSizes, logId);
    int32_t result = firstResult;
    int originalCalls = 1;

    if (attempted && firstResult != 0) {
        diag_log("★ AIDL_LINEAR_REJECT id=%d firstResult=%d; restore original request\n",
                 target.id, firstResult);
        target.hal->format = target.savedFormat;
        g_stream_setFormatOverride(target.obj, target.savedFormatOverridden);
        g_stream_setUsage(target.obj, target.savedUsage);
        log_aidl_config_streams(config, "RESTORED", firstResult);
        result = orig(self, sessionParams, config, bufferSizes, logId);
        originalCalls++;
    }

    if (target.obj) {
        bool linearReturned = result == 0 &&
                is_aidl_linear_return_format(target.hal->format);
        set_rgba_layout_check_required(target.obj, linearReturned);
        if (attempted && linearReturned) {
            // mOriginalFormat 仍为 PRIV。保留“最终格式由 PRIV 覆盖而来”的语义，
            // 使 VCam 关闭后的下一次原配置自动恢复 originalFormat 请求。
            g_stream_setFormatOverride(target.obj, true);
        }
        diag_log("★ AIDL_LINEAR_RESULT id=%d attempted=%d firstResult=%d result=%d "
                 "originalCalls=%d finalFmt=0x%x finalUsage=0x%llx linearLayoutCheck=%d "
                 "durationUs=%lld\n",
                 target.id, (int)attempted, firstResult, result, originalCalls,
                 target.hal->format,
                 (unsigned long long)g_stream_getUsage(target.obj),
                 (int)linearReturned, (long long)(now_us() - beginUs));
    } else {
        diag_log("★ AIDL_CFG_ORIGINAL result=%d firstResult=%d originalCalls=1 durationUs=%lld\n",
                 result, firstResult, (long long)(now_us() - beginUs));
    }

    // 已标记流在后续禁用或重新配置时也必须按实际返回更新，不能保留陈旧标记。
    if (config && config->streams && config->num_streams <= 64 && g_stream_cast) {
        for (uint32_t i = 0; i < config->num_streams; i++) {
            CameraStreamPrefix* hal = config->streams[i];
            void* obj = hal ? g_stream_cast(hal) : nullptr;
            if (obj && is_rgba_layout_check_required(obj)) {
                set_rgba_layout_check_required(obj,
                        result == 0 && is_aidl_linear_return_format(hal->format));
            }
        }
    }
    log_aidl_config_streams(config, "RETURN", result);
    return result;
}

// AHardwareBuffer_lock* 与 GraphicBuffer::lockAsync* 在 AOSP 中会接管并关闭
// 传入的 fence。相机框架随后还要把原 release fence 交给 BufferQueue，因此锁只能
// 消费 dup 副本；dup 失败时宁可保留原帧，也不能跳过等待或损坏原 fd。
static int dup_fence_for_lock(int fenceFd) {
    if (fenceFd < 0) return -1;
    return fcntl(fenceFd, F_DUPFD_CLOEXEC, 0);
}

// ─── 源帧读取与格式转换 ─────────────────────────────────────────────────
struct SourceFrame {
    const uint8_t* data;
    int width;
    int height;
    int format;
    bool mirror;
    int rotation;
    uint32_t seq;
    int color_standard;
    int color_range;
};

// 每个 cameraserver 工作线程持有独立的双存储：scratch 只接收尚未验证的复制，
// snapshot 始终保留最后一张完整帧。验证成功后交换两者，正在改写的半帧绝不会
// 覆盖 snapshot。这样发布中的短暂奇数窗口可以复用旧完整帧，而不是透出真实相机。
struct SourceSnapshotStorage {
    uint8_t* data = nullptr;
    size_t capacity = 0;
    ~SourceSnapshotStorage() { free(data); }
};
static thread_local SourceSnapshotStorage tl_source_snapshot;
static thread_local SourceSnapshotStorage tl_source_scratch;
static thread_local SourceFrame tl_last_complete_source = {};
static thread_local const VCamShm* tl_last_complete_owner = nullptr;
static thread_local uint32_t tl_last_complete_generation = 0;
static thread_local SourceSnapshotStorage tl_reuse_snapshot;

// 跨 cameraserver 工作线程共享同一代最后完整帧。每个新序号最多由一个线程复制到
// 全局快照；其他线程在发布窗口复制到自己的复用存储，读写不会互相覆盖。
static pthread_mutex_t g_complete_source_mutex = PTHREAD_MUTEX_INITIALIZER;
static SourceSnapshotStorage g_complete_source;
static SourceFrame g_complete_source_frame = {};
static const VCamShm* g_complete_source_owner = nullptr;
static uint32_t g_complete_source_generation = 0;

static int normalize_rotation(int rotation);

enum SnapshotFailure {
    SNAPSHOT_OK = 0,
    SNAPSHOT_NO_SHM,
    SNAPSHOT_BAD_MAGIC,
    SNAPSHOT_DISABLED,
    SNAPSHOT_NOT_READY,
    SNAPSHOT_BAD_DIMENSIONS,
    SNAPSHOT_BAD_FORMAT,
    SNAPSHOT_CAPACITY,
    SNAPSHOT_ALLOCATION,
    SNAPSHOT_STATE_CHANGED,
    SNAPSHOT_UNSTABLE_SEQUENCE,
};

static const char* snapshot_failure_name(SnapshotFailure failure) {
    switch (failure) {
        case SNAPSHOT_OK: return "OK";
        case SNAPSHOT_NO_SHM: return "NO_SHM";
        case SNAPSHOT_BAD_MAGIC: return "BAD_MAGIC";
        case SNAPSHOT_DISABLED: return "DISABLED";
        case SNAPSHOT_NOT_READY: return "NOT_READY";
        case SNAPSHOT_BAD_DIMENSIONS: return "BAD_DIMENSIONS";
        case SNAPSHOT_BAD_FORMAT: return "BAD_FORMAT";
        case SNAPSHOT_CAPACITY: return "CAPACITY";
        case SNAPSHOT_ALLOCATION: return "ALLOCATION";
        case SNAPSHOT_STATE_CHANGED: return "STATE_CHANGED_AFTER_COPY";
        case SNAPSHOT_UNSTABLE_SEQUENCE: return "UNSTABLE_SEQUENCE";
        default: return "UNKNOWN";
    }
}

static inline bool sequence_newer(uint32_t current, uint32_t previous) {
    return current != previous && (uint32_t)(current - previous) < 0x80000000u;
}

static bool copy_source_to_storage(SourceSnapshotStorage& storage,
                                   const SourceFrame& source, SourceFrame& out) {
    size_t pixels = (size_t)source.width * (size_t)source.height;
    size_t needed = source.format == VCAM_FMT_RGBA ? pixels * 4 :
                    source.format == VCAM_FMT_NV12 ? pixels * 3 / 2 : 0;
    if (needed == 0) return false;
    if (needed > storage.capacity) {
        void* resized = realloc(storage.data, needed);
        if (!resized) return false;
        storage.data = (uint8_t*)resized;
        storage.capacity = needed;
    }
    memcpy(storage.data, source.data, needed);
    out = source;
    out.data = storage.data;
    return true;
}

static void publish_complete_source(const SourceFrame& source,
                                    const VCamShm* owner, uint32_t generation) {
    pthread_mutex_lock(&g_complete_source_mutex);
    bool sameGeneration = g_complete_source_owner == owner &&
                          g_complete_source_generation == generation;
    bool newer = !sameGeneration || g_complete_source_frame.seq == 0 ||
                 sequence_newer(source.seq, g_complete_source_frame.seq);
    // 清帧或换视频与复制交错时，旧代快照不得进入新代全局缓存。
    if (newer && g_shm == owner && g_shm->magic == VCAM_MAGIC &&
        __atomic_load_n(&g_shm->generation, __ATOMIC_ACQUIRE) == generation) {
        SourceFrame published = {};
        if (copy_source_to_storage(g_complete_source, source, published)) {
            g_complete_source_frame = published;
            g_complete_source_owner = owner;
            g_complete_source_generation = generation;
        }
    }
    pthread_mutex_unlock(&g_complete_source_mutex);
}

static bool reuse_last_complete_source(SourceFrame& out) {
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled) return false;
    uint32_t currentSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
    uint32_t generation = __atomic_load_n(&g_shm->generation, __ATOMIC_ACQUIRE);
    if (currentSeq == 0) return false;

    if (tl_last_complete_owner == g_shm && tl_last_complete_source.data &&
        tl_last_complete_source.seq != 0 && generation == tl_last_complete_generation &&
        sequence_newer(currentSeq, tl_last_complete_source.seq)) {
        out = tl_last_complete_source;
        return true;
    }

    pthread_mutex_lock(&g_complete_source_mutex);
    bool available = g_complete_source_owner == g_shm &&
                     g_complete_source_generation == generation &&
                     g_complete_source_frame.data && g_complete_source_frame.seq != 0 &&
                     sequence_newer(currentSeq, g_complete_source_frame.seq);
    bool copied = available && copy_source_to_storage(
            tl_reuse_snapshot, g_complete_source_frame, out);
    if (copied) {
        tl_last_complete_source = out;
        tl_last_complete_owner = g_shm;
        tl_last_complete_generation = generation;
    }
    pthread_mutex_unlock(&g_complete_source_mutex);
    return copied;
}

// allowLastComplete=false 保留严格 seqlock 读取语义，供诊断和主机测试使用。
// 生产替换路径设为 true，但只有序号前进且 generation 不变才能复用完整缓存。
static bool snapshot_source(SourceFrame& out, SnapshotFailure* failure = nullptr,
                            bool allowLastComplete = false,
                            bool* usedLastComplete = nullptr) {
    out = {};
    if (failure) *failure = SNAPSHOT_OK;
    if (usedLastComplete) *usedLastComplete = false;
    auto fail = [&](SnapshotFailure reason) {
        if (allowLastComplete &&
            (reason == SNAPSHOT_NOT_READY || reason == SNAPSHOT_UNSTABLE_SEQUENCE) &&
            reuse_last_complete_source(out)) {
            if (failure) *failure = SNAPSHOT_OK;
            if (usedLastComplete) *usedLastComplete = true;
            return true;
        }
        if (failure) *failure = reason;
        return false;
    };
    for (int attempt = 0; attempt < 3; attempt++) {
        if (!g_shm) return fail(SNAPSHOT_NO_SHM);
        if (g_shm->magic != VCAM_MAGIC) return fail(SNAPSHOT_BAD_MAGIC);
        if (!g_shm->enabled) return fail(SNAPSHOT_DISABLED);
        uint32_t beginSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        if (beginSeq == 0 || (beginSeq & 1u)) return fail(SNAPSHOT_NOT_READY);
        uint32_t beginGeneration = __atomic_load_n(&g_shm->generation, __ATOMIC_ACQUIRE);

        SourceFrame candidate = {};
        candidate.width = g_shm->width;
        candidate.height = g_shm->height;
        candidate.format = g_shm->format;
        candidate.mirror = g_shm->mirror != 0;
        candidate.rotation = normalize_rotation(g_shm->rotation);
        candidate.color_standard = g_shm->color_standard;
        candidate.color_range = g_shm->color_range;
        if (candidate.color_standard != VCAM_COLOR_STANDARD_BT709 &&
            candidate.color_standard != VCAM_COLOR_STANDARD_BT601_PAL &&
            candidate.color_standard != VCAM_COLOR_STANDARD_BT601_NTSC &&
            candidate.color_standard != VCAM_COLOR_STANDARD_BT2020) {
            candidate.color_standard = VCAM_COLOR_STANDARD_UNKNOWN;
        }
        if (candidate.color_range != VCAM_COLOR_RANGE_LIMITED &&
            candidate.color_range != VCAM_COLOR_RANGE_FULL) {
            candidate.color_range = VCAM_COLOR_RANGE_UNKNOWN;
        }
        if (candidate.width <= 0 || candidate.height <= 0 ||
            candidate.width > 16384 || candidate.height > 16384 ||
            (candidate.width & 1) || (candidate.height & 1)) {
            return fail(SNAPSHOT_BAD_DIMENSIONS);
        }

        size_t pixels = (size_t)candidate.width * (size_t)candidate.height;
        size_t needed = candidate.format == VCAM_FMT_RGBA ? pixels * 4 :
                        candidate.format == VCAM_FMT_NV12 ? pixels * 3 / 2 : 0;
        if (needed == 0) return fail(SNAPSHOT_BAD_FORMAT);
        if (g_shm_size < 512 || needed > g_shm_size - 512) {
            return fail(SNAPSHOT_CAPACITY);
        }

        if (needed > tl_source_scratch.capacity) {
            void* resized = realloc(tl_source_scratch.data, needed);
            if (!resized) return fail(SNAPSHOT_ALLOCATION);
            tl_source_scratch.data = (uint8_t*)resized;
            tl_source_scratch.capacity = needed;
        }
        memcpy(tl_source_scratch.data, g_shm->frame, needed);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t endSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        if (beginSeq != endSeq) continue;
        if (g_shm->magic != VCAM_MAGIC || !g_shm->enabled ||
            beginGeneration != __atomic_load_n(&g_shm->generation, __ATOMIC_ACQUIRE)) {
            return fail(SNAPSHOT_STATE_CHANGED);
        }

        uint8_t* previousData = tl_source_snapshot.data;
        size_t previousCapacity = tl_source_snapshot.capacity;
        tl_source_snapshot.data = tl_source_scratch.data;
        tl_source_snapshot.capacity = tl_source_scratch.capacity;
        tl_source_scratch.data = previousData;
        tl_source_scratch.capacity = previousCapacity;

        candidate.data = tl_source_snapshot.data;
        candidate.seq = beginSeq;
        tl_last_complete_source = candidate;
        tl_last_complete_owner = g_shm;
        tl_last_complete_generation = beginGeneration;
        publish_complete_source(candidate, g_shm, beginGeneration);
        out = candidate;
        return true;
    }
    return fail(SNAPSHOT_UNSTABLE_SEQUENCE);
}

// 目标流尺寸由 App 决定，不能改变。旋转后的源画面按目标宽高比居中裁切，
// 再把整个裁切区域缩放到目标 Buffer（aspect-fill / center-crop）。这里不做
// aspect-fit，不填黑，也不复制边缘像素。镜像在旋转后的显示 X 方向独立应用。
static int normalize_rotation(int rotation) {
    int normalized = rotation % 360;
    if (normalized < 0) normalized += 360;
    return normalized == 90 || normalized == 180 || normalized == 270 ? normalized : 0;
}

struct ScaleGeometry {
    int cropX;
    int cropY;
    int cropW;
    int cropH;
    int orientedW;
    int orientedH;
    int rotation;
    bool mirror;
};

static ScaleGeometry make_scale_geometry(const SourceFrame& src, int dstW, int dstH) {
    ScaleGeometry out = {};
    out.rotation = normalize_rotation(src.rotation);
    out.mirror = src.mirror;
    bool swap = out.rotation == 90 || out.rotation == 270;
    out.orientedW = swap ? src.height : src.width;
    out.orientedH = swap ? src.width : src.height;
    if (out.orientedW <= 0 || out.orientedH <= 0 || dstW <= 0 || dstH <= 0) return out;

    // 与参考反汇编控制流一致：源较窄时裁上下，源较宽时裁左右。
    // 全部使用 64 位中间值，避免高分辨率宽高的乘法溢出。
    if ((int64_t)out.orientedW * dstH <= (int64_t)dstW * out.orientedH) {
        out.cropW = out.orientedW;
        out.cropH = (int)((int64_t)out.orientedW * dstH / dstW);
        out.cropX = 0;
        out.cropY = (out.orientedH - out.cropH) / 2;
    } else {
        out.cropW = (int)((int64_t)out.orientedH * dstW / dstH);
        out.cropH = out.orientedH;
        out.cropX = (out.orientedW - out.cropW) / 2;
        out.cropY = 0;
    }
    if (out.cropW < 1) out.cropW = 1;
    if (out.cropH < 1) out.cropH = 1;
    if (out.cropW > out.orientedW) out.cropW = out.orientedW;
    if (out.cropH > out.orientedH) out.cropH = out.orientedH;
    return out;
}

// 0/180 时 X 映射是源 X，90/270 时是源 Y。目标每个像素都有源坐标，
// -1 只保留给非法参数防御，不再表示黑边。
static inline int scale_x(const ScaleGeometry& g, int x, int dstWidth) {
    if (x < 0 || x >= dstWidth || dstWidth <= 0 || g.cropW <= 0) return -1;
    int rel = (int)((int64_t)x * g.cropW / dstWidth);
    if (g.mirror) rel = g.cropW - 1 - rel;
    if (rel < 0) rel = 0;
    if (rel >= g.cropW) rel = g.cropW - 1;
    int orientedX = g.cropX + rel;
    return g.rotation == 0 || g.rotation == 270 ? orientedX : g.orientedW - 1 - orientedX;
}

// 0/180 时 Y 映射是源 Y，90/270 时是源 X。
static inline int scale_y(const ScaleGeometry& g, int y, int dstHeight) {
    if (y < 0 || y >= dstHeight || dstHeight <= 0 || g.cropH <= 0) return -1;
    int rel = (int)((int64_t)y * g.cropH / dstHeight);
    if (rel < 0) rel = 0;
    if (rel >= g.cropH) rel = g.cropH - 1;
    int orientedY = g.cropY + rel;
    return g.rotation == 0 || g.rotation == 90 ? orientedY : g.orientedH - 1 - orientedY;
}

static inline void source_coordinates(const ScaleGeometry& g, int mappedX, int mappedY,
                                      int& sx, int& sy) {
    if (g.rotation == 90 || g.rotation == 270) {
        sx = mappedY;
        sy = mappedX;
    } else {
        sx = mappedX;
        sy = mappedY;
    }
}

static int* make_x_map(const ScaleGeometry& g, int dstWidth) {
    if (dstWidth <= 0 || dstWidth > 16384) return nullptr;
    int* map = (int*)malloc((size_t)dstWidth * sizeof(int));
    if (!map) return nullptr;
    for (int x = 0; x < dstWidth; x++) map[x] = scale_x(g, x, dstWidth);
    return map;
}

static inline uint8_t clamp_byte(int v) {
    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

static inline void read_source_rgba(const SourceFrame& src, int sx, int sy,
                                    uint8_t& r, uint8_t& g, uint8_t& b) {
    if (src.format == VCAM_FMT_RGBA) {
        const uint8_t* p = src.data + ((size_t)sy * src.width + sx) * 4;
        r = p[0]; g = p[1]; b = p[2];
        return;
    }
    const uint8_t* yPlane = src.data;
    const uint8_t* uvPlane = src.data + (size_t)src.width * src.height;
    int yv = yPlane[(size_t)sy * src.width + sx];
    size_t uv = (size_t)(sy / 2) * src.width + (sx / 2) * 2;
    int u = (int)uvPlane[uv] - 128;
    int v = (int)uvPlane[uv + 1] - 128;

    // 8 位定点系数，scale=256。有限范围的 Y 使用 16..235、UV 使用
    // 16..240，因此不能把全范围 JPEG 公式直接套到视频 NV12 上。
    const bool limited = src.color_range != VCAM_COLOR_RANGE_FULL;
    int yScale = limited ? 298 : 256;
    int rv, gu, gv, bu;
    switch (src.color_standard) {
        case VCAM_COLOR_STANDARD_BT709:
            rv = limited ? 459 : 403;
            gu = limited ? 55 : 48;
            gv = limited ? 136 : 120;
            bu = limited ? 541 : 475;
            break;
        case VCAM_COLOR_STANDARD_BT2020:
            rv = limited ? 430 : 378;
            gu = limited ? 48 : 42;
            gv = limited ? 166 : 146;
            bu = limited ? 548 : 482;
            break;
        case VCAM_COLOR_STANDARD_BT601_PAL:
        case VCAM_COLOR_STANDARD_BT601_NTSC:
        case VCAM_COLOR_STANDARD_UNKNOWN:
        default:
            rv = limited ? 409 : 359;
            gu = limited ? 100 : 88;
            gv = limited ? 208 : 183;
            bu = limited ? 516 : 454;
            break;
    }
    int luma = yScale * (yv - (limited ? 16 : 0));
    r = clamp_byte((luma + rv * v + 128) >> 8);
    g = clamp_byte((luma - gu * u - gv * v + 128) >> 8);
    b = clamp_byte((luma + bu * u + 128) >> 8);
}

static inline uint8_t read_source_luma(const SourceFrame& src, int sx, int sy) {
    if (src.format == VCAM_FMT_NV12) {
        return src.data[(size_t)sy * src.width + sx];
    }
    uint8_t r, g, b;
    read_source_rgba(src, sx, sy, r, g, b);
    return clamp_byte((77 * r + 150 * g + 29 * b) >> 8);
}

static inline void read_source_chroma(const SourceFrame& src, int sx, int sy,
                                      uint8_t& u, uint8_t& v) {
    if (src.format == VCAM_FMT_NV12) {
        const uint8_t* uvPlane = src.data + (size_t)src.width * src.height;
        size_t uv = (size_t)(sy / 2) * src.width + (sx / 2) * 2;
        u = uvPlane[uv];
        v = uvPlane[uv + 1];
        return;
    }
    uint8_t r, g, b;
    read_source_rgba(src, sx, sy, r, g, b);
    u = clamp_byte(((-43 * r - 85 * g + 128 * b) >> 8) + 128);
    v = clamp_byte(((128 * r - 107 * g - 21 * b) >> 8) + 128);
}

// 只解释已经取得的 plane 地址，不参与写入决策。两平面无法仅凭地址证明 UV 顺序，
// 因此明确标为当前写出器的 NV12 假设，不把诊断名称当成真机布局结论。
static const char* diagnose_yuv_layout(const AHBPlanes& planes) {
    if (planes.planeCount >= 3) {
        const AHBPlane& u = planes.planes[1];
        const AHBPlane& v = planes.planes[2];
        uintptr_t ua = (uintptr_t)u.data;
        uintptr_t va = (uintptr_t)v.data;
        if (u.data && v.data && u.pixelStride == 2 && v.pixelStride == 2 &&
            u.rowStride == v.rowStride) {
            if (va == ua + 1) return "NV12_U_THEN_V";
            if (ua == va + 1) return "NV21_V_THEN_U";
            return "INTERLEAVED_THREE_PLANE_OTHER";
        }
        if (u.data && v.data && u.pixelStride == 1 && v.pixelStride == 1) {
            return "PLANAR_U_V";
        }
        return "THREE_PLANE_OTHER";
    }
    if (planes.planeCount == 2) {
        return planes.planes[1].pixelStride == 2 ?
               "TWO_PLANE_NV12_WRITER_ASSUMPTION" : "TWO_PLANE_OTHER";
    }
    if (planes.planeCount == 1 && planes.planes[0].pixelStride == 4) {
        return "SINGLE_PLANE_RGBA";
    }
    return "UNSUPPORTED_OR_UNKNOWN";
}

// ─── RGBA 路径（含第三方 App 常见 NV12 源 → RGBA 目标）────────────────────
static bool replace_anwb_rgba(void* ahb, int bw, int bh, int bstride, int fenceFd,
                              const SourceFrame& src, bool requireLinearLayout) {
    if ((!requireLinearLayout && (!g_ahb_lock || bstride < bw)) ||
        (requireLinearLayout && !g_ahb_lockPlanes) || !g_ahb_unlock) {
        if (buffer_log_once("LOCK", ahb, "RGBA-precondition", bstride, bw)) {
            diag_log("★ RGBA_LOCK_PRECONDITION ahb=%p lock=%p lockPlanes=%p unlock=%p "
                     "stride=%d width=%d requireLinear=%d\n",
                     ahb, (void*)g_ahb_lock, (void*)g_ahb_lockPlanes,
                     (void*)g_ahb_unlock, bstride, bw, (int)requireLinearLayout);
        }
        return false;
    }
    auto unlock_buffer = [&]() { g_ahb_unlock(ahb, nullptr); };

    ScaleGeometry geometry = make_scale_geometry(src, bw, bh);
    int* xMap = make_x_map(geometry, bw);
    if (!xMap) {
        if (buffer_log_once("LOCK", ahb, "RGBA-xmap-allocation", bw, bh)) {
            diag_log("★ RGBA_XMAP_ALLOCATION_FAIL ahb=%p %dx%d\n", ahb, bw, bh);
        }
        return false;
    }

    void* data = nullptr;
    size_t rowStrideBytes = (size_t)bstride * 4;
    int lockFence = dup_fence_for_lock(fenceFd);
    int lockFenceErrno = (fenceFd >= 0 && lockFence < 0) ? errno : 0;
    int32_t lr = -1;

    if (requireLinearLayout) {
        AHBPlanes planes = {};
        lr = (fenceFd >= 0 && lockFence < 0) ? -1 :
                g_ahb_lockPlanes(ahb, AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN,
                                 lockFence, nullptr, &planes);
        bool validLayout = lr == 0 && planes.planeCount == 1 &&
                planes.planes[0].data && planes.planes[0].pixelStride == 4 &&
                planes.planes[0].rowStride >= (uint32_t)bw * 4 &&
                (planes.planes[0].rowStride & 3u) == 0;
        if (buffer_log_once("LOCK", ahb, "RGBA-linear-lock-result", lr,
                            (int)planes.planeCount, (int)validLayout)) {
            diag_log("★ RGBA_LINEAR_LOCK_RESULT ahb=%p r=%d planes=%u data=%p "
                     "pixelStride=%u rowStrideBytes=%u valid=%d fence=%d dupFd=%d dupErrno=%d\n",
                     ahb, lr, planes.planeCount, planes.planes[0].data,
                     planes.planes[0].pixelStride, planes.planes[0].rowStride,
                     (int)validLayout, fenceFd, lockFence, lockFenceErrno);
        }
        if (!validLayout) {
            if (lr == 0) unlock_buffer();
            free(xMap);
            return false;
        }
        data = planes.planes[0].data;
        rowStrideBytes = planes.planes[0].rowStride;
    } else {
        // 既有系统相机和普通 RGBA 路径保持原锁及写出方式。
        lr = (fenceFd >= 0 && lockFence < 0) ? -1 :
                g_ahb_lock(ahb, AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN,
                           lockFence, nullptr, &data);
        if (buffer_log_once("LOCK", ahb, "RGBA-lock-result", lr, bstride, lockFenceErrno)) {
            diag_log("★ RGBA_LOCK_RESULT ahb=%p r=%d data=%p fence=%d dupFd=%d dupErrno=%d stride=%d\n",
                     ahb, lr, data, fenceFd, lockFence, lockFenceErrno, bstride);
        }
        if (lr != 0 || !data) {
            free(xMap);
            return false;
        }
    }

    uint8_t* dst = (uint8_t*)data;
    bool directRgba = src.format == VCAM_FMT_RGBA && src.width == bw && src.height == bh &&
            rowStrideBytes == (size_t)bw * 4 && geometry.rotation == 0 &&
            !geometry.mirror && geometry.cropX == 0 && geometry.cropY == 0 &&
            geometry.cropW == bw && geometry.cropH == bh;
    if (directRgba) {
        memcpy(dst, src.data, (size_t)bw * bh * 4);
    } else {
        for (int y = 0; y < bh; y++) {
            int mappedY = scale_y(geometry, y, bh);
            uint8_t* dstRow = dst + (size_t)y * rowStrideBytes;
            for (int x = 0; x < bw; x++) {
                uint8_t* d = dstRow + (size_t)x * 4;
                if (mappedY < 0 || xMap[x] < 0) {
                    d[0] = 0; d[1] = 0; d[2] = 0; d[3] = 255;
                    continue;
                }
                int sx, sy;
                source_coordinates(geometry, xMap[x], mappedY, sx, sy);
                uint8_t r, g, b;
                read_source_rgba(src, sx, sy, r, g, b);
                d[0] = r; d[1] = g; d[2] = b; d[3] = 255;
            }
        }
    }

    free(xMap);
    unlock_buffer();
    return true;
}

// ─── YUV／私有格式路径：按每个平面的真实步长写入 ─────────────────────────
static bool replace_anwb_yuv(void* ahb, int bw, int bh, int fenceFd, int bfmt,
                             const SourceFrame& src) {
    if (!g_ahb_lockPlanes || !g_ahb_unlock || (bw & 1) || (bh & 1)) {
        if (buffer_log_once("LOCK", ahb, "YUV-precondition", bw, bh, bfmt)) {
            diag_log("★ YUV_LOCK_PRECONDITION ahb=%p lockPlanes=%p unlock=%p %dx%d fmt=0x%x\n",
                     ahb, (void*)g_ahb_lockPlanes, (void*)g_ahb_unlock, bw, bh, bfmt);
        }
        return false;
    }

    AHBPlanes planes = {};
    bool legacyLock = false;
    auto unlock_buffer = [&]() {
        if (legacyLock) g_gb_unlock(ahb);
        else g_ahb_unlock(ahb, nullptr);
    };

    int lockFence = dup_fence_for_lock(fenceFd);
    int lockFenceErrno = (fenceFd >= 0 && lockFence < 0) ? errno : 0;
    int32_t lr = (fenceFd >= 0 && lockFence < 0) ? -1 :
            g_ahb_lockPlanes(ahb, AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN,
                             lockFence, nullptr, &planes);
    int32_t ndkLockResult = lr;
    uint32_t ndkPlaneCount = planes.planeCount;

    // AHardwareBuffer_lockPlanes 不把 IMPLEMENTATION_DEFINED 当 YUV，常只返回
    // 一个线性 plane。只有明确的单平面 RGBA 可直接写；其他情况先正常解锁，
    // 再用同一 AHB 对应的 GraphicBuffer 取得真实 Y/Cb/Cr 地址。
    bool singlePlaneRgba = bfmt == AHARDWAREBUFFER_FORMAT_IMPLEMENTATION_DEFINED &&
            lr == 0 && planes.planeCount == 1 && planes.planes[0].pixelStride == 4 &&
            planes.planes[0].rowStride >= (uint32_t)bw * 4;
    bool needYcbcrFallback = lr != 0 ||
            (!singlePlaneRgba && planes.planeCount <= 1);
    if (buffer_log_once("LOCK", ahb, "YUV-ndk-result", lr, bfmt,
                        (int)planes.planeCount)) {
        diag_log("★ YUV_NDK_LOCK_RESULT ahb=%p r=%d planes=%u Y=%p ps=%u rs=%u "
                 "fmt=0x%x fence=%d dupFd=%d dupErrno=%d fallback=%d singleRgba=%d\n",
                 ahb, lr, planes.planeCount, planes.planes[0].data,
                 planes.planes[0].pixelStride, planes.planes[0].rowStride,
                 bfmt, fenceFd, lockFence, lockFenceErrno,
                 (int)needYcbcrFallback, (int)singlePlaneRgba);
    }
    if (lr == 0 && needYcbcrFallback) {
        unlock_buffer();
        planes = {};
    }
    if (needYcbcrFallback && g_gb_lockAsyncYCbCr && g_gb_unlock) {
        LegacyYcbcr ycbcr = {};
        int gbFence = dup_fence_for_lock(fenceFd);
        int gbFenceErrno = (fenceFd >= 0 && gbFence < 0) ? errno : 0;
        int32_t gr = (fenceFd >= 0 && gbFence < 0) ? -1 :
                g_gb_lockAsyncYCbCr(ahb, GRALLOC_USAGE_SW_WRITE_OFTEN,
                                    &ycbcr, gbFence);
        if (buffer_log_once("LOCK", ahb, "YUV-gb-result", gr, bfmt, gbFenceErrno)) {
            diag_log("★ GB_YCBCR_LOCK_RESULT ahb=%p r=%d ndkResult=%d ndkPlanes=%u "
                     "Y=%p Cb=%p Cr=%p ys=%zu cs=%zu step=%zu fence=%d dupFd=%d dupErrno=%d\n",
                     ahb, gr, ndkLockResult, ndkPlaneCount,
                     ycbcr.y, ycbcr.cb, ycbcr.cr, ycbcr.ystride, ycbcr.cstride,
                     ycbcr.chroma_step, fenceFd, gbFence, gbFenceErrno);
        }
        if (gr == 0) {
            if (!ycbcr.y || !ycbcr.cb || !ycbcr.cr || ycbcr.ystride < (size_t)bw ||
                ycbcr.cstride < (size_t)(bw / 2) || ycbcr.chroma_step == 0) {
                if (buffer_log_once("LOCK", ahb, "legacy-layout-invalid", bw, bh, bfmt)) {
                    diag_log("★ GB_YCBCR_LAYOUT_INVALID ahb=%p %dx%d Y=%p Cb=%p Cr=%p "
                             "ys=%zu cs=%zu step=%zu\n",
                             ahb, bw, bh, ycbcr.y, ycbcr.cb, ycbcr.cr,
                             ycbcr.ystride, ycbcr.cstride, ycbcr.chroma_step);
                }
                g_gb_unlock(ahb);
                lr = -1;
            } else {
                planes.planeCount = 3;
                planes.planes[0] = {ycbcr.y, 1, (uint32_t)ycbcr.ystride};
                planes.planes[1] = {ycbcr.cb, (uint32_t)ycbcr.chroma_step,
                                    (uint32_t)ycbcr.cstride};
                planes.planes[2] = {ycbcr.cr, (uint32_t)ycbcr.chroma_step,
                                    (uint32_t)ycbcr.cstride};
                legacyLock = true;
                lr = 0;
                if (buffer_log_once("LOCK", ahb, "legacy-YCbCr", bfmt)) {
                    diag_log("★ YCbCr fallback ahb=%p fmt=0x%x ys=%zu cs=%zu step=%zu\n",
                             ahb, bfmt, ycbcr.ystride, ycbcr.cstride, ycbcr.chroma_step);
                }
            }
        } else {
            lr = gr;
        }
    } else if (needYcbcrFallback) {
        if (buffer_log_once("LOCK", ahb, "legacy-symbols-missing", bfmt)) {
            diag_log("★ GB_YCBCR_UNAVAILABLE ahb=%p lock=%p unlock=%p ndkResult=%d ndkPlanes=%u\n",
                     ahb, (void*)g_gb_lockAsyncYCbCr, (void*)g_gb_unlock,
                     ndkLockResult, ndkPlaneCount);
        }
        lr = -1;
    }
    if (lr != 0) {
        if (buffer_log_once("LOCK", ahb, "YUV-lock-fail", lr)) {
            diag_log("★ YUV lock fail ahb=%p r=%d fence=%d fmt=0x%x ndkResult=%d ndkPlanes=%u\n",
                     ahb, lr, fenceFd, bfmt, ndkLockResult, ndkPlaneCount);
        }
        return false;
    }

    AHBPlane& yp = planes.planes[0];
    if (planes.planeCount < 1 || planes.planeCount > 4 || !yp.data ||
        yp.pixelStride == 0 || yp.rowStride < (uint32_t)bw * yp.pixelStride) {
        if (buffer_log_once("PLANES", ahb, "invalid-Y", (int)planes.planeCount, bw, bh)) {
            diag_log("★ invalid Y planes=%u %dx%d data=%p ps=%u rs=%u\n",
                     planes.planeCount, bw, bh, yp.data, yp.pixelStride, yp.rowStride);
        }
        unlock_buffer();
        return false;
    }

    uint8_t* dstY = (uint8_t*)yp.data;
    uint8_t* dstU = nullptr;
    uint8_t* dstV = nullptr;
    bool rgbaTarget = false;

    if (planes.planeCount >= 3) {
        AHBPlane& up = planes.planes[1];
        AHBPlane& vp = planes.planes[2];
        dstU = (uint8_t*)up.data;
        dstV = (uint8_t*)vp.data;
        if (!dstU || !dstV || up.pixelStride == 0 || vp.pixelStride == 0 ||
            up.rowStride < (uint32_t)(bw / 2) * up.pixelStride ||
            vp.rowStride < (uint32_t)(bw / 2) * vp.pixelStride) {
            if (buffer_log_once("PLANES", ahb, "invalid-UV", (int)planes.planeCount, bw, bh)) {
                diag_log("★ invalid UV %dx%d U=%p/%u/%u V=%p/%u/%u\n", bw, bh,
                         dstU, up.pixelStride, up.rowStride,
                         dstV, vp.pixelStride, vp.rowStride);
            }
            unlock_buffer();
            return false;
        }
    } else if (planes.planeCount == 2) {
        AHBPlane& uvp = planes.planes[1];
        dstU = (uint8_t*)uvp.data;
        if (!dstU || uvp.rowStride < (uint32_t)bw) {
            if (buffer_log_once("PLANES", ahb, "invalid-UV2", (int)planes.planeCount, bw, bh)) {
                diag_log("★ invalid two-plane UV %dx%d data=%p ps=%u rs=%u\n",
                         bw, bh, dstU, uvp.pixelStride, uvp.rowStride);
            }
            unlock_buffer();
            return false;
        }
    } else if (yp.pixelStride == 4 && yp.rowStride >= (uint32_t)bw * 4) {
        // 某些 IMPLEMENTATION_DEFINED Surface 实际以单平面 RGBA 返回。
        rgbaTarget = true;
    } else {
        if (buffer_log_once("PLANES", ahb, "unsupported-layout", (int)planes.planeCount, bw, bh)) {
            diag_log("★ unsupported layout planes=%u %dx%d Y(ps=%u rs=%u)\n",
                     planes.planeCount, bw, bh, yp.pixelStride, yp.rowStride);
        }
        unlock_buffer();
        return false;
    }

    ScaleGeometry geometry = make_scale_geometry(src, bw, bh);
    int* xMap = make_x_map(geometry, bw);
    if (!xMap) {
        if (buffer_log_once("PLANES", ahb, "YUV-xmap-allocation", bw, bh)) {
            diag_log("★ YUV_XMAP_ALLOCATION_FAIL ahb=%p %dx%d; unlock without target write\n",
                     ahb, bw, bh);
        }
        unlock_buffer();
        return false;
    }
    const bool directNv12 = src.format == VCAM_FMT_NV12 &&
            src.width == bw && src.height == bh && geometry.rotation == 0 &&
            !geometry.mirror && geometry.cropX == 0 && geometry.cropY == 0 &&
            geometry.cropW == bw && geometry.cropH == bh;
    const char* layoutName = diagnose_yuv_layout(planes);

    if (buffer_log_once("PLANES", ahb, "layout", (int)planes.planeCount, bw, bh)) {
        if (planes.planeCount >= 3) {
            const AHBPlane& up = planes.planes[1];
            const AHBPlane& vp = planes.planes[2];
            diag_log("★ BUFFER_LAYOUT planes=%u %dx%d layout=%s Y=%p ps=%u rs=%u "
                     "U=%p ps=%u rs=%u V=%p ps=%u rs=%u uvDelta=%lld crop=%d,%d %dx%d rotation=%d mirror=%d\n",
                     planes.planeCount, bw, bh, layoutName,
                     yp.data, yp.pixelStride, yp.rowStride,
                     up.data, up.pixelStride, up.rowStride,
                     vp.data, vp.pixelStride, vp.rowStride,
                     (long long)((uintptr_t)vp.data - (uintptr_t)up.data),
                     geometry.cropX, geometry.cropY, geometry.cropW, geometry.cropH,
                     geometry.rotation, (int)geometry.mirror);
        } else if (planes.planeCount == 2) {
            const AHBPlane& uvp = planes.planes[1];
            diag_log("★ BUFFER_LAYOUT planes=%u %dx%d layout=%s Y=%p ps=%u rs=%u "
                     "UV=%p ps=%u rs=%u crop=%d,%d %dx%d rotation=%d mirror=%d\n",
                     planes.planeCount, bw, bh, layoutName,
                     yp.data, yp.pixelStride, yp.rowStride,
                     uvp.data, uvp.pixelStride, uvp.rowStride,
                     geometry.cropX, geometry.cropY, geometry.cropW, geometry.cropH,
                     geometry.rotation, (int)geometry.mirror);
        } else {
            diag_log("★ BUFFER_LAYOUT planes=%u %dx%d layout=%s Y=%p ps=%u rs=%u "
                     "rgba=%d crop=%d,%d %dx%d rotation=%d mirror=%d\n",
                     planes.planeCount, bw, bh, layoutName,
                     yp.data, yp.pixelStride, yp.rowStride, (int)rgbaTarget,
                     geometry.cropX, geometry.cropY, geometry.cropW, geometry.cropH,
                     geometry.rotation, (int)geometry.mirror);
        }
    }

    if (rgbaTarget) {
        for (int y = 0; y < bh; y++) {
            int mappedY = scale_y(geometry, y, bh);
            uint8_t* row = dstY + (size_t)y * yp.rowStride;
            for (int x = 0; x < bw; x++) {
                uint8_t* d = row + (size_t)x * 4;
                if (mappedY < 0 || xMap[x] < 0) {
                    d[0] = 0; d[1] = 0; d[2] = 0; d[3] = 255;
                    continue;
                }
                int sx, sy;
                source_coordinates(geometry, xMap[x], mappedY, sx, sy);
                uint8_t r, g, b;
                read_source_rgba(src, sx, sy, r, g, b);
                d[0] = r; d[1] = g; d[2] = b; d[3] = 255;
            }
        }
        free(xMap);
        unlock_buffer();
        return true;
    }

    // Y 平面只读取亮度。无旋转、无镜像、无需裁切的 NV12 同尺寸帧按行复制；
    // 其余情况通过同一 center-crop 坐标映射还原源位置。
    for (int y = 0; y < bh; y++) {
        int mappedY = scale_y(geometry, y, bh);
        uint8_t* row = dstY + (size_t)y * yp.rowStride;
        if (directNv12 && yp.pixelStride == 1) {
            memcpy(row, src.data + (size_t)mappedY * src.width, (size_t)bw);
        } else {
            for (int x = 0; x < bw; x++) {
                uint8_t value = 16;
                if (mappedY >= 0 && xMap[x] >= 0) {
                    int sx, sy;
                    source_coordinates(geometry, xMap[x], mappedY, sx, sy);
                    value = read_source_luma(src, sx, sy);
                }
                row[(size_t)x * yp.pixelStride] = value;
            }
        }
    }

    // 色度平面。三平面路径直接写 U/V 各自地址，天然兼容 NV12、NV21 和 I420。
    if (planes.planeCount >= 3) {
        AHBPlane& up = planes.planes[1];
        AHBPlane& vp = planes.planes[2];
        const bool directInterleavedNv12 = directNv12 &&
                up.pixelStride == 2 && vp.pixelStride == 2 &&
                up.rowStride == vp.rowStride && dstV == dstU + 1;
        for (int y = 0; y < bh / 2; y++) {
            int mappedY = scale_y(geometry, y * 2, bh);
            uint8_t* uRow = dstU + (size_t)y * up.rowStride;
            uint8_t* vRow = dstV + (size_t)y * vp.rowStride;
            if (directInterleavedNv12) {
                memcpy(uRow, src.data + (size_t)src.width * src.height +
                       (size_t)(mappedY / 2) * src.width, (size_t)bw);
                continue;
            }
            for (int x = 0; x < bw / 2; x++) {
                uint8_t u = 128, v = 128;
                if (mappedY >= 0 && xMap[x * 2] >= 0) {
                    int sx, sy;
                    source_coordinates(geometry, xMap[x * 2], mappedY, sx, sy);
                    read_source_chroma(src, sx, sy, u, v);
                }
                uRow[(size_t)x * up.pixelStride] = u;
                vRow[(size_t)x * vp.pixelStride] = v;
            }
        }
    } else {
        // 两平面 Y + UV 按 NV12 交错写入。
        AHBPlane& uvp = planes.planes[1];
        for (int y = 0; y < bh / 2; y++) {
            int mappedY = scale_y(geometry, y * 2, bh);
            uint8_t* uvRow = dstU + (size_t)y * uvp.rowStride;
            if (directNv12 && uvp.pixelStride == 2) {
                memcpy(uvRow, src.data + (size_t)src.width * src.height +
                       (size_t)(mappedY / 2) * src.width, (size_t)bw);
                continue;
            }
            for (int x = 0; x < bw / 2; x++) {
                uint8_t u = 128, v = 128;
                if (mappedY >= 0 && xMap[x * 2] >= 0) {
                    int sx, sy;
                    source_coordinates(geometry, xMap[x * 2], mappedY, sx, sy);
                    read_source_chroma(src, sx, sy, u, v);
                }
                uvRow[x * 2] = u;
                uvRow[x * 2 + 1] = v;
            }
        }
    }

    free(xMap);
    unlock_buffer();
    return true;
}

// ─── JPEG BLOB：动态 libjpeg 真编码 + AOSP trailer ─────────────────────────
// 仅声明系统 libjpeg 的公开 ABI；不静态链接、不把参考工程符号当作本设备实现。
// jpeg_CreateCompress 会校验 JPEG_LIB_VERSION 和结构体大小，ABI 不符时失败关闭。
typedef jpeg_error_mgr* (*JpegStdErrorFn)(jpeg_error_mgr*);
typedef void (*JpegCreateCompressFn)(jpeg_compress_struct*, int, size_t);
typedef void (*JpegMemDestFn)(jpeg_compress_struct*, unsigned char**, unsigned long*);
typedef void (*JpegSetDefaultsFn)(jpeg_compress_struct*);
typedef void (*JpegSetQualityFn)(jpeg_compress_struct*, int, boolean);
typedef void (*JpegStartCompressFn)(jpeg_compress_struct*, boolean);
typedef void (*JpegWriteMarkerFn)(jpeg_compress_struct*, int, const JOCTET*, unsigned int);
typedef JDIMENSION (*JpegWriteScanlinesFn)(jpeg_compress_struct*, JSAMPARRAY, JDIMENSION);
typedef void (*JpegFinishCompressFn)(jpeg_compress_struct*);
typedef void (*JpegDestroyCompressFn)(jpeg_compress_struct*);

struct JpegApi {
    void* handle = nullptr;
    bool attempted = false;
    JpegStdErrorFn std_error = nullptr;
    JpegCreateCompressFn create_compress = nullptr;
    JpegMemDestFn mem_dest = nullptr;
    JpegSetDefaultsFn set_defaults = nullptr;
    JpegSetQualityFn set_quality = nullptr;
    JpegStartCompressFn start_compress = nullptr;
    JpegWriteMarkerFn write_marker = nullptr;
    JpegWriteScanlinesFn write_scanlines = nullptr;
    JpegFinishCompressFn finish_compress = nullptr;
    JpegDestroyCompressFn destroy_compress = nullptr;
};
static JpegApi g_jpeg;
static pthread_mutex_t g_jpeg_load_mutex = PTHREAD_MUTEX_INITIALIZER;
struct JpegLoadLock {
    JpegLoadLock() { pthread_mutex_lock(&g_jpeg_load_mutex); }
    ~JpegLoadLock() { pthread_mutex_unlock(&g_jpeg_load_mutex); }
};
#ifdef VCAM_NATIVE_TEST
static bool g_jpeg_unavailable_for_test = false;
#endif

static bool load_jpeg_api() {
    JpegLoadLock lock;
    if (g_jpeg.attempted) return g_jpeg.create_compress != nullptr;
    g_jpeg.attempted = true;
#ifdef VCAM_NATIVE_TEST
    if (g_jpeg_unavailable_for_test) return false;
#endif
    const char* candidates[] = {"libjpeg.so", "libjpeg.so.62"};
    for (const char* name : candidates) {
        g_jpeg.handle = dlopen(name, RTLD_NOW | RTLD_LOCAL);
        if (g_jpeg.handle) break;
    }
    if (!g_jpeg.handle) return false;
    void* h = g_jpeg.handle;
    g_jpeg.std_error = (JpegStdErrorFn)dlsym(h, "jpeg_std_error");
    g_jpeg.create_compress = (JpegCreateCompressFn)dlsym(h, "jpeg_CreateCompress");
    g_jpeg.mem_dest = (JpegMemDestFn)dlsym(h, "jpeg_mem_dest");
    g_jpeg.set_defaults = (JpegSetDefaultsFn)dlsym(h, "jpeg_set_defaults");
    g_jpeg.set_quality = (JpegSetQualityFn)dlsym(h, "jpeg_set_quality");
    g_jpeg.start_compress = (JpegStartCompressFn)dlsym(h, "jpeg_start_compress");
    g_jpeg.write_marker = (JpegWriteMarkerFn)dlsym(h, "jpeg_write_marker");
    g_jpeg.write_scanlines = (JpegWriteScanlinesFn)dlsym(h, "jpeg_write_scanlines");
    g_jpeg.finish_compress = (JpegFinishCompressFn)dlsym(h, "jpeg_finish_compress");
    g_jpeg.destroy_compress = (JpegDestroyCompressFn)dlsym(h, "jpeg_destroy_compress");
    bool ready = g_jpeg.std_error && g_jpeg.create_compress && g_jpeg.mem_dest &&
                 g_jpeg.set_defaults && g_jpeg.set_quality && g_jpeg.start_compress &&
                 g_jpeg.write_marker && g_jpeg.write_scanlines &&
                 g_jpeg.finish_compress && g_jpeg.destroy_compress;
    if (!ready) {
        dlclose(h);
        g_jpeg.handle = nullptr;
        g_jpeg.create_compress = nullptr;
        return false;
    }
    diag_log("JPEG_ENCODER_READY libjpeg=%p ABI=%d memDest=1\n", h, JPEG_LIB_VERSION);
    return true;
}

struct VcamJpegError {
    jpeg_error_mgr base;
    jmp_buf jump;
    char message[JMSG_LENGTH_MAX];
};

static void vcam_jpeg_error_exit(j_common_ptr cinfo) {
    VcamJpegError* error = (VcamJpegError*)cinfo->err;
    if (error && cinfo->err->format_message) {
        cinfo->err->format_message(cinfo, error->message);
    }
    if (error) longjmp(error->jump, 1);
}

struct EncodedJpeg {
    uint8_t* data = nullptr;
    uint32_t size = 0;
};

struct JpegEncodeState {
    jpeg_compress_struct cinfo;
    VcamJpegError error;
    unsigned char* encoded;
    unsigned long encodedSize;
    uint8_t* row;
    int* xMap;
    bool created;
};

static bool valid_encoded_jpeg(const uint8_t* data, size_t size) {
    return data && size >= 4 && size <= 0xFFFFFFFFu &&
           data[0] == 0xFF && data[1] == 0xD8 &&
           data[size - 2] == 0xFF && data[size - 1] == 0xD9;
}

struct PhotoSnapshot {
    const uint8_t* data = nullptr;
    size_t size = 0;
    int width = 0;
    int height = 0;
    uint32_t seq = 0;
};
static thread_local SourceSnapshotStorage tl_photo_snapshot;

// App 已用 Android 的 JPEG 编码器生成好完整照片。Hook 只做 seqlock 快照，
// 不依赖 cameraserver 的 libjpeg 版本、符号导出或 ABI，可覆盖绝大多数照片流。
static bool snapshot_shared_photo(PhotoSnapshot& out) {
    out = {};
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled) return false;
    if (g_shm_size < VCAM_PHOTO_OFFSET + VCAM_MAX_PHOTO_BYTES) return false;

    for (int attempt = 0; attempt < 3; attempt++) {
        uint32_t beginSeq = __atomic_load_n(&g_shm->photo_write_seq, __ATOMIC_ACQUIRE);
        if (beginSeq == 0 || (beginSeq & 1u)) return false;
        uint32_t size = __atomic_load_n(&g_shm->photo_size, __ATOMIC_ACQUIRE);
        int width = g_shm->photo_width;
        int height = g_shm->photo_height;
        if (size < 4 || size > VCAM_MAX_PHOTO_BYTES ||
            width <= 0 || height <= 0 || width > 16384 || height > 16384) {
            return false;
        }
        if (size > tl_photo_snapshot.capacity) {
            void* resized = realloc(tl_photo_snapshot.data, size);
            if (!resized) return false;
            tl_photo_snapshot.data = (uint8_t*)resized;
            tl_photo_snapshot.capacity = size;
        }
        memcpy(tl_photo_snapshot.data,
               (const uint8_t*)g_shm + VCAM_PHOTO_OFFSET, size);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t endSeq = __atomic_load_n(&g_shm->photo_write_seq, __ATOMIC_ACQUIRE);
        if (beginSeq != endSeq) continue;
        if (g_shm->magic != VCAM_MAGIC || !g_shm->enabled) return false;
        if (!valid_encoded_jpeg(tl_photo_snapshot.data, size)) return false;
        out.data = tl_photo_snapshot.data;
        out.size = size;
        out.width = width;
        out.height = height;
        out.seq = beginSeq;
        return true;
    }
    return false;
}

static bool encode_source_jpeg(const SourceFrame& src, int dstW, int dstH,
                               EncodedJpeg& out,
                               const uint8_t* exifApp1 = nullptr,
                               size_t exifApp1Size = 0,
                               int quality = 90) {
    out = {};
    if (dstW <= 0 || dstH <= 0 || dstW > 16384 || dstH > 16384 ||
        (exifApp1Size > 0 && (!exifApp1 || exifApp1Size < 6 || exifApp1Size > 65537)) ||
        !load_jpeg_api()) {
        return false;
    }
    ScaleGeometry geometry = make_scale_geometry(src, dstW, dstH);
    int* xMap = make_x_map(geometry, dstW);
    if (!xMap) return false;

    JpegEncodeState* state = (JpegEncodeState*)calloc(1, sizeof(JpegEncodeState));
    if (!state) { free(xMap); return false; }
    state->xMap = xMap;
    state->row = (uint8_t*)malloc((size_t)dstW * 3);
    if (!state->row) { free(xMap); free(state); return false; }

    state->cinfo.err = g_jpeg.std_error(&state->error.base);
    state->error.base.error_exit = vcam_jpeg_error_exit;
    if (setjmp(state->error.jump)) {
        if (state->created) g_jpeg.destroy_compress(&state->cinfo);
        diag_log("★ JPEG_ENCODE_FAIL %s\n",
                 state->error.message[0] ? state->error.message : "libjpeg error");
        free(state->encoded);
        free(state->row);
        free(state->xMap);
        free(state);
        return false;
    }

    g_jpeg.create_compress(&state->cinfo, JPEG_LIB_VERSION, sizeof(state->cinfo));
    state->created = true;
    g_jpeg.mem_dest(&state->cinfo, &state->encoded, &state->encodedSize);
    state->cinfo.image_width = (JDIMENSION)dstW;
    state->cinfo.image_height = (JDIMENSION)dstH;
    state->cinfo.input_components = 3;
    state->cinfo.in_color_space = JCS_RGB;
    g_jpeg.set_defaults(&state->cinfo);
    g_jpeg.set_quality(&state->cinfo, quality, TRUE);
    g_jpeg.start_compress(&state->cinfo, TRUE);
    if (exifApp1 && exifApp1Size >= 6) {
        // exifApp1 包含 FF E1 与两字节长度；libjpeg 只接收标记负载。
        g_jpeg.write_marker(&state->cinfo, JPEG_APP0 + 1,
                            exifApp1 + 4, (unsigned int)(exifApp1Size - 4));
    }

    while (state->cinfo.next_scanline < state->cinfo.image_height) {
        int y = (int)state->cinfo.next_scanline;
        int mappedY = scale_y(geometry, y, dstH);
        for (int x = 0; x < dstW; x++) {
            uint8_t r = 0, g = 0, b = 0;
            if (mappedY >= 0 && xMap[x] >= 0) {
                int sx, sy;
                source_coordinates(geometry, xMap[x], mappedY, sx, sy);
                read_source_rgba(src, sx, sy, r, g, b);
            }
            state->row[x * 3] = r;
            state->row[x * 3 + 1] = g;
            state->row[x * 3 + 2] = b;
        }
        JSAMPROW rows[1] = {state->row};
        if (g_jpeg.write_scanlines(&state->cinfo, rows, 1) != 1) {
            snprintf(state->error.message, sizeof(state->error.message),
                     "jpeg_write_scanlines returned short write");
            longjmp(state->error.jump, 1);
        }
    }
    g_jpeg.finish_compress(&state->cinfo);
    g_jpeg.destroy_compress(&state->cinfo);

    if (!valid_encoded_jpeg(state->encoded, state->encodedSize)) {
        free(state->encoded);
        free(state->row);
        free(state->xMap);
        free(state);
        return false;
    }
    out.data = state->encoded;
    out.size = (uint32_t)state->encodedSize;
    free(state->row);
    free(state->xMap);
    free(state);
    return true;
}

struct Camera3JpegBlob {
    uint16_t jpeg_blob_id;
    uint16_t reserved;
    uint32_t jpeg_size;
};
static_assert(sizeof(Camera3JpegBlob) == 8, "camera3_jpeg_blob ABI mismatch");
static_assert(offsetof(Camera3JpegBlob, jpeg_size) == 4, "camera3_jpeg_blob size offset");
static constexpr uint16_t CAMERA3_JPEG_BLOB_ID = 0x00FF;

struct OriginalJpegMetadata {
    bool valid = false;
    size_t jpegSize = 0;
    int width = 0;
    int height = 0;
    uint8_t* exifApp1 = nullptr;
    size_t exifApp1Size = 0;
};

static bool jpeg_dimensions_marker(uint8_t marker) {
    // SOF0/1/2/3、SOF5/6/7、SOF9/10/11、SOF13/14/15；
    // 排除 C4(DHT)、C8(JPG)、CC(DAC)。
    return (marker >= 0xC0 && marker <= 0xCF) &&
           marker != 0xC4 && marker != 0xC8 && marker != 0xCC;
}

// 参考实现先读 trailer 中的 jpeg_size；trailer 缺失或不可信时，在实际
// capacity-8 范围内反向查找 EOI。任何候选都必须同时具备 SOI/EOI。
static size_t locate_original_jpeg_size(const uint8_t* data, size_t capacity) {
    if (!data || capacity < sizeof(Camera3JpegBlob) + 4) return 0;
    Camera3JpegBlob trailer = {};
    memcpy(&trailer, data + capacity - sizeof(trailer), sizeof(trailer));
    if (trailer.jpeg_blob_id == CAMERA3_JPEG_BLOB_ID && trailer.jpeg_size >= 4 &&
        (size_t)trailer.jpeg_size + sizeof(trailer) <= capacity &&
        valid_encoded_jpeg(data, trailer.jpeg_size)) {
        return trailer.jpeg_size;
    }

    size_t maxSize = capacity - sizeof(trailer);
    for (size_t end = maxSize; end >= 4; end--) {
        if (data[end - 2] == 0xFF && data[end - 1] == 0xD9 &&
            valid_encoded_jpeg(data, end)) {
            return end;
        }
    }
    return 0;
}

// 从真实 JPEG 的 SOF 段取得照片尺寸，而不是依赖 configureStreams 路由。
// 同一次有界解析也提取 EXIF APP1；解析失败保持原照片并停止替换。
static OriginalJpegMetadata read_original_jpeg_metadata(const uint8_t* data, size_t capacity) {
    OriginalJpegMetadata out;
    out.jpegSize = locate_original_jpeg_size(data, capacity);
    if (out.jpegSize == 0) return out;
    const size_t jpegSize = out.jpegSize;

    size_t pos = 2;
    while (pos + 4 <= jpegSize) {
        if (data[pos] != 0xFF) break;
        while (pos < jpegSize && data[pos] == 0xFF) pos++;
        if (pos >= jpegSize) break;
        uint8_t marker = data[pos++];
        if (marker == 0xD9 || marker == 0xDA) break;
        if (marker == 0x00 || marker == 0x01 || (marker >= 0xD0 && marker <= 0xD7)) continue;
        if (pos + 2 > jpegSize) break;
        uint16_t length = (uint16_t)(((uint16_t)data[pos] << 8) | data[pos + 1]);
        if (length < 2 || pos + length > jpegSize) break;

        if (jpeg_dimensions_marker(marker) && length >= 8) {
            int height = ((int)data[pos + 3] << 8) | data[pos + 4];
            int width = ((int)data[pos + 5] << 8) | data[pos + 6];
            if (width > 0 && height > 0) {
                out.width = width;
                out.height = height;
                out.valid = true;
            }
        }
        if (marker == 0xE1 && length >= 8 && !out.exifApp1 &&
            memcmp(data + pos + 2, "Exif\0\0", 6) == 0) {
            // pos 当前位于长度字段；只从紧邻标记码的一个 FF 开始复制，
            // 防止 JPEG 允许的前导填充 FF 使 libjpeg 的 APP1 负载错位。
            size_t segmentStart = pos - 2;
            size_t segmentSize = pos + length - segmentStart;
            if (segmentSize <= 65537) {
                out.exifApp1 = (uint8_t*)malloc(segmentSize);
                if (out.exifApp1) {
                    memcpy(out.exifApp1, data + segmentStart, segmentSize);
                    out.exifApp1Size = segmentSize;
                }
            }
        }
        pos += length;
    }

    if (!out.valid) {
        free(out.exifApp1);
        out.exifApp1 = nullptr;
        out.exifApp1Size = 0;
    }
    return out;
}

struct JpegBlobWriteResult {
    size_t jpegSize = 0;
    bool exifUsed = false;
};

// 把完整 JPEG 写入 AHB：先放 SOI，再按需插入原照片 EXIF APP1，然后接 JPEG
// 主体；旧真实照片剩余区域全部清零，最后把 AOSP trailer 写在 gralloc 缓冲区末尾。
static bool write_jpeg_blob(uint8_t* data, size_t capacity,
                            const uint8_t* jpeg, size_t jpegSize,
                            const OriginalJpegMetadata* original,
                            JpegBlobWriteResult& result) {
    result = {};
    if (!data || !valid_encoded_jpeg(jpeg, jpegSize) ||
        capacity < sizeof(Camera3JpegBlob) + 4 ||
        jpegSize > capacity - sizeof(Camera3JpegBlob)) {
        return false;
    }
    const size_t payloadLimit = capacity - sizeof(Camera3JpegBlob);
    const uint8_t* exif = nullptr;
    size_t exifSize = 0;
    if (original && original->exifApp1 && original->exifApp1Size >= 6 &&
        original->exifApp1Size <= 65537 &&
        jpegSize + original->exifApp1Size <= payloadLimit) {
        exif = original->exifApp1;
        exifSize = original->exifApp1Size;
    }

    size_t position = 0;
    data[position++] = 0xFF;
    data[position++] = 0xD8;
    if (exifSize > 0) {
        memcpy(data + position, exif, exifSize);
        position += exifSize;
    }
    memcpy(data + position, jpeg + 2, jpegSize - 2);
    position += jpegSize - 2;
    if (position < payloadLimit) {
        memset(data + position, 0, payloadLimit - position);
    }
    Camera3JpegBlob trailer = {
        CAMERA3_JPEG_BLOB_ID, 0, (uint32_t)position
    };
    memcpy(data + capacity - sizeof(trailer), &trailer, sizeof(trailer));
    result.jpegSize = position;
    result.exifUsed = exifSize > 0;
    return true;
}

static bool replace_anwb_jpeg(void* ahb, const AHBDesc& desc, int fenceFd,
                              const SourceFrame& src, const StreamRouteInfo* route) {
    // BLOB 格式没有 UBWC 压缩布局，锁定成功后由容量×1 与真实 SOI/EOI 决定能否写入。
    // 路由只用于诊断；旧缓存容量不能阻断真实相机照片的替换。
    if (desc.layers != 1 || desc.height != 1 || desc.width < 64 ||
        desc.width > 256u * 1024u * 1024u ||
        !g_ahb_lock || !g_ahb_unlock) {
        diag_log("★ JPEG_CAPACITY_OR_LAYOUT_REJECT route=%p configuredSize=%u "
                 "desc=%ux%u layers=%u usage=0x%llx\n", (const void*)route,
                 route ? route->buffer_size : 0, desc.width, desc.height, desc.layers,
                 (unsigned long long)desc.usage);
        return false;
    }
    size_t capacity = desc.width;
    uint32_t configuredSize = route ? route->buffer_size : 0;

    int lockFence = dup_fence_for_lock(fenceFd);
    if (fenceFd >= 0 && lockFence < 0) return false;
    void* dataPtr = nullptr;
    int32_t lr = g_ahb_lock(ahb, AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN,
                            lockFence, nullptr, &dataPtr);
    if (lr != 0 || !dataPtr) {
        if (lr == 0) g_ahb_unlock(ahb, nullptr);
        diag_log("★ JPEG_LOCK_FAIL result=%d data=%p; original photo preserved\n", lr, dataPtr);
        return false;
    }
    uint8_t* data = (uint8_t*)dataPtr;
    OriginalJpegMetadata original = read_original_jpeg_metadata(data, capacity);
    PhotoSnapshot shared;
    const bool sharedValid = snapshot_shared_photo(shared);
    JpegBlobWriteResult written;
    bool replaced = false;
    bool usedShared = false;
    int usedQuality = 0;
    int sharedWidth = sharedValid ? shared.width : 0;
    int sharedHeight = sharedValid ? shared.height : 0;

    // 首选 App 侧已编码好的 JPEG：完全绕过 cameraserver 的 libjpeg 依赖。
    if (sharedValid &&
        write_jpeg_blob(data, capacity, shared.data, shared.size, &original, written)) {
        replaced = true;
        usedShared = true;
        usedQuality = 0;
    }

    // 旧 App/首帧尚未生成共享 JPEG，或共享照片大于本帧 BLOB 容量时，退回本地编码。
    // 容量不足会逐级降低 JPEG 质量，避免替换帧较大时静默保留真实照片。
    if (!replaced && original.valid) {
        static const int qualities[] = {90, 80, 70, 60, 50, 40};
        for (int quality : qualities) {
            EncodedJpeg encoded;
            if (!encode_source_jpeg(src, original.width, original.height, encoded,
                                    original.exifApp1, original.exifApp1Size, quality)) {
                break;
            }
            bool fit = write_jpeg_blob(data, capacity, encoded.data, encoded.size,
                                       nullptr, written);
            free(encoded.data);
            if (fit) {
                replaced = true;
                usedQuality = quality;
                break;
            }
        }
    }

    const bool originalValid = original.valid;
    const size_t originalSize = original.jpegSize;
    const size_t exifSize = original.exifApp1Size;
    const int originalWidth = original.width;
    const int originalHeight = original.height;
    free(original.exifApp1);
    g_ahb_unlock(ahb, nullptr);

    if (!replaced) {
        diag_log("★ JPEG_REPLACE_FAIL actualCapacity=%zu originalSize=%zu configured=%u "
                 "originalValid=%d sharedValid=%d sharedBytes=%zu sharedImage=%dx%d; "
                 "original photo preserved\n", capacity, originalSize, configuredSize,
                 (int)originalValid, (int)sharedValid, shared.size,
                 sharedWidth, sharedHeight);
        return false;
    }

    diag_log("★ JPEG_REPLACED image=%dx%d encoded=%zu originalSize=%zu configured=%u "
             "actualCapacity=%zu trailerOffset=%zu shared=%d originalValid=%d "
             "exifPreserved=%zu SOI=1 EOI=1 rotation=%d mirror=%d quality=%d\n",
             usedShared ? sharedWidth : originalWidth,
             usedShared ? sharedHeight : originalHeight,
             written.jpegSize, originalSize, configuredSize, capacity,
             capacity - sizeof(Camera3JpegBlob), (int)usedShared, (int)originalValid,
             written.exifUsed ? exifSize : 0,
             normalize_rotation(src.rotation), (int)src.mirror, usedQuality);
    return true;
}

// ─── 主 replace_anwb（QBC 与 processCaptureResult 共用）─────────────────
static thread_local bool tl_in_process_result = false;
static thread_local bool tl_in_return_buffer = false;
static thread_local void* tl_replaced_ahb[32];
static thread_local int tl_replaced_count = 0;
static thread_local uint32_t tl_replaced_seq = 0;

static bool replace_anwb(void* anwb, int fenceFd, const char* site,
                         bool requireLinearRgba = false,
                         const StreamRouteInfo* streamRoute = nullptr,
                         bool* pixelWritten = nullptr) {
    if (pixelWritten) *pixelWritten = false;
    if (!anwb) return false;
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !g_shm->enabled) {
        if (buffer_log_once(site, anwb, "source-disabled")) {
            diag_log("★ BUFFER %s anwb=%p source disabled or invalid\n", site, anwb);
        }
        return false;
    }
    if (!g_ahb_describe || !g_anw_getHB) {
        if (buffer_log_once(site, anwb, "symbols-missing")) {
            diag_log("★ BUFFER %s anwb=%p describe/getHB missing\n", site, anwb);
        }
        return false;
    }

    uint32_t writeSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
    // seq=0 表示明确无帧。奇数不能在入口直接返回真实帧，必须交给快照层：
    // 有同代最后完整帧则复用；从未取得完整帧时仍严格失败并保留半帧保护。
    if (writeSeq == 0) {
        if (buffer_log_once(site, anwb, "source-not-ready")) {
            diag_log("★ BUFFER %s anwb=%p source not ready seq=%u\n",
                     site, anwb, (unsigned)writeSeq);
        }
        return false;
    }

    void* ahb = g_anw_getHB(anwb);
    if (!ahb) {
        if (buffer_log_once(site, anwb, "getHB-null")) {
            diag_log("★ BUFFER %s anwb=%p getHB=null\n", site, anwb);
        }
        return false;
    }

    // processCaptureResult 已写过的 Buffer，在原函数继续进入 QBC 时不重复写。
    if ((tl_in_process_result || tl_in_return_buffer) && tl_replaced_seq == writeSeq) {
        for (int i = 0; i < tl_replaced_count; i++) {
            if (tl_replaced_ahb[i] == ahb) return true;
        }
    }

    AHBDesc desc = {};
    g_ahb_describe(ahb, &desc);
    int bw = (int)desc.width;
    int bh = (int)desc.height;
    int bstride = desc.stride ? (int)desc.stride : bw;
    int bfmt = (int)desc.format;

    bool jpegBlob = bfmt == AHARDWAREBUFFER_FORMAT_BLOB;
    bool invalidDimensions = desc.layers != 1 || bw <= 0 || bh <= 0;
    if (jpegBlob) {
        if (buffer_log_once(site, anwb, "jpeg-blob-enter", bw, bh)) {
            diag_log("★ JPEG_BLOB_ENTER site=%s anwb=%p ahb=%p actualCapacity=%d "
                     "route=%p routeFmt=0x%x routeImage=%ux%u configuredSize=%u\n",
                     site, anwb, ahb, bw, (const void*)streamRoute,
                     streamRoute ? streamRoute->format : 0,
                     streamRoute ? streamRoute->width : 0,
                     streamRoute ? streamRoute->height : 0,
                     streamRoute ? streamRoute->buffer_size : 0);
        }
        // BLOB 的 gralloc 描述是 capacity×1；照片尺寸随后从真实 JPEG SOF 读取。
        invalidDimensions = invalidDimensions || bh != 1 || bw > 256 * 1024 * 1024;
    } else {
        invalidDimensions = invalidDimensions || bw > 16384 || bh > 16384;
    }
    if (invalidDimensions) {
        if (buffer_log_once(site, anwb, "invalid-desc", bw, bh, bfmt)) {
            diag_log("★ BUFFER %s anwb=%p invalid desc layers=%u %dx%d fmt=0x%x\n",
                     site, anwb, desc.layers, bw, bh, bfmt);
        }
        return false;
    }

    if (buffer_log_once(site, anwb, "AHB", bw, bh, bfmt)) {
        diag_log("★ %s AHB: anwb=%p ahb=%p %dx%d stride=%d fmt=0x%x usage=0x%llx\n",
                 site, anwb, ahb, bw, bh, bstride, bfmt,
                 (unsigned long long)desc.usage);
    }

    bool supported = bfmt == AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM ||
            bfmt == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 ||
            bfmt == AHARDWAREBUFFER_FORMAT_IMPLEMENTATION_DEFINED ||
            bfmt == AHARDWAREBUFFER_FORMAT_BLOB;
    if (!supported) {
        // RAW/深度/UBWC 等不能按线性 NV12/RGBA 强写；JPEG 仅走上面的专用路径。
        if (buffer_log_once(site, anwb, "skip-format", bw, bh, bfmt)) {
            diag_log("★ %s skip fmt=0x%x anwb=%p %dx%d（非线性支持格式）\n",
                     site, bfmt, anwb, bw, bh);
        }
        return false;
    }

    // 协商后的流即使名义格式为 RGBA/YUV，只要实际分配仍带 UBWC usage，
    // 就不能把非空 plane 指针当作线性内存。未标记的既有流保持原判断路径。
    if (requireLinearRgba && (desc.usage & QCOM_USAGE_PRIVATE_ALLOC_UBWC) != 0) {
        if (buffer_log_once(site, anwb, "negotiated-ubwc-usage", bw, bh, bfmt)) {
            diag_log("★ NEGOTIATED_UBWC_SKIP site=%s anwb=%p %dx%d fmt=0x%x usage=0x%llx\n",
                     site, anwb, bw, bh, bfmt, (unsigned long long)desc.usage);
        }
        return false;
    }

    // 必须在锁和写目标之前取得完整快照。新帧发布中／复制不稳定时只复用
    // 同一代的最后完整帧；从未取得完整帧则保留原目标，且不会写入半帧。
    SourceFrame src;
    SnapshotFailure snapshotFailure = SNAPSHOT_OK;
    bool usedLastComplete = false;
    if (!snapshot_source(src, &snapshotFailure, true, &usedLastComplete)) {
        uint32_t currentSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        if (buffer_log_once(site, anwb, "source-snapshot-failed", (int)snapshotFailure)) {
            diag_log("★ SOURCE_SNAPSHOT_FAIL site=%s anwb=%p reason=%s seq=%u "
                     "shmSize=%zu dim=%dx%d fmt=%d enabled=%d magic=0x%x; target untouched\n",
                     site, anwb, snapshot_failure_name(snapshotFailure), (unsigned)currentSeq,
                     g_shm_size, g_shm ? g_shm->width : 0, g_shm ? g_shm->height : 0,
                     g_shm ? g_shm->format : 0, g_shm ? g_shm->enabled : -1,
                     g_shm ? g_shm->magic : 0);
        }
        return false;
    }
    writeSeq = src.seq;
    // 方向控件不属于像素序号；即使当前复用缓存帧，也立即应用最新显示设置。
    src.mirror = g_shm->mirror != 0;
    src.rotation = normalize_rotation(g_shm->rotation);

    // 奇数窗口进入这里时，前置去重使用的是发布中的序号；改用缓存帧序号
    // 再检查一次，避免 PROC/QBC 对同一 AHB 重复写入。
    if (usedLastComplete && (tl_in_process_result || tl_in_return_buffer) &&
        tl_replaced_seq == writeSeq) {
        for (int i = 0; i < tl_replaced_count; i++) {
            if (tl_replaced_ahb[i] == ahb) return true;
        }
    }
    if (usedLastComplete && buffer_log_once(site, anwb, "last-complete", writeSeq)) {
        uint32_t publishingSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
        diag_log("★ SOURCE_LAST_COMPLETE site=%s anwb=%p cachedSeq=%u publishingSeq=%u "
                 "generation=%u color=%d/%d\n", site, anwb, (unsigned)writeSeq,
                 (unsigned)publishingSeq, (unsigned)g_shm->generation,
                 src.color_standard, src.color_range);
    }

    bool ok = false;
    if (jpegBlob) {
        ok = replace_anwb_jpeg(ahb, desc, fenceFd, src, streamRoute);
    } else if (bfmt == AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM) {
        ok = replace_anwb_rgba(ahb, bw, bh, bstride, fenceFd, src,
                               requireLinearRgba);
    } else {
        ok = replace_anwb_yuv(ahb, bw, bh, fenceFd, bfmt, src);
    }

    if (ok) {
        if (pixelWritten) *pixelWritten = true;
        __atomic_store_n(&g_shm->read_seq, writeSeq, __ATOMIC_RELEASE);
        if ((tl_in_process_result || tl_in_return_buffer) && tl_replaced_count < 32) {
            tl_replaced_seq = writeSeq;
            tl_replaced_ahb[tl_replaced_count++] = ahb;
        }
        if (buffer_log_once(site, anwb, "replaced", bw, bh, bfmt)) {
            diag_log("★ %s replaced: anwb=%p %dx%d fmt=0x%x seq=%u lastComplete=%d color=%d/%d\n",
                     site, anwb, bw, bh, bfmt, (unsigned)writeSeq,
                     (int)usedLastComplete, src.color_standard, src.color_range);
        }
        static int s_ok = 0;
        int count = __atomic_add_fetch(&s_ok, 1, __ATOMIC_RELAXED);
        if (count % 300 == 0) {
            diag_log("★ %s replaced periodic: count=%d last_seq=%u read_seq=%u\n",
                     site, count, (unsigned)writeSeq,
                     (unsigned)__atomic_load_n(&g_shm->read_seq, __ATOMIC_ACQUIRE));
        }
    } else if (buffer_log_once(site, anwb, "return-false", bw, bh, bfmt)) {
        diag_log("★ BUFFER %s anwb=%p return=false %dx%d fmt=0x%x seq=%u\n",
                 site, anwb, bw, bh, bfmt, (unsigned)writeSeq);
    }
    return ok;
}

// 跨 Buffer 聚合每路结果。只在首次及每 60 次尝试时输出，避免周期日志淹没
// configureStreams、路由失败和首帧 Buffer 证据。计数不参与替换或去重决策。
static bool record_stream_replace_stats(const StreamRouteInfo& route, bool replaced,
                                        bool pixelWritten, StreamRouteInfo& snapshot) {
    if (!route.stream_obj && !route.hal_stream) return false;
    pthread_mutex_lock(&g_stream_route_mutex);
    int found = -1;
    uint64_t newestSerial = 0;
    for (int i = 0; i < MAX_STREAM_ROUTES; i++) {
        if (!g_stream_routes[i].used) continue;
        StreamRouteInfo& info = g_stream_routes[i].info;
        if (stream_route_identity_compatible(route, info) &&
            (found < 0 || g_stream_routes[i].serial > newestSerial)) {
            found = i;
            newestSerial = g_stream_routes[i].serial;
        }
    }
    if (found >= 0) {
        StreamRouteInfo& info = g_stream_routes[found].info;
        info.replace_attempts++;
        if (replaced && pixelWritten) info.replace_ok++;
        else if (replaced) info.replace_dedup++;
        else info.replace_fail++;
        snapshot = info;
        bool shouldLog = info.replace_attempts == 1 ||
                         info.replace_attempts % 60 == 0;
        pthread_mutex_unlock(&g_stream_route_mutex);
        return shouldLog;
    }
    pthread_mutex_unlock(&g_stream_route_mutex);
    return false;
}

// 将路由身份和真实替换返回值绑定。frame/index 在 QBC/RBC 不可用，使用 -1，
// 不伪造帧号；每个 site + ANWB + stream + 结果只记录一次，避免每帧刷日志。
static void log_stream_replace_result(const char* site, const StreamRouteInfo& route,
        const void* anwb, int64_t frameNumber, int outputIndex,
        int releaseFence, bool replaced, bool pixelWritten) {
    StreamRouteInfo stats = {};
    if (record_stream_replace_stats(route, replaced, pixelWritten, stats)) {
        diag_log("★ STREAM_ROUTE_STATS site=%s streamId=%d obj=%p hal=%p attempts=%u "
                 "writes=%u dedup=%u fail=%u procHits=%u qbcHits=%u rbcHits=%u analysis=%d fmt=0x%x\n",
                 site, stats.id, stats.stream_obj, stats.hal_stream,
                 stats.replace_attempts, stats.replace_ok, stats.replace_dedup, stats.replace_fail,
                 stats.proc_hits, stats.qbc_hits, stats.rbc_hits,
                 (int)stats.analysis_candidate, stats.format);
    }

    const char* result = !replaced ? "FAIL" : pixelWritten ? "OK" : "DEDUP";
    if (!buffer_log_once(site, anwb,
                         replaced ? "stream-result-ok" : "stream-result-fail",
                         route.id, outputIndex)) return;
    void* ahb = (anwb && g_anw_getHB) ? g_anw_getHB((void*)anwb) : nullptr;
    diag_log("★ STREAM_BUFFER_RESULT site=%s result=%s frame=%lld index=%d streamId=%d "
             "obj=%p hal=%p anwb=%p ahb=%p cfgFmt=0x%x releaseFence=%d analysis=%d "
             "procHits=%u qbcHits=%u rbcHits=%u\n",
             site, result, (long long)frameNumber, outputIndex, route.id,
             route.stream_obj, route.hal_stream, anwb, ahb, route.format, releaseFence,
             (int)route.analysis_candidate, route.proc_hits, route.qbc_hits, route.rbc_hits);
}

// ─── Hook: queueBufferToConsumer ────────────────────────────────────────
typedef int32_t (*qb_consumer_t)(void* self, void** consumer,
                                  void* buffer, int32_t fenceFd,
                                  const void* surface_ids);

extern "C" int32_t hook_queueBufferToConsumer_OS(
    void* self, void** consumer, void* buffer,
    int32_t fenceFd, const void* surface_ids) {
    g_freq_qbc_os.tick();
    log_stream_info(self, "QBC_OS");
    StreamRouteInfo route = {};
    StreamRouteDecision decision = route_stream_for_replace(
            nullptr, self, "QBC_OS", route);
    if (buffer && decision != STREAM_ROUTE_REJECT) {
        if (buffer_log_once("QBC_OS", buffer, "enter")) {
            diag_log("★ BUFFER QBC_OS enter anwb=%p fence=%d streamId=%d analysis=%d\n",
                     buffer, fenceFd, route.id, (int)route.analysis_candidate);
        }
        bool pixelWritten = false;
        bool replaced = replace_anwb(buffer, fenceFd, "QBC_OS",
                                     route.rgba_layout_check, &route, &pixelWritten);
        log_stream_replace_result("QBC_OS", route, buffer, -1, -1, fenceFd,
                                  replaced, pixelWritten);
    }
    if (!buffer && buffer_log_once("QBC_OS", self, "null-buffer")) {
        diag_log("★ BUFFER QBC_OS null buffer self=%p fence=%d\n", self, fenceFd);
    }
    qb_consumer_t orig = (qb_consumer_t)g_slot_qbc_os.orig_fn;
    int32_t originalResult = orig ? orig(self, consumer, buffer, fenceFd, surface_ids) : 0;
    if (buffer_log_once("QBC_OS", buffer ? (const void*)buffer : (const void*)self,
                        "original-result", originalResult, route.id)) {
        diag_log("★ ORIGINAL_RESULT site=QBC_OS result=%d origNull=%d anwb=%p streamId=%d fence=%d\n",
                 originalResult, (int)(orig == nullptr), buffer, route.id, fenceFd);
    }
    return originalResult;
}

extern "C" int32_t hook_queueBufferToConsumer_SS(
    void* self, void** consumer, void* buffer,
    int32_t fenceFd, const void* surface_ids) {
    g_freq_qbc_ss.tick();
    log_stream_info(self, "QBC_SS");
    StreamRouteInfo route = {};
    StreamRouteDecision decision = route_stream_for_replace(
            nullptr, self, "QBC_SS", route);
    if (buffer && decision != STREAM_ROUTE_REJECT) {
        if (buffer_log_once("QBC_SS", buffer, "enter")) {
            diag_log("★ BUFFER QBC_SS enter anwb=%p fence=%d streamId=%d analysis=%d\n",
                     buffer, fenceFd, route.id, (int)route.analysis_candidate);
        }
        bool pixelWritten = false;
        bool replaced = replace_anwb(buffer, fenceFd, "QBC_SS",
                                     route.rgba_layout_check, &route, &pixelWritten);
        log_stream_replace_result("QBC_SS", route, buffer, -1, -1, fenceFd,
                                  replaced, pixelWritten);
    }
    if (!buffer && buffer_log_once("QBC_SS", self, "null-buffer")) {
        diag_log("★ BUFFER QBC_SS null buffer self=%p fence=%d\n", self, fenceFd);
    }
    qb_consumer_t orig = (qb_consumer_t)g_slot_qbc_ss.orig_fn;
    int32_t originalResult = orig ? orig(self, consumer, buffer, fenceFd, surface_ids) : 0;
    if (buffer_log_once("QBC_SS", buffer ? (const void*)buffer : (const void*)self,
                        "original-result", originalResult, route.id)) {
        diag_log("★ ORIGINAL_RESULT site=QBC_SS result=%d origNull=%d anwb=%p streamId=%d fence=%d\n",
                 originalResult, (int)(orig == nullptr), buffer, route.id, fenceFd);
    }
    return originalResult;
}

// ─── 第三方 App 输出 Buffer：processCaptureResult ─────────────────────────
// AOSP hardware/camera3.h 的 arm64 ABI。Android 15/16 均保持此前缀布局。
// 字段顺序不可调整：status 位于两个 Fence 之前，result 位于输出数组之前。
struct camera3_stream_buffer {
    void* stream;
    const void** buffer;  // 指向 ANativeWindowBuffer.handle 字段
    int status;
    int acquire_fence;
    int release_fence;
};
struct camera3_capture_result {
    uint32_t frame_number;
    const void* result;
    uint32_t num_output_buffers;
    const camera3_stream_buffer* output_buffers;
    const camera3_stream_buffer* input_buffer;
    uint32_t partial_result;
};
static_assert(offsetof(camera3_stream_buffer, buffer) == 8,
              "stream buffer ABI mismatch");
static_assert(offsetof(camera3_stream_buffer, status) == 16,
              "stream buffer ABI mismatch");
static_assert(offsetof(camera3_stream_buffer, acquire_fence) == 20,
              "stream buffer ABI mismatch");
static_assert(offsetof(camera3_stream_buffer, release_fence) == 24,
              "stream buffer ABI mismatch");
static_assert(sizeof(camera3_stream_buffer) == 32,
              "stream buffer ABI mismatch");
static_assert(offsetof(camera3_capture_result, result) == 8,
              "capture result ABI mismatch");
static_assert(offsetof(camera3_capture_result, num_output_buffers) == 16,
              "capture result ABI mismatch");
static_assert(offsetof(camera3_capture_result, output_buffers) == 24,
              "capture result ABI mismatch");
static_assert(offsetof(camera3_capture_result, input_buffer) == 32,
              "capture result ABI mismatch");
static_assert(offsetof(camera3_capture_result, partial_result) == 40,
              "capture result ABI mismatch");
static_assert(sizeof(camera3_capture_result) == 48,
              "capture result ABI mismatch");

// AOSP nativebase.h 的 arm64 二进制兼容布局。只用于 container_of(handle)。
struct NativeBaseLayout {
    int magic;
    int version;
    void* reserved[4];
    void (*incRef)(void*);
    void (*decRef)(void*);
};
struct NativeWindowBufferLayout {
    NativeBaseLayout common;
    int width;
    int height;
    int stride;
    int format;
    int usage_deprecated;
    uintptr_t layerCount;
    void* reserved[1];
    const void* handle;
    uint64_t usage;
    void* reserved_proc[7];
};
static_assert(sizeof(void*) == 8, "arm64 required");
static_assert(offsetof(NativeWindowBufferLayout, handle) == 96, "ANWB handle ABI mismatch");
static constexpr uint32_t ANDROID_NATIVE_BUFFER_MAGIC = 0x5F626672u; // "_bfr"

// ─── returnBufferCheckedLocked：覆盖预览延迟/分流，不只依赖 QBC ───────────
// Android 15/16 Camera3OutputStream 的 arm64 签名：
// (this, buffer, timestamp, readoutTimestamp, output, transform, surfaceIds,
//  releaseFenceOut)。这里仍能取得原始 release_fence，且发生在 PreviewFrameSpacer
// 或 SharedOutputStream 分流之前；第三方预览不经过 QBC 时也不会漏帧。
struct ReturnBufferScope {
    bool owns;
    ReturnBufferScope() : owns(!tl_in_process_result && !tl_in_return_buffer) {
        if (!owns) return;
        tl_in_return_buffer = true;
        tl_replaced_count = 0;
        tl_replaced_seq = g_shm ?
                __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE) : 0;
    }
    ~ReturnBufferScope() {
        if (!owns) return;
        tl_in_return_buffer = false;
        tl_replaced_count = 0;
        tl_replaced_seq = 0;
    }
};

enum class RbcAbi {
    WITH_READOUT_AND_TRANSFORM,
    WITHOUT_READOUT,
    LEGACY_CAMERA3_BUFFER,
};

typedef int32_t (*return_buffer_checked_t)(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int64_t readoutTimestamp, int32_t output,
        int32_t transform, const void* surface_ids, void* release_fence_out);
typedef int32_t (*return_buffer_checked_no_readout_t)(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int32_t output,
        const void* surface_ids, void* release_fence_out);
// 旧 ABI 的 camera3_stream_buffer 与新 camera_stream_buffer 在前述 arm64
// 字段布局上相同；这里仅声明本 Hook 实际读取的公开前缀，不冒充原始 C++ 类型。
typedef int32_t (*return_buffer_checked_legacy_t)(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int32_t output,
        const void* surface_ids, void* release_fence_out);

static int32_t hook_return_buffer_checked_common(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int64_t readoutTimestamp, int32_t output,
        int32_t transform, const void* surface_ids, void* release_fence_out,
        HookSlot* slot, const char* site, RbcAbi abi) {
    ReturnBufferScope scope;
    log_stream_info(self, site);
    if (output && buffer && buffer->status == 0 && buffer->buffer && *buffer->buffer) {
        auto* anwb = (NativeWindowBufferLayout*)((char*)buffer->buffer -
                     offsetof(NativeWindowBufferLayout, handle));
        if (anwb->common.magic == ANDROID_NATIVE_BUFFER_MAGIC &&
            anwb->handle == *buffer->buffer) {
            StreamRouteInfo route = {};
            StreamRouteDecision decision = route_stream_for_replace(
                    buffer->stream, buffer->stream ? nullptr : self, site, route);
            bool mismatchedReturnStream = false;
            if (self && route.stream_obj && self != route.stream_obj && g_stream_getId) {
                int selfId = g_stream_getId(self);
                mismatchedReturnStream = selfId != route.id;
                if (mismatchedReturnStream && buffer_log_once(site, self,
                                                              "stream-mismatch", selfId, route.id)) {
                    diag_log("★ STREAM %s return mismatch selfId=%d bufferStreamId=%d; skip write\n",
                             site, selfId, route.id);
                }
            }
            if (decision != STREAM_ROUTE_REJECT && !mismatchedReturnStream) {
                if (buffer_log_once(site, anwb, "enter")) {
                    diag_log("★ BUFFER %s enter anwb=%p releaseFence=%d streamId=%d analysis=%d\n",
                             site, (void*)anwb, buffer->release_fence,
                             route.id, (int)route.analysis_candidate);
                }
                bool pixelWritten = false;
                bool replaced = replace_anwb(anwb, buffer->release_fence, site,
                                             route.rgba_layout_check, &route, &pixelWritten);
                log_stream_replace_result(site, route, anwb, -1, -1,
                                          buffer->release_fence, replaced, pixelWritten);
            }
        } else if (buffer_log_once(site, buffer->buffer, "invalid-layout")) {
            diag_log("★ %s invalid ANWB layout buffer=%p magic=0x%x anwbHandle=%p bufferHandle=%p\n",
                     site, (void*)buffer->buffer, anwb->common.magic,
                     (void*)anwb->handle, (void*)*buffer->buffer);
        }
    } else {
        int status = buffer ? buffer->status : -999;
        if (buffer_log_once(site, buffer ? (const void*)buffer : (const void*)self,
                            "skip-entry", output, status)) {
            diag_log("★ BUFFER %s skip entry output=%d status=%d buffer=%p handleSlot=%p handle=%p "
                     "acquireFence=%d releaseFence=%d\n",
                     site, output, status, (const void*)buffer,
                     buffer ? (const void*)buffer->buffer : nullptr,
                     buffer && buffer->buffer ? (const void*)*buffer->buffer : nullptr,
                     buffer ? buffer->acquire_fence : -999,
                     buffer ? buffer->release_fence : -999);
        }
    }

    if (!slot->orig_fn) {
        if (buffer_log_once(site, self, "original-null")) {
            diag_log("★ ORIGINAL_RESULT site=%s origNull=1 result=-1\n", site);
        }
        return -1;
    }
    int32_t originalResult = -1;
    if (abi == RbcAbi::WITH_READOUT_AND_TRANSFORM) {
        auto orig = (return_buffer_checked_t)slot->orig_fn;
        originalResult = orig(self, buffer, timestamp, readoutTimestamp, output,
                              transform, surface_ids, release_fence_out);
    } else if (abi == RbcAbi::WITHOUT_READOUT) {
        auto orig = (return_buffer_checked_no_readout_t)slot->orig_fn;
        originalResult = orig(self, buffer, timestamp, output, surface_ids, release_fence_out);
    } else {
        auto orig = (return_buffer_checked_legacy_t)slot->orig_fn;
        originalResult = orig(self, buffer, timestamp, output, surface_ids, release_fence_out);
    }
    if (buffer_log_once(site, buffer ? (const void*)buffer : (const void*)self,
                        "original-result", originalResult, output)) {
        diag_log("★ ORIGINAL_RESULT site=%s result=%d origNull=0 buffer=%p output=%d status=%d\n",
                 site, originalResult, (const void*)buffer, output,
                 buffer ? buffer->status : -999);
    }
    return originalResult;
}

extern "C" int32_t hook_returnBufferCheckedLocked_OS(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int64_t readoutTimestamp, int32_t output,
        int32_t transform, const void* surface_ids, void* release_fence_out) {
    return hook_return_buffer_checked_common(self, buffer, timestamp, readoutTimestamp,
            output, transform, surface_ids, release_fence_out, &g_slot_rbc_os, "RBC_OS",
            RbcAbi::WITH_READOUT_AND_TRANSFORM);
}

extern "C" int32_t hook_returnBufferCheckedLocked_OS_NoReadout(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int32_t output,
        const void* surface_ids, void* release_fence_out) {
    return hook_return_buffer_checked_common(self, buffer, timestamp, 0,
            output, 0, surface_ids, release_fence_out, &g_slot_rbc_os_no_readout,
            "RBC_OS_NR", RbcAbi::WITHOUT_READOUT);
}

extern "C" int32_t hook_returnBufferCheckedLocked_OS_Legacy(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int32_t output,
        const void* surface_ids, void* release_fence_out) {
    return hook_return_buffer_checked_common(self, buffer, timestamp, 0,
            output, 0, surface_ids, release_fence_out, &g_slot_rbc_os_legacy,
            "RBC_OS_OLD", RbcAbi::LEGACY_CAMERA3_BUFFER);
}

extern "C" int32_t hook_returnBufferCheckedLocked_SS(
        void* self, const camera3_stream_buffer* buffer,
        int64_t timestamp, int64_t readoutTimestamp, int32_t output,
        int32_t transform, const void* surface_ids, void* release_fence_out) {
    return hook_return_buffer_checked_common(self, buffer, timestamp, readoutTimestamp,
            output, transform, surface_ids, release_fence_out, &g_slot_rbc_ss, "RBC_SS",
            RbcAbi::WITH_READOUT_AND_TRANSFORM);
}

typedef void (*proc_cap_t)(void*, const camera3_capture_result*);

extern "C" void hook_proc_camera3(void* states, const camera3_capture_result* result) {
    static int s_proc_trace = 0;
    bool trace = s_proc_trace < 3;
    if (trace) {
        s_proc_trace++;
        diag_log("★ PROC enter result=%p meta=%p outputs=%u out=%p\n",
                 (void*)result, result ? (void*)result->result : nullptr,
                 result ? result->num_output_buffers : 0,
                 result ? (void*)result->output_buffers : nullptr);
    }
    g_freq_proc.tick();
    tl_in_process_result = true;
    tl_replaced_count = 0;
    tl_replaced_seq = (result && g_shm) ?
            __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE) : 0;

    if (result && result->output_buffers && result->num_output_buffers <= 32) {
        for (uint32_t i = 0; i < result->num_output_buffers; i++) {
            const camera3_stream_buffer& out = result->output_buffers[i];
            if (out.status != 0 || !out.buffer || !*out.buffer) {
                if (buffer_log_once("PROC", out.buffer, "skip-output", out.status)) {
                    diag_log("★ BUFFER PROC skip output frame=%u index=%u status=%d stream=%p "
                             "buffer=%p handle=%p acquireFence=%d releaseFence=%d\n",
                             result->frame_number, i, out.status, out.stream, (void*)out.buffer,
                             out.buffer ? (const void*)*out.buffer : nullptr,
                             out.acquire_fence, out.release_fence);
                }
                continue;
            }

            auto* anwb = (NativeWindowBufferLayout*)((char*)out.buffer -
                         offsetof(NativeWindowBufferLayout, handle));
            // AOSP 本身使用 container_of(buffer, ANativeWindowBuffer, handle)。
            // 同时校验 magic 和 handle 回指，布局不符时安全跳过而不是写错地址。
            if (anwb->common.magic != ANDROID_NATIVE_BUFFER_MAGIC ||
                anwb->handle != *out.buffer) {
                if (buffer_log_once("PROC", out.buffer, "invalid-layout")) {
                    diag_log("★ PROC skip invalid ANWB layout frame=%u index=%u stream=%p "
                             "buffer=%p magic=0x%x anwbHandle=%p bufferHandle=%p\n",
                             result->frame_number, i, out.stream, (void*)out.buffer,
                             anwb->common.magic, (void*)anwb->handle, (void*)*out.buffer);
                }
                continue;
            }
            // 每个输出项都用自己的 camera_stream 解析 ID，禁止把首路流的身份、
            // 格式或 fence 复用到同帧的 Analysis/Preview 其他输出。
            StreamRouteInfo route = {};
            StreamRouteDecision decision = route_stream_for_replace(
                    out.stream, nullptr, "PROC", route);
            const void* streamObj = route.stream_obj ? route.stream_obj :
                    (g_stream_cast ? g_stream_cast(out.stream) : nullptr);
            log_stream_info(streamObj, "PROC");
            if (decision == STREAM_ROUTE_REJECT) continue;
            if (buffer_log_once("PROC", anwb, "enter")) {
                diag_log("★ BUFFER PROC enter anwb=%p frame=%u fence=%d streamId=%d analysis=%d procHits=%u\n",
                         (void*)anwb, result->frame_number, out.release_fence,
                         route.id, (int)route.analysis_candidate, route.proc_hits);
            }
            bool pixelWritten = false;
            bool replaced = replace_anwb(anwb, out.release_fence, "PROC",
                                         route.rgba_layout_check, &route, &pixelWritten);
            log_stream_replace_result("PROC", route, anwb, result->frame_number,
                                      (int)i, out.release_fence, replaced, pixelWritten);
        }
    } else if (result && result->num_output_buffers > 0 &&
               buffer_log_once("PROC", result, "invalid-output-list",
                               (int)result->num_output_buffers)) {
        diag_log("★ PROC INVALID_OUTPUT_LIST frame=%u outputs=%u out=%p; "
                 "no output write, original chain preserved\n",
                 result->frame_number, result->num_output_buffers,
                 (void*)result->output_buffers);
    }

    proc_cap_t orig = (proc_cap_t)g_slot_proc.orig_fn;
    if (!orig) {
        diag_log("★ PROC orig is null; skip replacement call\n");
        tl_in_process_result = false;
        tl_replaced_count = 0;
        tl_replaced_seq = 0;
        return;
    }
    if (trace) diag_log("★ PROC before orig\n");
    orig(states, result);
    if (trace) diag_log("★ PROC after orig\n");
    tl_in_process_result = false;
    tl_replaced_count = 0;
    tl_replaced_seq = 0;
}

// ─── ELF 符号查找 ────────────────────────────────────────────────────────
static uintptr_t get_lib_base(const char* lib_name) {
    FILE* f = fopen("/proc/self/maps", "r"); if (!f) return 0;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (!strstr(line, lib_name)) continue;
        uintptr_t base = strtoull(line, nullptr, 16);
        fclose(f); return base;
    }
    fclose(f); return 0;
}

static char* get_lib_path(const char* lib_name, char* out, size_t out_len) {
    FILE* f = fopen("/proc/self/maps", "r"); if (!f) return nullptr;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (!strstr(line, lib_name)) continue;
        char* p = strrchr(line, ' '); if (!p) continue; p++;
        size_t len = strlen(p);
        while (len > 0 && (p[len - 1] == '\n' || p[len - 1] == '\r')) p[--len] = 0;
        snprintf(out, out_len, "%s", p);
        fclose(f); return out;
    }
    fclose(f); return nullptr;
}

static int find_symbols_substr(const char* lib_name, const char* substr,
                               uintptr_t* out, int max_out,
                               char names[][256]) {
    int count = 0;
    uintptr_t base = get_lib_base(lib_name); if (!base) return 0;
    char path[512]; if (!get_lib_path(lib_name, path, sizeof(path))) return 0;
    int fd = open(path, O_RDONLY); if (fd < 0) return 0;
    struct stat st; fstat(fd, &st);
    void* elf = mmap(nullptr, st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd); if (elf == MAP_FAILED) return 0;

    Elf64_Ehdr* ehdr = (Elf64_Ehdr*)elf;
    if (memcmp(ehdr->e_ident, ELFMAG, SELFMAG) == 0 &&
        ehdr->e_ident[EI_CLASS] == ELFCLASS64) {

        Elf64_Shdr* shdrs = (Elf64_Shdr*)((char*)elf + ehdr->e_shoff);
        Elf64_Shdr* shstr_hdr = &shdrs[ehdr->e_shstrndx];
        const char* shstr = (char*)elf + shstr_hdr->sh_offset;
        const char* SEC[] = {".dynsym", ".symtab"};
        const char* STR[] = {".dynstr", ".strtab"};

        for (int pass = 0; pass < 2; pass++) {
            Elf64_Shdr *sym_hdr = nullptr, *str_hdr = nullptr;
            for (int i = 0; i < ehdr->e_shnum; i++) {
                const char* n = shstr + shdrs[i].sh_name;
                if (strcmp(n, SEC[pass]) == 0) sym_hdr = &shdrs[i];
                if (strcmp(n, STR[pass]) == 0) str_hdr = &shdrs[i];
            }
            if (!sym_hdr || !str_hdr) continue;

            Elf64_Sym* syms = (Elf64_Sym*)((char*)elf + sym_hdr->sh_offset);
            const char* strs = (char*)elf + str_hdr->sh_offset;
            int nsym = sym_hdr->sh_size / sizeof(Elf64_Sym);

            for (int i = 0; i < nsym; i++) {
                if (syms[i].st_value == 0) continue;
                const char* n = strs + syms[i].st_name;
                if (!strstr(n, substr)) continue;
                uintptr_t addr = base + syms[i].st_value;
                // .dynsym 与 .symtab 经常同时导出同一函数；按运行时地址去重，
                // 候选数量不再把同一条符号重复计算成多个重载。
                bool duplicate = false;
                int stored = count < max_out ? count : max_out;
                for (int j = 0; j < stored; j++) {
                    if (out[j] == addr) { duplicate = true; break; }
                }
                if (duplicate) continue;
                if (count < max_out) {
                    out[count] = addr;
                    if (names) {
                        strncpy(names[count], n, 255);
                        names[count][255] = 0;
                    }
                }
                count++;
            }
        }
    }
    munmap(elf, st.st_size);
    return count;
}

static bool has_pc_relative_insn(uintptr_t target, int n_insn) {
    for (int i = 0; i < n_insn; i++) {
        uint32_t insn = *(const uint32_t*)(target + i * 4);
        if ((insn & 0x9F000000u) == 0x90000000u) return true;
        if ((insn & 0x9F000000u) == 0x10000000u) return true;
        if ((insn & 0xFC000000u) == 0x14000000u) return true;
        if ((insn & 0xFC000000u) == 0x94000000u) return true;
        if ((insn & 0xFF000010u) == 0x54000000u) return true;
        if ((insn & 0x7E000000u) == 0x34000000u) return true;
        if ((insn & 0x7E000000u) == 0x35000000u) return true;
        if ((insn & 0x3F000000u) == 0x18000000u) return true;
    }
    return false;
}

static bool resolve_b_target(uintptr_t target, uintptr_t* out_target) {
    for (int i = 0; i < 4; i++) {
        uint32_t insn = *(const uint32_t*)(target + i * 4);
        if ((insn & 0xFC000000u) == 0x14000000u ||
            (insn & 0xFC000000u) == 0x94000000u) {
            int32_t imm26 = (int32_t)(insn & 0x03FFFFFFu);
            if (imm26 & 0x02000000) imm26 |= 0xFC000000;
            // AArch64 B/BL 以当前指令地址为基准，不是 PC+4。
            // 多加 4 会跳过被跟随函数的第一条指令，破坏 PAC/BTI/栈序言。
            uintptr_t pc = target + i * 4;
            intptr_t offset = (intptr_t)imm26 * 4;
            *out_target = pc + offset;
            return true;
        }
    }
    return false;
}

static bool install_hook(HookSlot* slot, uintptr_t target, void* hook_fn,
                         const char* name, int depth = 0) {
    if (depth > 4) { diag_log("★ [%s] depth>4\n", name); return false; }
    if (!target) { diag_log("★ [%s] target=0\n", name); return false; }
    if (slot->installed) return true;

    if (hook_has_pac_prologue(target)) {
        uint32_t first = *(const uint32_t*)target;
        diag_log("★ [%s] PAC @ 0x%lx (insn=0x%08x) — 允许\n",
                 name, (unsigned long)target, first);
    }
    if ((target & 3) != 0) { diag_log("★ [%s] not aligned\n", name); return false; }

    if (has_pc_relative_insn(target, 4)) {
        diag_log("★ [%s] PC-relative @ 0x%lx — follow B (d=%d)\n",
                 name, (unsigned long)target, depth);
        uintptr_t next = 0;
        if (resolve_b_target(target, &next)) {
            uintptr_t base = get_lib_base("libcameraservice.so");
            if (base && next > base && next < base + 0x4000000) {
                diag_log("★ [%s] follow B: 0x%lx -> 0x%lx\n",
                         name, (unsigned long)target, (unsigned long)next);
                return install_hook(slot, next, hook_fn, name, depth + 1);
            }
        }
        return false;
    }

    // 每个 Hook 独享一整页 trampoline：先把 16 字节原指令副本和跳回指令写入，
    // 再将本页改成 RX，最后才改目标函数入口。旧实现共用 RW 页，先改入口、
    // 1 秒后才统一 mprotect(RX)，期间 cameraserver 其他线程命中 Hook 会跳到
    // 不可执行页直接崩溃。独立页也避免后续 mprotect 影响已经生效的 trampoline。
    size_t pageSize = hook_page_size();
    uint8_t* tramp = (uint8_t*)mmap(nullptr, pageSize, PROT_READ | PROT_WRITE,
                                    MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (tramp == MAP_FAILED) {
        diag_log("★ [%s] trampoline mmap failed: %s\n", name, strerror(errno));
        return false;
    }
    memcpy(slot->backup, (void*)target, HOOK_STUB_SIZE);
    hook_make_trampoline(target, slot->backup, tramp);
    if (mprotect(tramp, pageSize, PROT_READ | PROT_EXEC) != 0) {
        diag_log("★ [%s] trampoline mprotect RX failed: %s\n", name, strerror(errno));
        munmap(tramp, pageSize);
        return false;
    }
    __asm__ __volatile__("dsb ish; isb" ::: "memory");

    if (hook_install(target, (uintptr_t)hook_fn, slot->backup)) {
        slot->target_addr = target;
        slot->orig_fn = (void*)tramp;
        slot->installed = true;
        diag_log("★ [%s] installed @ 0x%lx (orig=%p, d=%d)\n",
                 name, (unsigned long)target, (void*)tramp, depth);
        return true;
    }
    munmap(tramp, pageSize);
    diag_log("★ [%s] hook_install FAILED @ 0x%lx\n",
             name, (unsigned long)target);
    return false;
}

// ─── 共享内存 ────────────────────────────────────────────────────────────
static bool open_shared_memory() {
    int fd = open(VCAM_SHM_PATH, O_RDWR);
    if (fd < 0) { diag_log("FAIL open shm: %s\n", strerror(errno)); return false; }
    struct stat st; fstat(fd, &st);
    g_shm_size = st.st_size;
    g_shm = (VCamShm*)mmap(nullptr, g_shm_size,
                            PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (g_shm == MAP_FAILED) {
        diag_log("FAIL mmap shm\n"); g_shm = nullptr; return false;
    }
    if (g_shm->magic != VCAM_MAGIC) {
        diag_log("FAIL shm magic=0x%x\n", g_shm->magic);
        munmap(g_shm, g_shm_size); g_shm = nullptr; return false;
    }
    // 握手顺序：先写 pid，再发布 ABI。App 只有看到完整握手才会复用旧 Hook，
    // 不会因为 dlopen 返回已有 handle、构造函数没有重新执行而误判注入成功。
    __atomic_store_n(&g_shm->hook_pid, (int32_t)getpid(), __ATOMIC_RELEASE);
    __atomic_store_n(&g_shm->hook_abi, VCAM_HOOK_ABI, __ATOMIC_RELEASE);
    diag_log("SHM OK inode=%lu size=%zu dim=%dx%d fmt=%d enabled=%d write_seq=%u read_seq=%u\n",
             (unsigned long)st.st_ino, g_shm_size,
             g_shm->width, g_shm->height, g_shm->format, g_shm->enabled,
             (unsigned)__atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE),
             (unsigned)__atomic_load_n(&g_shm->read_seq, __ATOMIC_ACQUIRE));
    return true;
}

static void* find_exact_symbol(const char* exactName) {
    uintptr_t syms[4] = {};
    char names[4][256] = {};
    int n = find_symbols_substr("libcameraservice.so", exactName, syms, 4, names);
    for (int i = 0; i < n && i < 4; i++) {
        if (strcmp(names[i], exactName) == 0) return (void*)syms[i];
    }
    return nullptr;
}

static void load_stream_info_symbols() {
    g_stream_cast = (StreamCast_t)find_exact_symbol(
            "_ZN7android7camera313Camera3Stream4castEPNS0_13camera_streamE");
    g_stream_getId = (StreamGetInt_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream5getIdEv");
    g_stream_getFormat = (StreamGetInt_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream9getFormatEv");
    g_stream_getWidth = (StreamGetUint_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream8getWidthEv");
    g_stream_getHeight = (StreamGetUint_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream9getHeightEv");
    g_stream_getUsage = (StreamGetUsage_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream8getUsageEv");
    g_stream_getOriginalFormat = (StreamGetInt_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream17getOriginalFormatEv");
    g_stream_isFormatOverridden = (StreamIsFormatOverridden_t)find_exact_symbol(
            "_ZNK7android7camera313Camera3Stream18isFormatOverriddenEv");
    g_stream_setFormatOverride = (StreamSetFormatOverride_t)find_exact_symbol(
            "_ZN7android7camera313Camera3Stream17setFormatOverrideEb");
    g_stream_setUsage = (StreamSetUsage_t)find_exact_symbol(
            "_ZN7android7camera313Camera3Stream8setUsageEm");
    diag_log("★ STREAM syms cast=%p id=%p fmt=%p wh=%p/%p usage=%p "
             "originalFmt=%p isOverride=%p setOverride=%p setUsage=%p\n",
             (void*)g_stream_cast, (void*)g_stream_getId,
             (void*)g_stream_getFormat, (void*)g_stream_getWidth,
             (void*)g_stream_getHeight, (void*)g_stream_getUsage,
             (void*)g_stream_getOriginalFormat, (void*)g_stream_isFormatOverridden,
             (void*)g_stream_setFormatOverride, (void*)g_stream_setUsage);
}

// ─── 安装 configureStreams 流清单 hooks ─────────────────────────────────
static void install_stream_config_hooks() {
    void* start = find_exact_symbol(
            "_ZN7android7camera313Camera3Stream18startConfigurationEv");
    void* finish = find_exact_symbol(
            "_ZN7android7camera313Camera3Stream19finishConfigurationEPb");
    if (start) {
        install_hook(&g_slot_cfg_start, (uintptr_t)start, (void*)hook_startConfiguration,
                     "CFG_StartConfiguration");
    }
    if (finish) {
        install_hook(&g_slot_cfg_finish, (uintptr_t)finish, (void*)hook_finishConfiguration,
                     "CFG_FinishConfiguration");
    }
    if (!start || !finish) {
        diag_log("★ CFG hooks incomplete start=%p finish=%p; PROC runtime recovery remains active\n",
                 start, finish);
    }
}

static void install_aidl_config_hook() {
    uintptr_t syms[8] = {};
    char names[8][256] = {};
    int n = find_symbols_substr(
            "libcameraservice.so",
            "17AidlCamera3Device16AidlHalInterface16configureStreams",
            syms, 8, names);
    diag_log("★ AIDL configureStreams candidates=%d\n", n);
    for (int i = 0; i < n && i < 8; i++) {
        diag_log("★ AIDL CFG CANDIDATE %s @ 0x%lx\n",
                 names[i], (unsigned long)syms[i]);
    }
    // 只有唯一、真实的 AidlHalInterface::configureStreams 符号才可安装；
    // 多个候选或符号缺失都保持 2.0.72 原行为，不猜测重载 ABI。
    if (n == 1 && syms[0]) {
        install_hook(&g_slot_cfg_aidl, syms[0],
                     (void*)hook_aidlConfigureStreams,
                     "CFG_AidlConfigureStreams");
    } else {
        diag_log("★ AIDL CFG not installed; unique symbol required\n");
    }
}

// ─── 安装 QBC hooks ──────────────────────────────────────────────────────
static void install_qbc_hook() {
    uintptr_t syms[16];
    char names[16][256];
    memset(names, 0, sizeof(names));

    int n = find_symbols_substr("libcameraservice.so",
                                 "queueBufferToConsumer", syms, 16, names);
    diag_log("★ queueBufferToConsumer: %d candidates\n", n);

    uintptr_t addr_os = 0, addr_ss = 0;
    for (int i = 0; i < n && i < 16; i++) {
        if (strstr(names[i], "Camera3SharedOutputStream")) {
            addr_ss = syms[i];
            diag_log("★ SS MATCH: %s @ 0x%lx\n",
                     names[i], (unsigned long)addr_ss);
        } else if (strstr(names[i], "Camera3OutputStream")) {
            addr_os = syms[i];
            diag_log("★ OS MATCH: %s @ 0x%lx\n",
                     names[i], (unsigned long)addr_os);
        }
    }

    if (addr_ss) {
        install_hook(&g_slot_qbc_ss, addr_ss,
                     (void*)hook_queueBufferToConsumer_SS,
                     "QBC_Shared");
    }
    if (addr_os) {
        install_hook(&g_slot_qbc_os, addr_os,
                     (void*)hook_queueBufferToConsumer_OS,
                     "QBC_Output");
    }
}

static void install_rbc_hook() {
    static constexpr const char* OS_WITH_READOUT =
        "_ZN7android7camera319Camera3OutputStream25returnBufferCheckedLockedERKNS0_20camera_stream_bufferEllbiRKNSt3__16vectorImNS5_9allocatorImEEEEPNS_2spINS_5FenceEEE";
    static constexpr const char* OS_NO_READOUT =
        "_ZN7android7camera319Camera3OutputStream25returnBufferCheckedLockedERKNS0_20camera_stream_bufferElbRKNSt3__16vectorImNS5_9allocatorImEEEEPNS_2spINS_5FenceEEE";
    static constexpr const char* OS_LEGACY =
        "_ZN7android7camera319Camera3OutputStream25returnBufferCheckedLockedERK21camera3_stream_bufferxbRKNSt3__16vectorIjNS5_9allocatorIjEEEEPNS_2spINS_5FenceEEE";
    static constexpr const char* SS_WITH_READOUT =
        "_ZN7android7camera325Camera3SharedOutputStream25returnBufferCheckedLockedERKNS0_20camera_stream_bufferEllbiRKNSt3__16vectorImNS5_9allocatorImEEEEPNS_2spINS_5FenceEEE";

    uintptr_t syms[16] = {};
    char names[16][256];
    memset(names, 0, sizeof(names));
    int n = find_symbols_substr("libcameraservice.so",
                                 "returnBufferCheckedLocked", syms, 16, names);
    diag_log("★ returnBufferCheckedLocked: %d unique candidates\n", n);
    for (int i = 0; i < n && i < 16; i++) {
        diag_log("★ RBC CANDIDATE %s @ 0x%lx\n", names[i], (unsigned long)syms[i]);
    }
    auto exact = [&](const char* signature) -> uintptr_t {
        for (int i = 0; i < n && i < 16; i++) {
            if (strcmp(names[i], signature) == 0) return syms[i];
        }
        return 0;
    };

    uintptr_t addr_os = exact(OS_WITH_READOUT);
    uintptr_t addr_os_nr = exact(OS_NO_READOUT);
    uintptr_t addr_os_legacy = exact(OS_LEGACY);
    uintptr_t addr_ss = exact(SS_WITH_READOUT);
    diag_log("★ RBC SELECT withReadout=0x%lx noReadout=0x%lx legacy=0x%lx shared=0x%lx\n",
             (unsigned long)addr_os, (unsigned long)addr_os_nr,
             (unsigned long)addr_os_legacy, (unsigned long)addr_ss);
    if (addr_os) {
        install_hook(&g_slot_rbc_os, addr_os,
                     (void*)hook_returnBufferCheckedLocked_OS,
                     "RBC_Output");
    }
    if (addr_os_nr) {
        install_hook(&g_slot_rbc_os_no_readout, addr_os_nr,
                     (void*)hook_returnBufferCheckedLocked_OS_NoReadout,
                     "RBC_Output_NoReadout");
    }
    if (addr_os_legacy) {
        install_hook(&g_slot_rbc_os_legacy, addr_os_legacy,
                     (void*)hook_returnBufferCheckedLocked_OS_Legacy,
                     "RBC_Output_Legacy");
    }
    if (addr_ss) {
        install_hook(&g_slot_rbc_ss, addr_ss,
                     (void*)hook_returnBufferCheckedLocked_SS,
                     "RBC_Shared");
    }
    if (!addr_os && !addr_os_nr && !addr_os_legacy && !addr_ss) {
        diag_log("★ RBC unavailable; PROC/QBC paths remain active\n");
    }
}

static void install_proc_hook() {
    uintptr_t syms[32];
    char names[32][256];
    memset(names, 0, sizeof(names));

    int n = find_symbols_substr("libcameraservice.so",
                                 "processCaptureResult", syms, 32, names);
    diag_log("★ processCaptureResult: %d candidates\n", n);

    uintptr_t chosen = 0;
    // Android 16：camera3 命名空间自由函数；Android 15：Camera3Device 成员函数。
    const char* prefixes[] = {
        "_ZN7android7camera320processCaptureResult",
        "_ZN7android13Camera3Device20processCaptureResult"
    };
    for (int pass = 0; pass < 2 && !chosen; pass++) {
        for (int i = 0; i < n && i < 32; i++) {
            // 只接受 const C result 指针参数，排除 HIDL hidl_vec 同名重载。
            if (strncmp(names[i], prefixes[pass], strlen(prefixes[pass])) == 0 &&
                strstr(names[i], "PK") && strstr(names[i], "capture_result")) {
                chosen = syms[i];
                diag_log("★ PROC MATCHED: %s\n", names[i]);
                break;
            }
        }
    }
    if (chosen) {
        install_hook(&g_slot_proc, chosen, (void*)hook_proc_camera3,
                     "ProcCap_camera3");
    } else {
        diag_log("★ PROC no compatible C-result symbol; QBC remains active\n");
    }
}

// ─── 入口 ────────────────────────────────────────────────────────────────
__attribute__((constructor))
static void vcam_hook_init() {
    diag_log("=== START pid=%d build=2.0.80-foreground-seamless-loop-photo ===\n", getpid());

    load_ahb_symbols();

    if (!open_shared_memory()) return;

    load_stream_info_symbols();

    install_stream_config_hooks();

    install_aidl_config_hook();

    install_qbc_hook();

    install_rbc_hook();

    install_proc_hook();

    diag_log("=== DONE CFG_Start=%d CFG_Finish=%d AIDL_CFG=%d QBC_OS=%d QBC_SS=%d "
             "RBC_OS=%d RBC_OS_NR=%d RBC_OS_OLD=%d RBC_SS=%d ProcCap=%d ===\n",
             (int)g_slot_cfg_start.installed,
             (int)g_slot_cfg_finish.installed,
             (int)g_slot_cfg_aidl.installed,
             (int)g_slot_qbc_os.installed,
             (int)g_slot_qbc_ss.installed,
             (int)g_slot_rbc_os.installed,
             (int)g_slot_rbc_os_no_readout.installed,
             (int)g_slot_rbc_os_legacy.installed,
             (int)g_slot_rbc_ss.installed,
             (int)g_slot_proc.installed);
}

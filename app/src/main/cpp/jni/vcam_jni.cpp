// vcam_jni.cpp
// shm 里存 NV12（Y + interleaved UV），不做 RGBA 转换
// 由 camera_hook.cpp 的 replace_anwb_yuv 负责 NV12 → AHB(YCbCr_420_888)

#include <jni.h>
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <android/log.h>

#define TAG "vcam_jni"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

#define VCAM_SHM_PATH   "/data/local/tmp/vcam_shm"
#define VCAM_MAGIC      0x4D414356u

#define VCAM_FMT_RGBA   1
#define VCAM_FMT_NV12   2

// 与 Android MediaFormat 的颜色元数据数值一致；0 表示源未声明。
#define VCAM_COLOR_STANDARD_UNKNOWN 0
#define VCAM_COLOR_RANGE_UNKNOWN    0

#define MAX_FRAME_PIXELS (1920LL * 1080LL)
#define NV12_BYTES(w, h) ((size_t)(w) * (size_t)(h) * 3 / 2)

struct VCamShm {
    volatile uint32_t magic;
    volatile int32_t  enabled;
    volatile int32_t  width;
    volatile int32_t  height;
    volatile int32_t  format;      // 2 = NV12
    volatile int32_t  mirror;
    volatile uint32_t write_seq;
    volatile uint32_t read_seq;
    // generation 防止清帧／切换视频后 Hook 复用上一代完整帧。
    volatile uint32_t generation;
    volatile int32_t  color_standard;
    volatile int32_t  color_range;
    volatile int32_t  rotation;     // 用户显示旋转：0/90/180/270，先旋转再镜像
    uint8_t  _pad[464];
    uint8_t  frame[0];
};
static_assert(offsetof(VCamShm, rotation) == 44, "VCamShm rotation ABI mismatch");
static_assert(offsetof(VCamShm, frame) == 512, "VCamShm ABI mismatch");

static VCamShm* g_shm = nullptr;
static size_t g_shm_size = 0;
static uint32_t g_generation = 0;

static bool checked_nv12_size(int width, int height, size_t* out_bytes) {
    if (!out_bytes || width <= 0 || height <= 0 || (width & 1) || (height & 1)) return false;
    int64_t pixels = (int64_t)width * (int64_t)height;
    if (pixels <= 0 || pixels > MAX_FRAME_PIXELS) return false;
    *out_bytes = (size_t)pixels * 3 / 2;
    return true;
}

static bool ensure_shm(int width, int height) {
    size_t requested_bytes = 0;
    if (!checked_nv12_size(width, height, &requested_bytes)) {
        LOGE("invalid NV12 shm dim (even, <=1920x1080 required): %dx%d", width, height);
        return false;
    }

    // 一次映射到允许的最大容量。运行中切换视频只更新帧头和数据，不能 unlink/reopen：
    // cameraserver 已映射旧 inode，重建文件会让 App 与 Hook 永久读写不同对象。
    const size_t reserved_bytes = (size_t)MAX_FRAME_PIXELS * 3 / 2;
    size_t need_size = 512 + reserved_bytes;

    if (g_shm) {
        munmap(g_shm, g_shm_size);
        g_shm = nullptr;
        g_shm_size = 0;
    }

    unlink(VCAM_SHM_PATH);

    int fd = open(VCAM_SHM_PATH, O_RDWR | O_CREAT, 0777);
    if (fd < 0) { LOGE("open shm failed: %s", strerror(errno)); return false; }
    if (ftruncate(fd, (off_t)need_size) < 0) {
        LOGE("ftruncate failed"); close(fd); return false;
    }
    fchmod(fd, 0777);

    g_shm = (VCamShm*)mmap(nullptr, need_size, PROT_READ | PROT_WRITE,
                            MAP_SHARED, fd, 0);
    struct stat st{};
    fstat(fd, &st);
    close(fd);

    if (g_shm == MAP_FAILED) {
        LOGE("mmap shm failed: %s", strerror(errno));
        g_shm = nullptr; g_shm_size = 0; return false;
    }

    g_shm_size       = need_size;
    g_shm->magic     = VCAM_MAGIC;
    g_shm->enabled   = 0;
    g_shm->width     = width;
    g_shm->height    = height;
    g_shm->format    = VCAM_FMT_NV12;   // ★ NV12
    g_shm->mirror    = 0;
    g_shm->rotation  = 0;
    g_shm->write_seq = 0;
    g_shm->read_seq  = 0;
    g_generation++;
    if (g_generation == 0) g_generation = 1;
    g_shm->generation = g_generation;
    g_shm->color_standard = VCAM_COLOR_STANDARD_UNKNOWN;
    g_shm->color_range = VCAM_COLOR_RANGE_UNKNOWN;

    LOGI("APP shm: inode=%lu size=%zu initial=%dx%d initialBytes=%zu reservedBytes=%zu fmt=NV12 generation=%u",
         (unsigned long)st.st_ino, need_size, width, height, requested_bytes, reserved_bytes,
         (unsigned)g_shm->generation);
    return true;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeInit(JNIEnv*, jclass, jint width, jint height) {
    return ensure_shm(width, height) ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeSetEnabled(JNIEnv*, jclass, jboolean enabled) {
    if (g_shm) {
        __atomic_store_n(&g_shm->enabled, enabled ? 1 : 0, __ATOMIC_RELEASE);
        LOGI("VCam enabled=%d", (int)enabled);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeSetMirror(JNIEnv*, jclass, jboolean mirror) {
    if (g_shm) g_shm->mirror = mirror ? 1 : 0;
}

extern "C" JNIEXPORT void JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeSetRotation(JNIEnv*, jclass, jint degrees) {
    if (!g_shm) return;
    int normalized = degrees % 360;
    if (normalized < 0) normalized += 360;
    if (normalized != 90 && normalized != 180 && normalized != 270) normalized = 0;
    g_shm->rotation = normalized;
}

extern "C" JNIEXPORT void JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeClearFrame(JNIEnv*, jclass) {
    if (g_shm && g_shm->magic == VCAM_MAGIC) {
        // 先让序号变为无帧，再推进代次。Hook 在任何交错过渡点都不会把
        // 上一代缓存误认为本代正在发布的帧。
        __atomic_store_n(&g_shm->write_seq, 0u, __ATOMIC_RELEASE);
        g_generation++;
        if (g_generation == 0) g_generation = 1;
        __atomic_store_n(&g_shm->generation, g_generation, __ATOMIC_RELEASE);
        __atomic_store_n(&g_shm->read_seq, 0u, __ATOMIC_RELEASE);
        LOGI("nativeClearFrame: write_seq reset generation=%u", (unsigned)g_generation);
    }
}

// 独立发布函数便于主机侧直接验证：所有校验都在推进 write_seq 之前完成。
static bool publish_nv12_frame(const void* data, size_t data_size, int width, int height,
                               int color_standard, int color_range) {
    if (!g_shm || g_shm->magic != VCAM_MAGIC || !data) return false;

    size_t nv12_bytes = 0;
    if (!checked_nv12_size(width, height, &nv12_bytes)) {
        LOGE("invalid NV12 frame dim: %dx%d", width, height);
        return false;
    }
    if (data_size < nv12_bytes) {
        LOGE("NV12 input too small: got=%zu need=%zu", data_size, nv12_bytes);
        return false;
    }

    size_t shm_capacity = g_shm_size > 512 ? (g_shm_size - 512) : 0;
    if (nv12_bytes > shm_capacity) {
        LOGE("NV12 too large: need=%zu cap=%zu (%dx%d)",
             nv12_bytes, shm_capacity, width, height);
        return false;
    }

    // 简易 seqlock：奇数=发布中，偶数=完整帧。Hook 端跳过发布中的半帧。
    uint32_t oldSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
    uint32_t completeSeq = (oldSeq + 2) & ~1u;
    if (completeSeq < 2) completeSeq = 2;
    __atomic_store_n(&g_shm->write_seq, completeSeq - 1, __ATOMIC_RELEASE);

    memcpy(g_shm->frame, data, nv12_bytes);
    g_shm->width  = width;
    g_shm->height = height;
    g_shm->format = VCAM_FMT_NV12;
    g_shm->color_standard = color_standard;
    g_shm->color_range = color_range;
    __atomic_store_n(&g_shm->write_seq, completeSeq, __ATOMIC_RELEASE);

    static int publishCount = 0;
    int count = __atomic_add_fetch(&publishCount, 1, __ATOMIC_RELAXED);
    if (count == 1 || count % 120 == 0) {
        LOGI("APP publish count=%d seq=%u dim=%dx%d read_seq=%u color=%d/%d generation=%u",
             count, (unsigned)completeSeq, width, height,
             (unsigned)__atomic_load_n(&g_shm->read_seq, __ATOMIC_ACQUIRE),
             color_standard, color_range, (unsigned)g_shm->generation);
    }
    return true;
}

// 主机回归沿用未知色彩元数据的四参数入口；生产 JNI 使用下面的六参数入口。
static bool publish_nv12_frame(const void* data, size_t data_size, int width, int height) {
    return publish_nv12_frame(data, data_size, width, height,
                              VCAM_COLOR_STANDARD_UNKNOWN, VCAM_COLOR_RANGE_UNKNOWN);
}

// ★ 直接 memcpy 完整 NV12 到 shm（不做转换）。
extern "C" JNIEXPORT jboolean JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeWriteFrameYUV(
    JNIEnv* env, jclass,
    jbyteArray data, jint width, jint height,
    jint colorStandard, jint colorRange) {

    if (!env || !data) return JNI_FALSE;
    jsize array_len = env->GetArrayLength(data);
    if (array_len < 0) return JNI_FALSE;
    jbyte* buf = env->GetByteArrayElements(data, nullptr);
    if (!buf) return JNI_FALSE;

    bool ok = publish_nv12_frame(buf, (size_t)array_len, width, height,
                                 colorStandard, colorRange);
    env->ReleaseByteArrayElements(data, buf, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeWriteFrame(
    JNIEnv*, jclass, jbyteArray, jint, jint) {
    return JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeDestroy(JNIEnv*, jclass) {
    if (g_shm) {
        g_shm->enabled = 0;
        g_shm->magic = 0;
        munmap(g_shm, g_shm_size);
        g_shm = nullptr; g_shm_size = 0;
    }
    LOGI("nativeDestroy");
}

extern "C" JNIEXPORT jint JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeGetReadSeq(JNIEnv*, jclass) {
    if (!g_shm) return -1;
    return (jint)__atomic_load_n(&g_shm->read_seq, __ATOMIC_ACQUIRE);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_nvshen_chmp4_VCamManager_nativeGetWriteSeq(JNIEnv*, jclass) {
    if (!g_shm) return -1;
    return (jint)__atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
}

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <sys/eventfd.h>

#include "camera_hook_under_test.cpp"

#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "CHECK failed at line %d: %s\n", __LINE__, #cond); return false; \
} } while (0)

struct PlaneMem {
    std::vector<uint8_t> bytes;
    uint8_t* data = nullptr;
    explicit PlaneMem(size_t needed = 0) : bytes(needed + 32, 0xA5) {
        data = bytes.data() + 16;
    }
    bool guards() const {
        for (size_t i = 0; i < 16; i++) {
            if (bytes[i] != 0xA5 || bytes[bytes.size() - 1 - i] != 0xA5) return false;
        }
        return true;
    }
};

struct FakeAHB {
    AHBDesc desc{};
    AHBPlanes planes{};
    LegacyYcbcr legacy{};
    void* rgbaData = nullptr;
    int lockPlanesResult = 0;
};

struct FakeAnwb {
    NativeWindowBufferLayout base{};
    FakeAHB* ahb = nullptr;
};

static int g_lockCalls = 0;
static int g_lockPlanesCalls = 0;
static int g_legacyLockCalls = 0;
static int g_ahbUnlockCalls = 0;
static int g_gbUnlockCalls = 0;
static int g_procOriginalCalls = 0;
static int g_qbcOriginalCalls = 0;
static int g_rbcOriginalCalls = 0;
static int g_lastFence = -999;
static uint64_t g_lastUsage = 0;
static uint32_t g_lastLegacyUsage = 0;
static bool g_lockFenceWasDup = false;
static bool g_procOriginalFencesValid = false;
static bool g_qbcOriginalFenceValid = false;
static bool g_originalCallsQbc = true;
static int32_t g_qbcOriginalResult = 0;
static int32_t g_rbcOriginalResult = 0;
static FakeAnwb* g_currentAnwb = nullptr;
static std::vector<int> g_originalFenceFds;
static bool g_mutate_source_during_lock = false;

static void publish_source_fill_for_test(uint8_t value) {
    uint32_t oldSeq = __atomic_load_n(&g_shm->write_seq, __ATOMIC_ACQUIRE);
    __atomic_store_n(&g_shm->write_seq, oldSeq + 1, __ATOMIC_RELEASE);
    std::memset(g_shm->frame, value, g_shm_size - 512);
    __atomic_store_n(&g_shm->write_seq, oldSeq + 2, __ATOMIC_RELEASE);
}
static void maybe_mutate_source_during_lock() {
    if (!g_mutate_source_during_lock) return;
    g_mutate_source_during_lock = false;
    publish_source_fill_for_test(0xD3);
}

static int make_fence() {
    return eventfd(0, EFD_CLOEXEC);
}
static bool valid_fd(int fd) {
    return fd >= 0 && fcntl(fd, F_GETFD) >= 0;
}
static void consume_lock_fence(int fence) {
    g_lastFence = fence;
    g_lockFenceWasDup = g_originalFenceFds.empty() ? fence < 0 :
            fence >= 0 && std::find(g_originalFenceFds.begin(),
                                    g_originalFenceFds.end(), fence) == g_originalFenceFds.end();
    // 与 AOSP GraphicBuffer::lockAsync* 一样，锁接管并关闭输入 fd。
    if (fence >= 0) close(fence);
}
static void expect_original_fence(int fd) {
    g_originalFenceFds.clear();
    if (fd >= 0) g_originalFenceFds.push_back(fd);
}

static void* fake_get_hb(void* anwb) {
    return anwb ? ((FakeAnwb*)anwb)->ahb : nullptr;
}
static void fake_describe(const void* ahb, void* out) {
    *(AHBDesc*)out = ((const FakeAHB*)ahb)->desc;
}
static int32_t fake_lock(void* ahb, uint64_t usage, int32_t fence, const void*, void** out) {
    g_lockCalls++;
    g_lastUsage = usage;
    consume_lock_fence(fence);
    maybe_mutate_source_during_lock();
    *out = ((FakeAHB*)ahb)->rgbaData;
    return *out ? 0 : -1;
}
static int32_t fake_lock_planes(void* ahb, uint64_t usage, int32_t fence, const void*, void* out) {
    g_lockCalls++;
    g_lockPlanesCalls++;
    g_lastUsage = usage;
    consume_lock_fence(fence);
    maybe_mutate_source_during_lock();
    FakeAHB* fake = (FakeAHB*)ahb;
    if (fake->lockPlanesResult != 0) {
        *(AHBPlanes*)out = {};
        return fake->lockPlanesResult;
    }
    *(AHBPlanes*)out = fake->planes;
    return 0;
}
static int32_t fake_gb_lock_ycbcr(void* ahb, uint32_t usage, void* out, int32_t fence) {
    g_legacyLockCalls++;
    g_lastLegacyUsage = usage;
    consume_lock_fence(fence);
    *(LegacyYcbcr*)out = ((FakeAHB*)ahb)->legacy;
    return 0;
}
static void fake_unlock(void*, int32_t*) { g_ahbUnlockCalls++; }
static int32_t fake_gb_unlock(void*) { g_gbUnlockCalls++; return 0; }

static std::vector<uint8_t> g_sourceStorage;
static uint32_t g_test_generation = 0;

static void setup_source(int w, int h, int format = VCAM_FMT_NV12) {
    size_t frameBytes = (size_t)w * h * (format == VCAM_FMT_RGBA ? 4 : 3 / 2.0);
    g_sourceStorage.assign(512 + frameBytes, 0);
    g_shm = (VCamShm*)g_sourceStorage.data();
    g_shm_size = g_sourceStorage.size();
    g_shm->magic = VCAM_MAGIC;
    g_shm->enabled = 1;
    g_shm->width = w;
    g_shm->height = h;
    g_shm->format = format;
    g_shm->mirror = 0;
    g_shm->rotation = 0;
    g_shm->write_seq = 2;
    g_shm->read_seq = 0;
    g_test_generation++;
    if (g_test_generation == 0) g_test_generation = 1;
    g_shm->generation = g_test_generation;
    g_shm->color_standard = VCAM_COLOR_STANDARD_UNKNOWN;
    g_shm->color_range = VCAM_COLOR_RANGE_UNKNOWN;
    if (format == VCAM_FMT_NV12) {
        for (int i = 0; i < w * h; i++) g_shm->frame[i] = (uint8_t)(i * 7 + 11);
        for (int i = 0; i < w * h / 2; i += 2) {
            g_shm->frame[w * h + i] = (uint8_t)(40 + i);
            g_shm->frame[w * h + i + 1] = (uint8_t)(180 - i);
        }
    } else {
        for (int i = 0; i < w * h * 4; i++) g_shm->frame[i] = (uint8_t)(i * 5 + 3);
    }
}

static void setup_fake(FakeAnwb& anwb, FakeAHB& ahb, int w, int h, uint32_t format) {
    std::memset(&anwb, 0, sizeof(anwb));
    std::memset(&ahb, 0, sizeof(ahb));
    anwb.base.common.magic = ANDROID_NATIVE_BUFFER_MAGIC;
    anwb.base.handle = (void*)0x1234;
    anwb.ahb = &ahb;
    ahb.desc.width = w;
    ahb.desc.height = h;
    ahb.desc.layers = 1;
    ahb.desc.format = format;
    ahb.desc.stride = w;
}

static bool test_planar_i420() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(10 * 5 + 8), u(6 * 2 + 4), v(5 * 2 + 4);
    ahb.planes.planeCount = 3;
    ahb.planes.planes[0] = {y.data, 1, 10};
    ahb.planes.planes[1] = {u.data, 1, 6};
    ahb.planes.planes[2] = {v.data, 1, 5};
    CHECK(replace_anwb(&anwb, -1, "TEST"));
    const uint8_t* srcY = g_shm->frame;
    const uint8_t* srcUV = srcY + 48;
    for (int r = 0; r < 6; r++) for (int x = 0; x < 8; x++)
        CHECK(y.data[r * 10 + x] == srcY[r * 8 + x]);
    for (int r = 0; r < 3; r++) for (int x = 0; x < 4; x++) {
        CHECK(u.data[r * 6 + x] == srcUV[r * 8 + x * 2]);
        CHECK(v.data[r * 5 + x] == srcUV[r * 8 + x * 2 + 1]);
    }
    CHECK(y.guards() && u.guards() && v.guards());
    return true;
}

static bool test_nv12_three_plane() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(10 * 2 + 8);
    ahb.planes.planeCount = 3;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 10};
    ahb.planes.planes[2] = {uv.data + 1, 2, 10};
    CHECK(replace_anwb(&anwb, -1, "TEST"));
    const uint8_t* srcUV = g_shm->frame + 48;
    for (int r = 0; r < 3; r++) for (int x = 0; x < 4; x++) {
        CHECK(uv.data[r * 10 + x * 2] == srcUV[r * 8 + x * 2]);
        CHECK(uv.data[r * 10 + x * 2 + 1] == srcUV[r * 8 + x * 2 + 1]);
    }
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_nv21_and_two_plane() {
    for (int mode = 0; mode < 2; mode++) {
        setup_source(8, 6);
        FakeAnwb anwb; FakeAHB ahb;
        setup_fake(anwb, ahb, 8, 6, 0x23);
        PlaneMem y(48), uv(8 * 3);
        ahb.planes.planeCount = mode == 0 ? 3 : 2;
        ahb.planes.planes[0] = {y.data, 1, 8};
        if (mode == 0) {
            ahb.planes.planes[1] = {uv.data + 1, 2, 8};
            ahb.planes.planes[2] = {uv.data, 2, 8};
        } else {
            ahb.planes.planes[1] = {uv.data, 2, 8};
        }
        CHECK(replace_anwb(&anwb, -1, "TEST"));
        const uint8_t* srcUV = g_shm->frame + 48;
        for (int i = 0; i < 24; i++) {
            uint8_t expected = mode == 0 ? srcUV[i ^ 1] : srcUV[i];
            CHECK(uv.data[i] == expected);
        }
        CHECK(y.guards() && uv.guards());
    }
    return true;
}

static bool test_rgba_scale_mirror() {
    for (uint32_t format : {uint32_t(1), uint32_t(0x22)}) {
        setup_source(8, 6);
        g_shm->mirror = 1;
        FakeAnwb anwb; FakeAHB ahb;
        setup_fake(anwb, ahb, 4, 4, format);
        ahb.desc.stride = 6;
        PlaneMem rgba(24 * 3 + 16);
        if (format == 1) {
            ahb.rgbaData = rgba.data;
        } else {
            ahb.planes.planeCount = 1;
            ahb.planes.planes[0] = {rgba.data, 4, 24};
        }
        CHECK(replace_anwb(&anwb, -1, "TEST"));
        SourceFrame src;
        CHECK(snapshot_source(src));
        // 8x6 → 4x4 先左右居中裁成 6x6，再铺满；镜像在裁切后的
        // 显示 X 方向应用。四行都必须有源画面，不存在填黑行。
        const int expectedX[4] = {6, 5, 3, 2};
        const int expectedY[4] = {0, 1, 3, 4};
        for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) {
            uint8_t* d = rgba.data + y * 24 + x * 4;
            uint8_t r, g, b;
            read_source_rgba(src, expectedX[x], expectedY[y], r, g, b);
            CHECK(d[0] == r && d[1] == g && d[2] == b && d[3] == 255);
        }
        CHECK(rgba.guards());
    }
    return true;
}

static bool test_center_crop_nv12_aspect_fill() {
    setup_source(12, 8);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 4, 4, 0x23);
    PlaneMem y(16), uv(8);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 4};
    ahb.planes.planes[1] = {uv.data, 2, 4};

    SourceFrame src;
    CHECK(snapshot_source(src));
    ScaleGeometry geometry = make_scale_geometry(src, 4, 4);
    // 12x8 → 4x4：左右各裁两列，取中间 8x8 后缩放到 4x4。
    CHECK(geometry.cropX == 2 && geometry.cropY == 0);
    CHECK(geometry.cropW == 8 && geometry.cropH == 8);
    CHECK(replace_anwb(&anwb, -1, "TEST_CENTER_CROP"));

    const int expectedX[4] = {2, 4, 6, 8};
    const int expectedY[4] = {0, 2, 4, 6};
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) {
        CHECK(y.data[r * 4 + c] == g_shm->frame[expectedY[r] * 12 + expectedX[c]]);
    }
    const uint8_t* srcUV = g_shm->frame + 12 * 8;
    for (int r = 0; r < 2; r++) for (int c = 0; c < 2; c++) {
        int mappedX = scale_x(geometry, c * 2, 4);
        int mappedY = scale_y(geometry, r * 2, 4);
        size_t srcPos = (size_t)(mappedY / 2) * 12 + (size_t)(mappedX / 2) * 2;
        CHECK(uv.data[r * 4 + c * 2] == srcUV[srcPos]);
        CHECK(uv.data[r * 4 + c * 2 + 1] == srcUV[srcPos + 1]);
    }
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_portrait_crop_and_rotation_mirror_coordinates() {
    SourceFrame src = {};
    src.width = 720;
    src.height = 1280;
    src.format = VCAM_FMT_NV12;
    ScaleGeometry crop = make_scale_geometry(src, 640, 480);
    // 720x1280 → 640x480：取中间 720x540，不保留任何黑边。
    CHECK(crop.cropW == 720 && crop.cropH == 540);
    CHECK(crop.cropX == 0 && crop.cropY == 370);
    CHECK(scale_x(crop, 0, 640) == 0 && scale_x(crop, 639, 640) == 718);
    CHECK(scale_y(crop, 0, 480) == 370 && scale_y(crop, 479, 480) == 908);
    CHECK(scale_x(crop, -1, 640) == -1 && scale_y(crop, 480, 480) == -1);

    // 真机相同的手动 270° 场景：旋转后为 1280x720，再居中裁成 960x720。
    src.rotation = 270;
    ScaleGeometry rotatedCrop = make_scale_geometry(src, 640, 480);
    CHECK(rotatedCrop.cropW == 960 && rotatedCrop.cropH == 720);
    CHECK(rotatedCrop.cropX == 160 && rotatedCrop.cropY == 0);

    SourceFrame directional = {};
    directional.width = 4;
    directional.height = 2;
    directional.format = VCAM_FMT_NV12;
    const int expected[4][4] = {
        {0, 0, 3, 1}, // 0°：dst(0,0) 与 dst(3,1)
        {0, 1, 3, 0}, // 90°：dst(0,0) 与 dst(1,3)
        {3, 1, 0, 0}, // 180°：dst(0,0) 与 dst(3,1)
        {3, 0, 0, 1}, // 270°：dst(0,0) 与 dst(1,3)
    };
    const int rotations[4] = {0, 90, 180, 270};
    for (int i = 0; i < 4; i++) {
        directional.rotation = rotations[i];
        directional.mirror = false;
        int dstW = (i & 1) ? 2 : 4;
        int dstH = (i & 1) ? 4 : 2;
        ScaleGeometry g = make_scale_geometry(directional, dstW, dstH);
        int sx = -1, sy = -1;
        source_coordinates(g, scale_x(g, 0, dstW), scale_y(g, 0, dstH), sx, sy);
        CHECK(sx == expected[i][0] && sy == expected[i][1]);
        source_coordinates(g, scale_x(g, dstW - 1, dstW),
                           scale_y(g, dstH - 1, dstH), sx, sy);
        CHECK(sx == expected[i][2] && sy == expected[i][3]);
    }

    // 90° 后做显示方向镜像：顺时针结果的 e,a / f,b / g,c / h,d
    // 应变为 a,e / b,f / c,g / d,h，左上角回到源 (0,0)。
    directional.rotation = 90;
    directional.mirror = true;
    ScaleGeometry mirrored = make_scale_geometry(directional, 2, 4);
    int sx = -1, sy = -1;
    source_coordinates(mirrored, scale_x(mirrored, 0, 2),
                       scale_y(mirrored, 0, 4), sx, sy);
    CHECK(sx == 0 && sy == 0);
    return true;
}

static bool test_rotation_90_nv12_real_output() {
    setup_source(4, 2);
    g_shm->rotation = 90;
    FakeAnwb anwb;
    FakeAHB ahb;
    setup_fake(anwb, ahb, 2, 4, 0x23);
    PlaneMem y(8), uv(4);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 2};
    ahb.planes.planes[1] = {uv.data, 2, 2};
    CHECK(replace_anwb(&anwb, -1, "TEST_ROTATE_90"));
    // src = a b c d / e f g h；顺时针 90° 必须是 e a / f b / g c / h d。
    const int expected[8] = {4, 0, 5, 1, 6, 2, 7, 3};
    for (int i = 0; i < 8; i++) {
        CHECK(y.data[i] == g_shm->frame[expected[i]]);
    }
    // 若误走 directNv12，上述顺序会保持 a b c d / e f g h 并在这里失败。
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_known_rgb_and_continuous_frames() {
    setup_source(4, 4);
    g_shm->color_range = VCAM_COLOR_RANGE_FULL;
    for (int i = 0; i < 16; i++) g_shm->frame[i] = 100;
    std::memset(g_shm->frame + 16, 128, 8);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 4, 4, 1);
    PlaneMem rgba(64);
    ahb.rgbaData = rgba.data;
    CHECK(replace_anwb(&anwb, -1, "TEST"));
    for (int i = 0; i < 16; i++) {
        CHECK(rgba.data[i * 4] == 100 && rgba.data[i * 4 + 1] == 100 &&
              rgba.data[i * 4 + 2] == 100 && rgba.data[i * 4 + 3] == 255);
    }

    setup_source(8, 6);
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 8};
    for (int frame = 0; frame < 1000; frame++) {
        g_shm->write_seq = 2 + frame * 2;
        g_shm->frame[frame % 48] ^= 1;
        CHECK(replace_anwb(&anwb, -1, "TEST"));
        CHECK(y.data[frame % 48] == g_shm->frame[frame % 48]);
    }
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_skip_unsafe_states() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x21); // JPEG BLOB
    int before = g_lockCalls;
    CHECK(!replace_anwb(&anwb, -1, "TEST"));
    CHECK(g_lockCalls == before);
    ahb.desc.format = 0x23;
    g_shm->write_seq = 3; // 发布中的半帧
    CHECK(!replace_anwb(&anwb, -1, "TEST"));
    CHECK(g_lockCalls == before);
    return true;
}

static bool test_stable_source_snapshot_during_publication() {
    setup_source(8, 6);
    const size_t frameBytes = 8 * 6 * 3 / 2;
    std::vector<uint8_t> original(g_shm->frame, g_shm->frame + frameBytes);
    SourceFrame snapshot;
    CHECK(snapshot_source(snapshot));
    CHECK(snapshot.seq == 2 && snapshot.data != g_shm->frame);
    publish_source_fill_for_test(0xD3);
    CHECK(g_shm->write_seq == 4);
    // 后续发布不能回写已经取得的快照。
    CHECK(std::memcmp(snapshot.data, original.data(), frameBytes) == 0);

    setup_source(8, 6);
    original.assign(g_shm->frame, g_shm->frame + frameBytes);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 8};

    // 模拟取得快照后、CPU 写目标期间另一线程发布新帧。目标必须完整使用
    // 快照 seq=2，read_seq 不得冒充新发布的 seq=4。
    g_mutate_source_during_lock = true;
    CHECK(replace_anwb(&anwb, -1, "TEST_SNAPSHOT"));
    CHECK(!g_mutate_source_during_lock);
    CHECK(g_shm->write_seq == 4 && g_shm->read_seq == 2);
    CHECK(std::memcmp(y.data, original.data(), 48) == 0);
    CHECK(std::memcmp(uv.data, original.data() + 48, 24) == 0);
    CHECK(y.guards() && uv.guards());

    // 下一次发布进入奇数窗口且共享内存已被部分覆盖时，目标只能继续使用
    // 已验证的 seq=2 完整快照，不能读取半帧，也不能保留真实相机内容。
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    __atomic_store_n(&g_shm->write_seq, 3u, __ATOMIC_RELEASE);
    std::memset(g_shm->frame, 0xE7, frameBytes);
    int before = g_lockCalls;
    CHECK(replace_anwb(&anwb, -1, "TEST_SNAPSHOT"));
    CHECK(g_lockCalls == before + 1);
    CHECK(g_shm->read_seq == 2);
    CHECK(std::memcmp(y.data, original.data(), 48) == 0);
    CHECK(std::memcmp(uv.data, original.data() + 48, 24) == 0);
    for (size_t i = 0; i < frameBytes; i++) CHECK(g_shm->frame[i] == 0xE7);
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_cross_thread_last_complete_reuse() {
    setup_source(8, 6);
    const size_t frameBytes = 8 * 6 * 3 / 2;
    std::vector<uint8_t> original(g_shm->frame, g_shm->frame + frameBytes);
    SourceFrame published;
    CHECK(snapshot_source(published)); // 同时发布本线程和全局完整快照。

    __atomic_store_n(&g_shm->write_seq, 3u, __ATOMIC_RELEASE);
    std::memset(g_shm->frame, 0xE1, frameBytes);
    bool ok = false;
    bool usedLastComplete = false;
    uint32_t reusedSeq = 0;
    std::vector<uint8_t> reused;
    std::thread worker([&]() {
        SourceFrame out;
        SnapshotFailure failure = SNAPSHOT_OK;
        ok = snapshot_source(out, &failure, true, &usedLastComplete);
        if (ok) {
            reusedSeq = out.seq;
            reused.assign(out.data, out.data + frameBytes);
        }
    });
    worker.join();
    CHECK(ok && usedLastComplete && reusedSeq == 2);
    CHECK(reused == original); // 新线程不能因没有 thread_local 缓存而透出真实帧。
    return true;
}

static bool test_generation_reset_rejects_previous_complete_frame() {
    setup_source(8, 6);
    g_shm->color_standard = VCAM_COLOR_STANDARD_BT709;
    g_shm->color_range = VCAM_COLOR_RANGE_LIMITED;
    SourceFrame cached;
    CHECK(snapshot_source(cached));
    CHECK(cached.seq == 2 && cached.color_standard == VCAM_COLOR_STANDARD_BT709 &&
          cached.color_range == VCAM_COLOR_RANGE_LIMITED);

    // nativeClearFrame 的发布协议：先 seq=0，再推进 generation。即使同一地址
    // 紧接着出现 seq=3，也绝不能使用上一代 seq=2 的视频帧。
    __atomic_store_n(&g_shm->write_seq, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_shm->generation, g_shm->generation + 1, __ATOMIC_RELEASE);
    __atomic_store_n(&g_shm->write_seq, 3u, __ATOMIC_RELEASE);
    std::memset(g_shm->frame, 0x91, 8 * 6 * 3 / 2);
    SourceFrame out;
    SnapshotFailure failure = SNAPSHOT_OK;
    CHECK(!snapshot_source(out, &failure, true));
    CHECK(failure == SNAPSHOT_NOT_READY);

    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    int before = g_lockCalls;
    CHECK(!replace_anwb(&anwb, -1, "TEST_GENERATION_RESET"));
    CHECK(g_lockCalls == before);
    return true;
}

static bool test_video_color_range_and_matrix() {
    auto makeFrame = [](uint8_t y, uint8_t u, uint8_t v, int standard, int range) {
        SourceFrame src = {};
        src.width = 2;
        src.height = 2;
        src.format = VCAM_FMT_NV12;
        src.data = new uint8_t[6]{y, y, y, y, u, v};
        src.color_standard = standard;
        src.color_range = range;
        return src;
    };
    auto checkRed = [&](uint8_t y, uint8_t u, uint8_t v, int standard) {
        SourceFrame src = makeFrame(y, u, v, standard, VCAM_COLOR_RANGE_LIMITED);
        uint8_t r, g, b;
        read_source_rgba(src, 0, 0, r, g, b);
        delete[] src.data;
        CHECK(r >= 253 && g <= 2 && b <= 2);
        return true;
    };

    // 三组分别是有限范围 BT.601、BT.709、BT.2020 的红色编码。
    CHECK(checkRed(81, 90, 240, VCAM_COLOR_STANDARD_BT601_NTSC));
    CHECK(checkRed(63, 102, 240, VCAM_COLOR_STANDARD_BT709));
    CHECK(checkRed(74, 97, 240, VCAM_COLOR_STANDARD_BT2020));

    // 未声明元数据时使用有限范围 BT.601：视频黑／白电平是 16／235。
    SourceFrame black = makeFrame(16, 128, 128, VCAM_COLOR_STANDARD_UNKNOWN,
                                  VCAM_COLOR_RANGE_UNKNOWN);
    SourceFrame white = makeFrame(235, 128, 128, VCAM_COLOR_STANDARD_UNKNOWN,
                                  VCAM_COLOR_RANGE_UNKNOWN);
    SourceFrame fullGray = makeFrame(100, 128, 128, VCAM_COLOR_STANDARD_UNKNOWN,
                                     VCAM_COLOR_RANGE_FULL);
    uint8_t r, g, b;
    read_source_rgba(black, 0, 0, r, g, b);
    CHECK(r == 0 && g == 0 && b == 0);
    read_source_rgba(white, 0, 0, r, g, b);
    CHECK(r == 255 && g == 255 && b == 255);
    read_source_rgba(fullGray, 0, 0, r, g, b);
    CHECK(r == 100 && g == 100 && b == 100);
    delete[] black.data;
    delete[] white.data;
    delete[] fullGray.data;
    return true;
}

// 独立复刻 AOSP 布局，不能用被测代码自己的 camera3_* 类型构造输入。
// 这样一旦生产结构字段错位，测试会真实暴露漏替换或越界，而不是同步犯错。
struct AospStreamBuffer {
    void* stream;
    const void** buffer;
    int status;
    int acquire_fence;
    int release_fence;
};
struct AospCaptureResult {
    uint32_t frame_number;
    const void* result;
    uint32_t num_output_buffers;
    const AospStreamBuffer* output_buffers;
    const AospStreamBuffer* input_buffer;
    uint32_t partial_result;
};
static_assert(sizeof(AospStreamBuffer) == 32, "AOSP stream buffer test ABI");
static_assert(offsetof(AospStreamBuffer, status) == 16, "AOSP status offset");
static_assert(offsetof(AospStreamBuffer, acquire_fence) == 20, "AOSP acquire offset");
static_assert(offsetof(AospStreamBuffer, release_fence) == 24, "AOSP release offset");
static_assert(sizeof(AospCaptureResult) == 48, "AOSP capture result test ABI");
static_assert(offsetof(AospCaptureResult, result) == 8, "AOSP metadata offset");
static_assert(offsetof(AospCaptureResult, output_buffers) == 24, "AOSP outputs offset");
static_assert(offsetof(AospCaptureResult, input_buffer) == 32, "AOSP input offset");
static_assert(offsetof(AospCaptureResult, partial_result) == 40, "AOSP partial offset");

// 独立的 camera_stream 前缀与 Camera3Stream 假对象，覆盖 configureStreams 建表。
struct FakeHalStream {
    int stream_type;
    uint32_t width;
    uint32_t height;
    int format;
    uint32_t usage;
    uint32_t max_buffers;
    void* object;
};
struct FakeStreamObject {
    int id;
    FakeHalStream hal;
    uint64_t usage;
    int originalFormat;
    bool formatOverridden;
};
static_assert(offsetof(FakeHalStream, width) == 4, "test HAL width offset");
static_assert(offsetof(FakeHalStream, format) == 12, "test HAL format offset");
static_assert(offsetof(FakeHalStream, usage) == 16, "test HAL usage offset");

static void init_fake_stream(FakeStreamObject& obj, int id, int type, int format,
                             uint64_t usage, uint32_t width = 8, uint32_t height = 6) {
    std::memset(&obj, 0, sizeof(obj));
    obj.id = id;
    obj.usage = usage;
    obj.originalFormat = format;
    obj.formatOverridden = false;
    obj.hal.stream_type = type;
    obj.hal.width = width;
    obj.hal.height = height;
    obj.hal.format = format;
    obj.hal.usage = (uint32_t)usage;
    obj.hal.object = &obj;
}
static void* fake_stream_cast(void* hal) {
    return hal ? ((FakeHalStream*)hal)->object : nullptr;
}
static int fake_stream_id(const void* obj) { return ((const FakeStreamObject*)obj)->id; }
static int fake_stream_format(const void* obj) {
    return ((const FakeStreamObject*)obj)->hal.format;
}
static uint32_t fake_stream_width(const void* obj) {
    return ((const FakeStreamObject*)obj)->hal.width;
}
static uint32_t fake_stream_height(const void* obj) {
    return ((const FakeStreamObject*)obj)->hal.height;
}
static uint64_t fake_stream_usage(const void* obj) {
    return ((const FakeStreamObject*)obj)->usage;
}
static int fake_stream_original_format(const void* obj) {
    return ((const FakeStreamObject*)obj)->originalFormat;
}
static bool fake_stream_is_format_overridden(const void* obj) {
    return ((const FakeStreamObject*)obj)->formatOverridden;
}
static void fake_stream_set_format_override(void* obj, bool overridden) {
    ((FakeStreamObject*)obj)->formatOverridden = overridden;
}
static void fake_stream_set_usage(void* obj, uint64_t usage) {
    ((FakeStreamObject*)obj)->usage = usage;
}
static void reset_stream_routes_for_test() {
    pthread_mutex_lock(&g_stream_route_mutex);
    std::memset(g_stream_routes, 0, sizeof(g_stream_routes));
    pthread_mutex_unlock(&g_stream_route_mutex);
    pthread_mutex_lock(&g_rgba_layout_check_mutex);
    std::memset(g_rgba_layout_check_streams, 0, sizeof(g_rgba_layout_check_streams));
    g_rgba_layout_check_all = false;
    pthread_mutex_unlock(&g_rgba_layout_check_mutex);
}
static int g_cfgStartOriginalCalls = 0;
static int g_cfgFinishOriginalCalls = 0;
static int32_t g_cfgFinishOriginalResult = 0;
static bool g_cfgFinishMutateToVendor = false;

static void* cfg_start_original(void* self) {
    g_cfgStartOriginalCalls++;
    return self ? &((FakeStreamObject*)self)->hal : nullptr;
}
static int32_t cfg_finish_original(void* self, void* reconfigured) {
    g_cfgFinishOriginalCalls++;
    if (g_cfgFinishMutateToVendor && self) {
        auto* stream = (FakeStreamObject*)self;
        stream->hal.format = 0x7FA30C06;
        stream->hal.usage = 0x10020900;
        stream->usage = 0x10020900;
    }
    if (reconfigured) *(bool*)reconfigured = false;
    return g_cfgFinishOriginalResult;
}

static int g_aidlOriginalCalls = 0;
static bool g_aidlAcceptLinear = false;
static int g_aidlFirstEffectiveFormat = -1;
static uint64_t g_aidlFirstUsage = 0;
static bool g_aidlSawLinearRequest = false;
static bool g_aidlSawRestoredRequest = false;
static FakeStreamObject* g_aidlPreview = nullptr;
static int g_aidlSavedFormat = 0;
static uint64_t g_aidlSavedUsage = 0;
static bool g_aidlSavedOverride = false;

static int32_t aidl_configure_original(void*, const void*,
        CameraStreamConfigurationPrefix* config, const void*, int64_t) {
    g_aidlOriginalCalls++;
    if (!g_aidlPreview || !config) return -999;
    int effectiveFormat = g_aidlPreview->formatOverridden ?
            g_aidlPreview->originalFormat : g_aidlPreview->hal.format;
    if (g_aidlOriginalCalls == 1) {
        g_aidlFirstEffectiveFormat = effectiveFormat;
        g_aidlFirstUsage = g_aidlPreview->usage;
    }
    if (effectiveFormat == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 &&
        (g_aidlPreview->usage & GRALLOC_USAGE_SW_WRITE_OFTEN) != 0 &&
        (g_aidlPreview->usage & QCOM_USAGE_PRIVATE_ALLOC_UBWC) == 0) {
        g_aidlSawLinearRequest = true;
        if (!g_aidlAcceptLinear) return -22;
        g_aidlPreview->hal.format = AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420;
        g_aidlPreview->formatOverridden = false;
        return 0;
    }

    if (g_aidlOriginalCalls > 1 &&
        g_aidlPreview->hal.format == g_aidlSavedFormat &&
        g_aidlPreview->usage == g_aidlSavedUsage &&
        g_aidlPreview->formatOverridden == g_aidlSavedOverride) {
        g_aidlSawRestoredRequest = true;
    }
    // 模拟基线 HAL：PRIV 最终覆盖为 UBWC，并写回独立 mUsage。
    g_aidlPreview->hal.format = 0x7FA30C06;
    g_aidlPreview->usage = 0x10020900;
    g_aidlPreview->formatOverridden = true;
    return 0;
}

static void setup_aidl_stream_symbols() {
    g_stream_cast = fake_stream_cast;
    g_stream_getId = fake_stream_id;
    g_stream_getFormat = fake_stream_format;
    g_stream_getWidth = fake_stream_width;
    g_stream_getHeight = fake_stream_height;
    g_stream_getUsage = fake_stream_usage;
    g_stream_getOriginalFormat = fake_stream_original_format;
    g_stream_isFormatOverridden = fake_stream_is_format_overridden;
    g_stream_setFormatOverride = fake_stream_set_format_override;
    g_stream_setUsage = fake_stream_set_usage;
    g_slot_cfg_aidl.orig_fn = (void*)aidl_configure_original;
}

static void proc_original(void*, const camera3_capture_result* result) {
    g_procOriginalCalls++;
    g_procOriginalFencesValid = true;
    if (g_originalCallsQbc && g_currentAnwb) {
        int fence = -1;
        if (result && result->num_output_buffers > 0 && result->output_buffers &&
            result->output_buffers[0].release_fence >= 0) {
            fence = dup(result->output_buffers[0].release_fence);
        }
        hook_queueBufferToConsumer_OS(nullptr, nullptr, g_currentAnwb, fence, nullptr);
    }
    // 原相机链路在返回阶段接管原 release fence；先验证它没被 CPU 锁关闭。
    if (result && result->output_buffers) {
        for (uint32_t i = 0; i < result->num_output_buffers; i++) {
            int fd = result->output_buffers[i].release_fence;
            if (fd >= 0) {
                if (!valid_fd(fd)) g_procOriginalFencesValid = false;
                else close(fd);
            }
        }
    }
}
static int32_t qbc_original(void*, void**, void*, int32_t fence, const void*) {
    g_qbcOriginalCalls++;
    g_qbcOriginalFenceValid = fence < 0 || valid_fd(fence);
    if (fence >= 0) close(fence);
    return g_qbcOriginalResult;
}

static AospStreamBuffer make_aosp_output(FakeAnwb& anwb, int acquire, int release) {
    AospStreamBuffer out{};
    out.buffer = &anwb.base.handle;
    out.status = 0;
    out.acquire_fence = acquire;
    out.release_fence = release;
    return out;
}

static void expect_result_fences(const AospCaptureResult* result) {
    g_originalFenceFds.clear();
    if (!result || !result->output_buffers) return;
    for (uint32_t i = 0; i < result->num_output_buffers; i++) {
        int fd = result->output_buffers[i].release_fence;
        if (fd >= 0) g_originalFenceFds.push_back(fd);
    }
}

static void reset_proc_test(FakeAnwb* current, bool originalCallsQbc) {
    g_currentAnwb = current;
    g_originalCallsQbc = originalCallsQbc;
    g_slot_proc.orig_fn = (void*)proc_original;
    g_slot_qbc_os.orig_fn = (void*)qbc_original;
    g_lockCalls = g_procOriginalCalls = g_qbcOriginalCalls = 0;
    g_lastFence = -999;
    g_lockFenceWasDup = false;
    g_procOriginalFencesValid = false;
    g_qbcOriginalFenceValid = false;
    g_originalFenceFds.clear();
}

static void call_aosp_result(const AospCaptureResult* result) {
    hook_proc_camera3(nullptr, reinterpret_cast<const camera3_capture_result*>(result));
}

static bool test_standalone_qbc_and_vendor_format_guard() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 8};

    tl_in_process_result = false;
    tl_replaced_count = 0;
    tl_replaced_seq = 0;
    g_slot_qbc_os.orig_fn = (void*)qbc_original;
    g_lockCalls = g_qbcOriginalCalls = 0;
    int originalFence = make_fence();
    CHECK(valid_fd(originalFence));
    expect_original_fence(originalFence);
    CHECK(hook_queueBufferToConsumer_OS(nullptr, nullptr, &anwb, originalFence, nullptr) == 0);
    CHECK(g_qbcOriginalCalls == 1);
    CHECK(g_lockCalls == 1); // 不依赖 PROC，QBC 自己必须完成替换。
    CHECK(g_lockFenceWasDup); // 锁只能关闭 dup，原 QBC 仍须收到有效原 fd。
    CHECK(g_qbcOriginalFenceValid);
    CHECK(g_lastUsage == AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN);
    g_originalFenceFds.clear();
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);

    // 厂商 UBWC 不是线性 NV12：必须明确跳过，不能强写压缩 Buffer。
    ahb.desc.format = 0x7FA30C06;
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    g_lockCalls = g_qbcOriginalCalls = 0;
    g_qbcOriginalResult = -23;
    CHECK(hook_queueBufferToConsumer_OS(nullptr, nullptr, &anwb, -1, nullptr) == -23);
    g_qbcOriginalResult = 0;
    CHECK(g_qbcOriginalCalls == 1); // 原链路仍执行，不代表替换成功。
    CHECK(g_lockCalls == 0);
    CHECK(y.data[0] == 0x5C && uv.data[0] == 0x5C);
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_process_capture_result_and_dedup() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 8};

    AospStreamBuffer out = make_aosp_output(anwb, -1, make_fence());
    CHECK(valid_fd(out.release_fence));
    AospCaptureResult result{};
    result.frame_number = 7;
    result.num_output_buffers = 1;
    result.output_buffers = &out;

    // 纯 Buffer 回调：metadata 为空，partial_result 必须为 0。
    reset_proc_test(&anwb, true);
    expect_result_fences(&result);
    call_aosp_result(&result);
    CHECK(g_procOriginalCalls == 1);
    CHECK(g_qbcOriginalCalls == 1);
    CHECK(g_lockCalls == 1); // PROC 替换后，QBC 不重复写
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid && g_qbcOriginalFenceValid);
    CHECK(g_lastUsage == AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN);
    CHECK(!tl_in_process_result && tl_replaced_count == 0 && tl_replaced_seq == 0);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);

    // metadata + Buffer 同次返回：非空 metadata 不能被误认为输出数组。
    int metadataToken = 0;
    result.result = &metadataToken;
    result.partial_result = 1;
    std::memset(y.data, 0xA5, 48);
    std::memset(uv.data, 0xA5, 24);
    out.release_fence = make_fence();
    CHECK(valid_fd(out.release_fence));
    reset_proc_test(&anwb, true);
    expect_result_fences(&result);
    call_aosp_result(&result);
    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 1);
    CHECK(g_lockCalls == 1);
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid && g_qbcOriginalFenceValid);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);
    CHECK(!tl_in_process_result && tl_replaced_count == 0 && tl_replaced_seq == 0);
    return true;
}

static bool test_process_capture_result_multiple_and_safety() {
    setup_source(8, 6);
    FakeAnwb anwb[2]; FakeAHB ahb[2];
    PlaneMem y[2] = {PlaneMem(48), PlaneMem(48)};
    PlaneMem uv[2] = {PlaneMem(24), PlaneMem(24)};
    AospStreamBuffer out[2];
    for (int i = 0; i < 2; i++) {
        setup_fake(anwb[i], ahb[i], 8, 6, 0x23);
        ahb[i].planes.planeCount = 2;
        ahb[i].planes.planes[0] = {y[i].data, 1, 8};
        ahb[i].planes.planes[1] = {uv[i].data, 2, 8};
        out[i] = make_aosp_output(anwb[i], -1, make_fence());
        CHECK(valid_fd(out[i].release_fence));
    }

    int metadataToken = 0;
    AospCaptureResult result{};
    result.frame_number = 8;
    result.result = &metadataToken;
    result.num_output_buffers = 2;
    result.output_buffers = out;
    result.partial_result = 1;
    reset_proc_test(&anwb[0], true);
    expect_result_fences(&result);
    call_aosp_result(&result);
    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 1);
    CHECK(g_lockCalls == 2); // 两个 PROC 输出各写一次，第一个 QBC 去重
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid && g_qbcOriginalFenceValid);
    for (int i = 0; i < 2; i++) {
        CHECK(std::memcmp(y[i].data, g_shm->frame, 48) == 0);
        CHECK(std::memcmp(uv[i].data, g_shm->frame + 48, 24) == 0);
        CHECK(y[i].guards() && uv[i].guards());
    }

    // 仅 metadata，没有输出 Buffer：不锁 Buffer，但仍必须进入原函数。
    AospCaptureResult metadataOnly{};
    metadataOnly.result = &metadataToken;
    metadataOnly.partial_result = 1;
    reset_proc_test(nullptr, false);
    call_aosp_result(&metadataOnly);
    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 0 && g_lockCalls == 0);

    // 空结果指针同样不能阻止原函数执行。
    reset_proc_test(nullptr, false);
    call_aosp_result(nullptr);
    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 0 && g_lockCalls == 0);
    CHECK(!tl_in_process_result && tl_replaced_count == 0 && tl_replaced_seq == 0);

    // ERROR Buffer 不能写；真实布局中 status 位于 acquire/release 之前。
    out[0].status = 1;
    result.result = nullptr;
    result.num_output_buffers = 1;
    result.output_buffers = out;
    result.partial_result = 0;
    y[0].data[0] = 0x5C;
    out[0].release_fence = make_fence();
    CHECK(valid_fd(out[0].release_fence));
    reset_proc_test(&anwb[0], false);
    expect_result_fences(&result);
    call_aosp_result(&result);
    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 0 && g_lockCalls == 0);
    CHECK(g_procOriginalFencesValid);
    CHECK(y[0].data[0] == 0x5C);
    CHECK(!tl_in_process_result && tl_replaced_count == 0 && tl_replaced_seq == 0);
    return true;
}

static bool test_implementation_defined_ycbcr_fallback_and_fence_ownership() {
    for (int mode = 0; mode < 2; mode++) {
        setup_source(8, 6);
        FakeAnwb anwb; FakeAHB ahb;
        setup_fake(anwb, ahb, 8, 6, 0x22);
        PlaneMem ndkSingle(48), y(10 * 5 + 8), u(6 * 2 + 4), v(6 * 2 + 4);
        ahb.planes.planeCount = 1;
        ahb.planes.planes[0] = {ndkSingle.data, 1, 8};
        ahb.lockPlanesResult = mode == 0 ? 0 : -22;
        ahb.legacy.y = y.data;
        ahb.legacy.cb = u.data;
        ahb.legacy.cr = v.data;
        ahb.legacy.ystride = 10;
        ahb.legacy.cstride = 6;
        ahb.legacy.chroma_step = 1;

        int originalFence = make_fence();
        CHECK(valid_fd(originalFence));
        expect_original_fence(originalFence);
        g_lockCalls = g_legacyLockCalls = g_ahbUnlockCalls = g_gbUnlockCalls = 0;
        g_lastUsage = 0;
        g_lastLegacyUsage = 0;
        CHECK(replace_anwb(&anwb, originalFence, "TEST_PRIVATE"));
        CHECK(g_lockCalls == 1 && g_legacyLockCalls == 1);
        CHECK(g_ahbUnlockCalls == (mode == 0 ? 1 : 0));
        CHECK(g_gbUnlockCalls == 1);
        CHECK(g_lockFenceWasDup && valid_fd(originalFence));
        close(originalFence);
        g_originalFenceFds.clear();
        CHECK(g_lastUsage == AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN);
        CHECK(g_lastLegacyUsage == GRALLOC_USAGE_SW_WRITE_OFTEN);

        const uint8_t* srcY = g_shm->frame;
        const uint8_t* srcUV = srcY + 48;
        for (int r = 0; r < 6; r++) for (int x = 0; x < 8; x++)
            CHECK(y.data[r * 10 + x] == srcY[r * 8 + x]);
        for (int r = 0; r < 3; r++) for (int x = 0; x < 4; x++) {
            CHECK(u.data[r * 6 + x] == srcUV[r * 8 + x * 2]);
            CHECK(v.data[r * 6 + x] == srcUV[r * 8 + x * 2 + 1]);
        }
        CHECK(y.guards() && u.guards() && v.guards());
    }
    return true;
}

static int32_t rbc_original_body(const camera3_stream_buffer* buffer) {
    g_rbcOriginalCalls++;
    int fence = buffer ? buffer->release_fence : -1;
    g_procOriginalFencesValid = fence < 0 || valid_fd(fence);
    if (g_originalCallsQbc && g_currentAnwb) {
        int qbcFence = fence >= 0 ? dup(fence) : -1;
        hook_queueBufferToConsumer_OS(nullptr, nullptr, g_currentAnwb, qbcFence, nullptr);
    }
    if (fence >= 0) close(fence);
    return g_rbcOriginalResult;
}

static int32_t rbc_original(void*, const camera3_stream_buffer* buffer,
        int64_t, int64_t, int32_t, int32_t, const void*, void*) {
    return rbc_original_body(buffer);
}

static int32_t rbc_original_short(void*, const camera3_stream_buffer* buffer,
        int64_t, int32_t, const void*, void*) {
    return rbc_original_body(buffer);
}

static bool test_return_buffer_checked_covers_deferred_preview_and_dedup() {
    setup_source(8, 6);
    FakeAnwb anwb; FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 0x23);
    PlaneMem y(48), uv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {y.data, 1, 8};
    ahb.planes.planes[1] = {uv.data, 2, 8};
    AospStreamBuffer out = make_aosp_output(anwb, -1, make_fence());
    CHECK(valid_fd(out.release_fence));

    g_slot_rbc_os.orig_fn = (void*)rbc_original;
    reset_proc_test(&anwb, true);
    g_rbcOriginalCalls = 0;
    expect_original_fence(out.release_fence);
    hook_returnBufferCheckedLocked_OS(nullptr,
            reinterpret_cast<const camera3_stream_buffer*>(&out), 0, 0, 1, 0, nullptr, nullptr);
    CHECK(g_rbcOriginalCalls == 1 && g_qbcOriginalCalls == 1);
    CHECK(g_lockCalls == 1); // RBC 已写，嵌套 QBC 必须去重。
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid && g_qbcOriginalFenceValid);
    CHECK(!tl_in_return_buffer && tl_replaced_count == 0 && tl_replaced_seq == 0);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);

    // PreviewFrameSpacer/分流：原函数不再同步进入 QBC，RBC 自己也必须完成替换。
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    out.release_fence = make_fence();
    CHECK(valid_fd(out.release_fence));
    reset_proc_test(&anwb, false);
    g_rbcOriginalCalls = 0;
    g_rbcOriginalResult = -17;
    expect_original_fence(out.release_fence);
    CHECK(hook_returnBufferCheckedLocked_OS(nullptr,
            reinterpret_cast<const camera3_stream_buffer*>(&out),
            0, 0, 1, 0, nullptr, nullptr) == -17);
    g_rbcOriginalResult = 0;
    CHECK(g_rbcOriginalCalls == 1 && g_qbcOriginalCalls == 0 && g_lockCalls == 1);
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid);
    CHECK(!tl_in_return_buffer && tl_replaced_count == 0 && tl_replaced_seq == 0);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_return_buffer_checked_no_readout_and_legacy_variants() {
    for (int legacy = 0; legacy < 2; legacy++) {
        setup_source(8, 6);
        FakeAnwb anwb; FakeAHB ahb;
        setup_fake(anwb, ahb, 8, 6, 0x23);
        PlaneMem y(48), uv(24);
        ahb.planes.planeCount = 2;
        ahb.planes.planes[0] = {y.data, 1, 8};
        ahb.planes.planes[1] = {uv.data, 2, 8};
        AospStreamBuffer out = make_aosp_output(anwb, -1, make_fence());
        CHECK(valid_fd(out.release_fence));
        reset_proc_test(&anwb, false);
        g_rbcOriginalCalls = 0;
        expect_original_fence(out.release_fence);
        if (legacy == 0) {
            g_slot_rbc_os_no_readout.orig_fn = (void*)rbc_original_short;
            CHECK(hook_returnBufferCheckedLocked_OS_NoReadout(nullptr,
                    reinterpret_cast<const camera3_stream_buffer*>(&out),
                    0, 1, nullptr, nullptr) == 0);
        } else {
            g_slot_rbc_os_legacy.orig_fn = (void*)rbc_original_short;
            CHECK(hook_returnBufferCheckedLocked_OS_Legacy(nullptr,
                    reinterpret_cast<const camera3_stream_buffer*>(&out),
                    0, 1, nullptr, nullptr) == 0);
        }
        CHECK(g_rbcOriginalCalls == 1 && g_lockCalls == 1);
        CHECK(g_lockFenceWasDup && g_procOriginalFencesValid);
        CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
        CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);
        CHECK(y.guards() && uv.guards());
    }
    return true;
}

static bool test_stream_route_pointer_reuse_does_not_inherit_stale_capacity() {
    reset_stream_routes_for_test();
    StreamRouteInfo oldRoute = {};
    oldRoute.stream_obj = (void*)0x1000;
    oldRoute.hal_stream = nullptr;
    oldRoute.id = 1;
    oldRoute.width = 2560;
    oldRoute.height = 1440;
    oldRoute.format = AHARDWAREBUFFER_FORMAT_BLOB;
    oldRoute.buffer_size = 65536;
    CHECK(store_stream_route(oldRoute, false, false, false, nullptr));

    // 先只有对象身份的 QBC 记录仍可与后续完整身份合并。
    StreamRouteInfo found = {};
    CHECK(find_stream_route(nullptr, (void*)0x1000, found));
    CHECK(found.hal_stream == nullptr && found.buffer_size == 65536);
    oldRoute.hal_stream = (void*)0x2000;
    CHECK(store_stream_route(oldRoute, true, true, false, nullptr));
    CHECK(find_stream_route((void*)0x2000, (void*)0x1000, found));
    CHECK(found.hal_stream == (void*)0x2000 && found.buffer_size == 65536);

    // 同一对象地址被新会话复用，但 HAL 地址已改变：必须新建路由，不能继承
    // 旧会话的 65536 容量，也不能让旧路由成为对象查询的最新结果。
    StreamRouteInfo newRoute = {};
    newRoute.stream_obj = (void*)0x1000;
    newRoute.hal_stream = (void*)0x3000;
    newRoute.id = 1;
    newRoute.width = 1920;
    newRoute.height = 1080;
    newRoute.format = AHARDWAREBUFFER_FORMAT_BLOB;
    CHECK(store_stream_route(newRoute, true, true, false, nullptr));
    CHECK(find_stream_route((void*)0x3000, (void*)0x1000, found));
    CHECK(found.buffer_size == 0 && found.width == 1920 && found.height == 1080);
    CHECK(find_stream_route(nullptr, (void*)0x1000, found));
    CHECK(found.hal_stream == (void*)0x3000 && found.buffer_size == 0);
    CHECK(find_stream_route((void*)0x2000, (void*)0x1000, found));
    CHECK(found.hal_stream == (void*)0x2000 && found.buffer_size == 65536);

    // 两侧地址都复用且格式／尺寸也未变化时，AIDL 明确报告的新容量必须覆盖
    // 旧值；尤其 0 是“本次未提供”，不能重新继承旧会话容量。
    newRoute.buffer_size = 32768;
    CHECK(store_stream_route(newRoute, false, false, false, nullptr, nullptr, true));
    CHECK(find_stream_route((void*)0x3000, (void*)0x1000, found));
    CHECK(found.buffer_size == 32768);
    newRoute.buffer_size = 0;
    CHECK(store_stream_route(newRoute, false, false, false, nullptr, nullptr, true));
    CHECK(find_stream_route((void*)0x3000, (void*)0x1000, found));
    CHECK(found.buffer_size == 0);

    log_stream_replace_result("TEST", newRoute, nullptr, -1, -1, -1, true, true);
    log_stream_replace_result("TEST", newRoute, nullptr, -1, -1, -1, true, false);
    CHECK(find_stream_route((void*)0x3000, (void*)0x1000, found));
    CHECK(found.replace_attempts == 2 && found.replace_ok == 1 &&
          found.replace_dedup == 1 && found.replace_fail == 0);

    // 即使对象与 HAL 地址完全相同，格式／尺寸改变也不能继承旧 BLOB 容量。
    StreamRouteInfo changedRoute = newRoute;
    changedRoute.width = 1280;
    changedRoute.height = 720;
    changedRoute.format = AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420;
    CHECK(store_stream_route(changedRoute, true, true, false, nullptr));
    CHECK(find_stream_route((void*)0x3000, (void*)0x1000, found));
    CHECK(found.width == 1280 && found.height == 720 &&
          found.format == AHARDWAREBUFFER_FORMAT_Y8Cb8Cr8_420 &&
          found.buffer_size == 0 && found.replace_attempts == 0);
    return true;
}

static bool test_configure_streams_stream_id_routing_and_analysis_recovery() {
    setup_source(8, 6);
    reset_stream_routes_for_test();
    g_stream_cast = fake_stream_cast;
    g_stream_getId = fake_stream_id;
    g_stream_getFormat = fake_stream_format;
    g_stream_getWidth = fake_stream_width;
    g_stream_getHeight = fake_stream_height;
    g_stream_getUsage = fake_stream_usage;
    g_slot_cfg_start.orig_fn = (void*)cfg_start_original;
    g_slot_cfg_finish.orig_fn = (void*)cfg_finish_original;

    FakeStreamObject preview, analysis, jpeg;
    init_fake_stream(preview, 10, 0, 1, 0x100);       // GPU preview，不冒充 Analysis。
    init_fake_stream(analysis, 11, 0, 0x23, 0x3);    // YUV + CPU_READ：Analysis 候选。
    init_fake_stream(jpeg, 12, 0, 0x21, 0x3);        // JPEG 只允许带真实容量的专用写出。
    for (FakeStreamObject* stream : {&preview, &analysis, &jpeg}) {
        CHECK(hook_startConfiguration(stream) == &stream->hal);
        bool reconfigured = true;
        CHECK(hook_finishConfiguration(stream, &reconfigured) == 0);
        CHECK(!reconfigured);
    }

    StreamRouteInfo route = {};
    CHECK(find_stream_route(&analysis.hal, nullptr, route));
    CHECK(route.id == 11 && route.configured && route.analysis_candidate);
    CHECK(!route.runtime_recovery);
    CHECK(find_stream_route(&preview.hal, nullptr, route));
    CHECK(route.id == 10 && route.configured && !route.analysis_candidate);
    CHECK(route_stream_for_replace(&jpeg.hal, nullptr, "TEST", route) == STREAM_ROUTE_ALLOW);
    CHECK(route.buffer_size == 0); // 无 configureStreams 容量时仍失败关闭，不得猜容量。

    FakeAnwb anwb[3]; FakeAHB ahb[3];
    PlaneMem rgba(8 * 6 * 4), y(48), uv(24), jpegData(64);
    setup_fake(anwb[0], ahb[0], 8, 6, 1);
    ahb[0].rgbaData = rgba.data;
    setup_fake(anwb[1], ahb[1], 8, 6, 0x23);
    ahb[1].planes.planeCount = 2;
    ahb[1].planes.planes[0] = {y.data, 1, 8};
    ahb[1].planes.planes[1] = {uv.data, 2, 8};
    setup_fake(anwb[2], ahb[2], 8, 6, 0x21);
    ahb[2].rgbaData = jpegData.data;
    std::memset(jpegData.data, 0x5C, 64);

    FakeStreamObject* streams[3] = {&preview, &analysis, &jpeg};
    AospStreamBuffer out[3];
    for (int i = 0; i < 3; i++) {
        out[i] = make_aosp_output(anwb[i], -1, make_fence());
        CHECK(valid_fd(out[i].release_fence));
        out[i].stream = &streams[i]->hal;
    }
    AospCaptureResult result{};
    result.frame_number = 101;
    result.num_output_buffers = 3;
    result.output_buffers = out;
    reset_proc_test(nullptr, false);
    expect_result_fences(&result);
    call_aosp_result(&result);

    CHECK(g_procOriginalCalls == 1 && g_qbcOriginalCalls == 0);
    CHECK(g_lockCalls == 2); // Preview + Analysis；JPEG 容量未知，专用路径失败关闭且不锁。
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid);
    CHECK(rgba.data[3] == 255);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);
    for (int i = 0; i < 64; i++) CHECK(jpegData.data[i] == 0x5C);
    CHECK(rgba.guards() && y.guards() && uv.guards() && jpegData.guards());
    CHECK(find_stream_route(&analysis.hal, nullptr, route));
    CHECK(route.id == 11 && route.proc_hits == 1 && route.configured);
    CHECK(route.replace_attempts == 1 && route.replace_ok == 1 && route.replace_fail == 0);
    CHECK(!route.runtime_recovery);
    CHECK(route_stream_for_replace(nullptr, &analysis, "QBC_OS", route) == STREAM_ROUTE_ALLOW);
    CHECK(route.hal_stream == &analysis.hal && route.qbc_hits == 1);
    CHECK(route.replace_attempts == 1 && route.replace_ok == 1 && route.replace_fail == 0);
    CHECK(find_stream_route(&analysis.hal, nullptr, route));
    CHECK(route.hal_stream == &analysis.hal && route.proc_hits == 1 && route.qbc_hits == 1);
    CHECK(find_stream_route(&preview.hal, nullptr, route));
    CHECK(route.id == 10 && route.proc_hits == 1);

    // 白名单漏配恢复：该 Analysis 没有经过 start/finish hook，但 buffer 自带真实
    // camera_stream。PROC 必须补登记并替换，不能静默保留原画面。
    FakeStreamObject recovered;
    init_fake_stream(recovered, 13, 0, 0x23, 0x3);
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    AospStreamBuffer recoveredOut = make_aosp_output(anwb[1], -1, make_fence());
    CHECK(valid_fd(recoveredOut.release_fence));
    recoveredOut.stream = &recovered.hal;
    AospCaptureResult recoveredResult{};
    recoveredResult.frame_number = 102;
    recoveredResult.num_output_buffers = 1;
    recoveredResult.output_buffers = &recoveredOut;
    reset_proc_test(nullptr, false);
    expect_result_fences(&recoveredResult);
    call_aosp_result(&recoveredResult);
    CHECK(g_procOriginalCalls == 1 && g_lockCalls == 1);
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(uv.data, g_shm->frame + 48, 24) == 0);
    CHECK(find_stream_route(&recovered.hal, nullptr, route));
    CHECK(route.id == 13 && route.proc_hits == 1 && route.analysis_candidate);
    CHECK(route.runtime_recovery && !route.configured);
    CHECK(y.guards() && uv.guards());

    // RBC 正确归属：按 buffer 自己的 Analysis streamId 路由并使用其 release fence。
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    AospStreamBuffer rbcOut = make_aosp_output(anwb[1], -1, make_fence());
    CHECK(valid_fd(rbcOut.release_fence));
    rbcOut.stream = &analysis.hal;
    g_slot_rbc_os.orig_fn = (void*)rbc_original;
    reset_proc_test(nullptr, false);
    g_rbcOriginalCalls = 0;
    expect_original_fence(rbcOut.release_fence);
    hook_returnBufferCheckedLocked_OS(&analysis,
            reinterpret_cast<const camera3_stream_buffer*>(&rbcOut),
            0, 0, 1, 0, nullptr, nullptr);
    CHECK(g_rbcOriginalCalls == 1 && g_lockCalls == 1);
    CHECK(g_lockFenceWasDup && g_procOriginalFencesValid);
    CHECK(std::memcmp(y.data, g_shm->frame, 48) == 0);
    CHECK(find_stream_route(&analysis.hal, nullptr, route));
    CHECK(route.id == 11 && route.rbc_hits == 1);

    // 多流错配：this 属于 99，buffer 却属于 11，必须保留原帧并交回原函数。
    FakeStreamObject wrongReturnStream;
    init_fake_stream(wrongReturnStream, 99, 0, 0x23, 0x3);
    std::memset(y.data, 0x5C, 48);
    std::memset(uv.data, 0x5C, 24);
    rbcOut.release_fence = make_fence();
    CHECK(valid_fd(rbcOut.release_fence));
    reset_proc_test(nullptr, false);
    g_rbcOriginalCalls = 0;
    expect_original_fence(rbcOut.release_fence);
    hook_returnBufferCheckedLocked_OS(&wrongReturnStream,
            reinterpret_cast<const camera3_stream_buffer*>(&rbcOut),
            0, 0, 1, 0, nullptr, nullptr);
    CHECK(g_rbcOriginalCalls == 1 && g_lockCalls == 0);
    CHECK(g_procOriginalFencesValid);
    for (int i = 0; i < 48; i++) CHECK(y.data[i] == 0x5C);
    for (int i = 0; i < 24; i++) CHECK(uv.data[i] == 0x5C);
    CHECK(y.guards() && uv.guards());
    return true;
}

static bool test_config_original_boundaries_and_vendor_never_locked() {
    setup_source(8, 6);
    reset_stream_routes_for_test();
    g_stream_cast = fake_stream_cast;
    g_stream_getId = fake_stream_id;
    g_stream_getFormat = fake_stream_format;
    g_stream_getWidth = fake_stream_width;
    g_stream_getHeight = fake_stream_height;
    g_stream_getUsage = fake_stream_usage;
    g_slot_cfg_start.orig_fn = (void*)cfg_start_original;
    g_slot_cfg_finish.orig_fn = (void*)cfg_finish_original;
    g_cfgStartOriginalCalls = g_cfgFinishOriginalCalls = 0;
    g_cfgFinishOriginalResult = 0;
    g_cfgFinishMutateToVendor = false;

    // 原函数不改变流时，诊断 Hook 必须逐字节保持流对象不变。
    FakeStreamObject unchanged;
    init_fake_stream(unchanged, 30, 0, 0x22, 0x900, 1920, 1080);
    FakeStreamObject before = unchanged;
    CHECK(hook_startConfiguration(&unchanged) == &unchanged.hal);
    bool reconfigured = true;
    CHECK(hook_finishConfiguration(&unchanged, &reconfigured) == 0);
    CHECK(!reconfigured);
    CHECK(g_cfgStartOriginalCalls == 1 && g_cfgFinishOriginalCalls == 1);
    CHECK(std::memcmp(&unchanged, &before, sizeof(unchanged)) == 0);

    // 模拟只有原 finishConfiguration 才把格式/usage 改为厂商值；Hook 不得吞掉
    // 这个变化，也不得自行补写其他字段。
    FakeStreamObject vendor;
    init_fake_stream(vendor, 31, 0, 0x22, 0x900, 1920, 1080);
    g_cfgFinishMutateToVendor = true;
    CHECK(hook_startConfiguration(&vendor) == &vendor.hal);
    CHECK(hook_finishConfiguration(&vendor, &reconfigured) == 0);
    CHECK(vendor.hal.format == 0x7FA30C06 && vendor.hal.usage == 0x10020900);
    CHECK(vendor.usage == 0x10020900 && vendor.hal.max_buffers == 0);
    StreamRouteInfo route = {};
    CHECK(find_stream_route(&vendor.hal, nullptr, route));
    CHECK(route.id == 31 && route.configured && route.format == 0x7FA30C06);
    CHECK(route_stream_for_replace(&vendor.hal, nullptr, "TEST_VENDOR", route) ==
          STREAM_ROUTE_REJECT);

    // 原函数错误码必须透传，且失败时不能由诊断代码伪造配置成功。
    FakeStreamObject failed;
    init_fake_stream(failed, 32, 0, 0x22, 0x900, 1920, 1080);
    g_cfgFinishMutateToVendor = false;
    g_cfgFinishOriginalResult = -17;
    CHECK(hook_startConfiguration(&failed) == &failed.hal);
    CHECK(hook_finishConfiguration(&failed, &reconfigured) == -17);
    CHECK(find_stream_route(&failed.hal, nullptr, route));
    CHECK(route.id == 32 && !route.configured && route.format == 0x22);
    g_cfgFinishOriginalResult = 0;

    // 厂商流带真实 release Fence 进入 PROC：不调用任何 NDK/GB 锁，不解引用
    // 私有 plane，原函数仍收到有效 Fence，目标及 read_seq 完全不变。
    FakeAnwb anwb;
    FakeAHB ahb;
    setup_fake(anwb, ahb, 1920, 1080, 0x7FA30C06);
    PlaneMem opaque(64);
    std::memset(opaque.data, 0x5C, 64);
    ahb.planes.planeCount = 1;
    ahb.planes.planes[0] = {opaque.data, 0xffffffffu, 0xffffffffu};
    std::vector<uint8_t> targetBefore = opaque.bytes;
    g_shm->read_seq = 51;
    AospStreamBuffer out = make_aosp_output(anwb, -1, make_fence());
    CHECK(valid_fd(out.release_fence));
    out.stream = &vendor.hal;
    AospCaptureResult result{};
    result.frame_number = 301;
    result.num_output_buffers = 1;
    result.output_buffers = &out;
    reset_proc_test(nullptr, false);
    g_legacyLockCalls = g_ahbUnlockCalls = g_gbUnlockCalls = 0;
    expect_result_fences(&result);
    call_aosp_result(&result);
    CHECK(g_procOriginalCalls == 1 && g_procOriginalFencesValid);
    CHECK(g_lockCalls == 0 && g_legacyLockCalls == 0);
    CHECK(g_ahbUnlockCalls == 0 && g_gbUnlockCalls == 0);
    CHECK(opaque.bytes == targetBefore && opaque.guards());
    CHECK(g_shm->read_seq == 51);
    CHECK(!tl_in_process_result && tl_replaced_count == 0 && tl_replaced_seq == 0);
    g_originalFenceFds.clear();
    return true;
}

static bool test_diagnostic_failure_reasons_and_layout_names() {
    SourceFrame frame;
    SnapshotFailure failure = SNAPSHOT_OK;

    setup_source(8, 6);
    CHECK(snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_OK);
    g_shm->write_seq = 3;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_NOT_READY);

    setup_source(8, 6);
    g_shm->width = 7;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_BAD_DIMENSIONS);

    setup_source(8, 6);
    g_shm->format = 0x63;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_BAD_FORMAT);

    setup_source(8, 6);
    g_shm_size = 511;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_CAPACITY);

    setup_source(8, 6);
    g_shm->enabled = 0;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_DISABLED);

    setup_source(8, 6);
    g_shm->magic = 0;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_BAD_MAGIC);

    setup_source(8, 6);
    VCamShm* saved = g_shm;
    g_shm = nullptr;
    CHECK(!snapshot_source(frame, &failure));
    CHECK(failure == SNAPSHOT_NO_SHM);
    g_shm = saved;

    uint8_t storage[64] = {};
    AHBPlanes planes = {};
    planes.planeCount = 3;
    planes.planes[1] = {storage, 2, 8};
    planes.planes[2] = {storage + 1, 2, 8};
    CHECK(std::strcmp(diagnose_yuv_layout(planes), "NV12_U_THEN_V") == 0);
    planes.planes[1] = {storage + 1, 2, 8};
    planes.planes[2] = {storage, 2, 8};
    CHECK(std::strcmp(diagnose_yuv_layout(planes), "NV21_V_THEN_U") == 0);
    planes.planes[1] = {storage, 1, 4};
    planes.planes[2] = {storage + 16, 1, 4};
    CHECK(std::strcmp(diagnose_yuv_layout(planes), "PLANAR_U_V") == 0);
    planes.planeCount = 2;
    planes.planes[1] = {storage, 2, 8};
    CHECK(std::strcmp(diagnose_yuv_layout(planes),
                      "TWO_PLANE_NV12_WRITER_ASSUMPTION") == 0);
    return true;
}

static bool test_aarch64_branch_target_resolution() {
    alignas(4) uint32_t code[4] = {0, 0, 0, 0};
    uintptr_t base = reinterpret_cast<uintptr_t>(code);
    uintptr_t resolved = 0;

    // B +0x100：目标必须是当前指令地址 + 0x100，不能额外 +4。
    code[0] = 0x14000040u;
    CHECK(resolve_b_target(base, &resolved));
    CHECK(resolved == base + 0x100);

    // B -0x20：同时覆盖负 imm26 的符号扩展。
    code[0] = 0x17FFFFF8u;
    resolved = 0;
    CHECK(resolve_b_target(base, &resolved));
    CHECK(resolved == base - 0x20);

    // BL +0x40 使用相同的当前指令 PC 规则。
    code[0] = 0x94000010u;
    resolved = 0;
    CHECK(resolve_b_target(base, &resolved));
    CHECK(resolved == base + 0x40);
    return true;
}

static bool test_aidl_linear_negotiation_success_and_exclusions() {
    setup_source(8, 6);
    reset_stream_routes_for_test();
    setup_aidl_stream_symbols();

    FakeStreamObject preview, analysis, jpeg;
    init_fake_stream(preview, 60, 0, 0x22, 0x900, 1920, 1080);
    init_fake_stream(analysis, 61, 0, 0x23, 0x3, 1920, 1080);
    init_fake_stream(jpeg, 62, 0, 0x21, 0x3, 2560, 1440);
    FakeStreamObject analysisBefore = analysis;
    FakeStreamObject jpegBefore = jpeg;
    CameraStreamPrefix* streams[] = {
        (CameraStreamPrefix*)&preview.hal,
        (CameraStreamPrefix*)&analysis.hal,
        (CameraStreamPrefix*)&jpeg.hal,
    };
    CameraStreamConfigurationPrefix config = {};
    config.num_streams = 3;
    config.streams = streams;
    uint32_t capacityValues[3] = {0, 0, 65536};
    StdVectorU32Prefix capacities = {
        capacityValues, capacityValues + 3, capacityValues + 3
    };

    g_aidlPreview = &preview;
    g_aidlSavedFormat = preview.hal.format;
    g_aidlSavedUsage = preview.usage;
    g_aidlSavedOverride = preview.formatOverridden;
    g_aidlOriginalCalls = 0;
    g_aidlAcceptLinear = true;
    g_aidlSawLinearRequest = g_aidlSawRestoredRequest = false;
    g_aidlFirstEffectiveFormat = -1;
    g_aidlFirstUsage = 0;

    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, &capacities, 0) == 0);
    CHECK(g_aidlOriginalCalls == 1 && g_aidlSawLinearRequest);
    CHECK(g_aidlFirstEffectiveFormat == 0x23 && g_aidlFirstUsage == 0x930);
    StreamRouteInfo jpegRoute = {};
    CHECK(find_stream_route(&jpeg.hal, nullptr, jpegRoute));
    CHECK(jpegRoute.buffer_size == 65536 && jpegRoute.width == 2560 && jpegRoute.height == 1440);
    CHECK(preview.hal.format == 0x23 && preview.usage == 0x930);
    CHECK(preview.originalFormat == 0x22 && preview.formatOverridden);
    CHECK(is_rgba_layout_check_required(&preview));
    CHECK(std::memcmp(&analysis, &analysisBefore, sizeof(analysis)) == 0);
    CHECK(std::memcmp(&jpeg, &jpegBefore, sizeof(jpeg)) == 0);

    // 禁用后不再强制 YUV；AOSP 根据保存的 override 语义恢复原始 PRIV 请求。
    g_shm->enabled = 0;
    g_aidlOriginalCalls = 0;
    g_aidlSawLinearRequest = false;
    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, nullptr, 0) == 0);
    CHECK(g_aidlOriginalCalls == 1 && !g_aidlSawLinearRequest);
    CHECK(g_aidlFirstEffectiveFormat == 0x22);
    CHECK(preview.hal.format == 0x7FA30C06 && preview.usage == 0x10020900);
    CHECK(!is_rgba_layout_check_required(&preview));
    g_shm->enabled = 1;

    // 真机首轮的“GPU 预览 + JPEG”即使没有 Analysis，也必须线性协商，
    // 否则首个会话会一直等到后续三流重配置才出现虚拟画面。
    FakeStreamObject normalPreview;
    init_fake_stream(normalPreview, 63, 0, 0x22, 0x900, 1280, 720);
    CameraStreamPrefix* normalStreams[] = {
        (CameraStreamPrefix*)&normalPreview.hal,
        (CameraStreamPrefix*)&jpeg.hal,
    };
    config.num_streams = 2;
    config.streams = normalStreams;
    g_aidlPreview = &normalPreview;
    g_aidlOriginalCalls = 0;
    g_aidlSawLinearRequest = false;
    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, nullptr, 0) == 0);
    CHECK(g_aidlOriginalCalls == 1 && g_aidlSawLinearRequest);
    CHECK(g_aidlFirstEffectiveFormat == 0x23);
    CHECK(is_rgba_layout_check_required(&normalPreview));

    // 没有 Analysis 或 JPEG 伴随流的普通单预览仍不介入，未扩大协商范围。
    CameraStreamPrefix* previewOnly[] = {(CameraStreamPrefix*)&normalPreview.hal};
    config.num_streams = 1;
    config.streams = previewOnly;
    g_aidlOriginalCalls = 0;
    g_aidlSawLinearRequest = false;
    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, nullptr, 0) == 0);
    CHECK(g_aidlOriginalCalls == 1 && !g_aidlSawLinearRequest);
    CHECK(!is_rgba_layout_check_required(&normalPreview));

    // 即使同时存在 Analysis，只要包含视频编码流就整组不介入。
    FakeStreamObject videoPreview, videoAnalysis, video;
    init_fake_stream(videoPreview, 64, 0, 0x22, 0x900, 1920, 1080);
    init_fake_stream(videoAnalysis, 65, 0, 0x23, 0x3, 1920, 1080);
    init_fake_stream(video, 66, 0, 0x22, 0x10100, 1920, 1080);
    CameraStreamPrefix* videoStreams[] = {
        (CameraStreamPrefix*)&videoPreview.hal,
        (CameraStreamPrefix*)&videoAnalysis.hal,
        (CameraStreamPrefix*)&video.hal,
    };
    config.num_streams = 3;
    config.streams = videoStreams;
    g_aidlPreview = &videoPreview;
    g_aidlOriginalCalls = 0;
    g_aidlSawLinearRequest = false;
    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, nullptr, 0) == 0);
    CHECK(g_aidlOriginalCalls == 1 && !g_aidlSawLinearRequest);
    CHECK(g_aidlFirstEffectiveFormat == 0x22 && g_aidlFirstUsage == 0x900);
    CHECK(!is_rgba_layout_check_required(&videoPreview));
    return true;
}

static bool test_aidl_linear_rejection_restores_original() {
    setup_source(8, 6);
    reset_stream_routes_for_test();
    setup_aidl_stream_symbols();

    FakeStreamObject preview, analysis;
    init_fake_stream(preview, 70, 0, 0x7FA30C06, 0x10020900, 1280, 720);
    preview.originalFormat = 0x22;
    preview.formatOverridden = true;
    init_fake_stream(analysis, 71, 0, 0x23, 0x3, 1280, 720);
    FakeStreamObject analysisBefore = analysis;
    CameraStreamPrefix* streams[] = {
        (CameraStreamPrefix*)&preview.hal,
        (CameraStreamPrefix*)&analysis.hal,
    };
    CameraStreamConfigurationPrefix config = {};
    config.num_streams = 2;
    config.streams = streams;

    g_aidlPreview = &preview;
    g_aidlSavedFormat = preview.hal.format;
    g_aidlSavedUsage = preview.usage;
    g_aidlSavedOverride = preview.formatOverridden;
    g_aidlOriginalCalls = 0;
    g_aidlAcceptLinear = false;
    g_aidlSawLinearRequest = g_aidlSawRestoredRequest = false;

    CHECK(hook_aidlConfigureStreams(nullptr, nullptr, &config, nullptr, 0) == 0);
    CHECK(g_aidlOriginalCalls == 2);
    CHECK(g_aidlSawLinearRequest && g_aidlSawRestoredRequest);
    CHECK(g_aidlFirstEffectiveFormat == 0x23 && g_aidlFirstUsage == 0x20930);
    CHECK(preview.hal.format == 0x7FA30C06 && preview.usage == 0x10020900);
    CHECK(preview.originalFormat == 0x22 && preview.formatOverridden);
    CHECK(!is_rgba_layout_check_required(&preview));
    CHECK(std::memcmp(&analysis, &analysisBefore, sizeof(analysis)) == 0);
    return true;
}

static bool test_aidl_rgba_plane_validation() {
    setup_source(8, 6);
    FakeAnwb anwb;
    FakeAHB ahb;
    setup_fake(anwb, ahb, 8, 6, 1);
    PlaneMem linear(40 * 6);
    std::memset(linear.data, 0x5C, 40 * 6);
    ahb.planes.planeCount = 1;
    ahb.planes.planes[0] = {linear.data, 4, 40};
    g_lockCalls = g_ahbUnlockCalls = 0;
    CHECK(replace_anwb(&anwb, -1, "TEST_RGBA_LINEAR", true));
    CHECK(g_lockCalls == 1 && g_ahbUnlockCalls == 1);
    for (int y = 0; y < 6; y++) {
        for (int x = 0; x < 8; x++) {
            CHECK(linear.data[y * 40 + x * 4 + 3] == 255);
        }
        for (int x = 32; x < 40; x++) CHECK(linear.data[y * 40 + x] == 0x5C);
    }
    CHECK(linear.guards());

    // 非线性／opaque 单平面即使 data 非空也不能写，也不能回退到旧 RGBA 强写。
    setup_source(8, 6);
    setup_fake(anwb, ahb, 8, 6, 1);
    PlaneMem opaque(64);
    std::memset(opaque.data, 0x5C, 64);
    ahb.planes.planeCount = 1;
    ahb.planes.planes[0] = {opaque.data, 0xFFFFFFFFu, 0xFFFFFFFFu};
    std::vector<uint8_t> before = opaque.bytes;
    g_shm->read_seq = 19;
    g_lockCalls = g_ahbUnlockCalls = 0;
    CHECK(!replace_anwb(&anwb, -1, "TEST_RGBA_OPAQUE", true));
    CHECK(g_lockCalls == 1 && g_ahbUnlockCalls == 1);
    CHECK(opaque.bytes == before && opaque.guards());
    CHECK(g_shm->read_seq == 19);

    // 协商 YUV 使用既有 NV12 写出；但若实际 usage 仍含 UBWC，必须在锁之前
    // 失败关闭，不能因为 plane 指针和格式看似有效就写入压缩 Buffer。
    setup_source(8, 6);
    setup_fake(anwb, ahb, 8, 6, 0x23);
    ahb.desc.usage = 0x20003;
    PlaneMem yuvY(48), yuvUv(24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {yuvY.data, 1, 8};
    ahb.planes.planes[1] = {yuvUv.data, 2, 8};
    g_lockCalls = g_lockPlanesCalls = 0;
    CHECK(replace_anwb(&anwb, -1, "TEST_YUV_LINEAR", true));
    CHECK(g_lockCalls == 1 && g_lockPlanesCalls == 1);
    CHECK(std::memcmp(yuvY.data, g_shm->frame, 48) == 0);
    CHECK(std::memcmp(yuvUv.data, g_shm->frame + 48, 24) == 0);

    setup_source(8, 6);
    setup_fake(anwb, ahb, 8, 6, 0x23);
    ahb.desc.usage = 0x20003 | QCOM_USAGE_PRIVATE_ALLOC_UBWC;
    std::memset(yuvY.data, 0x5C, 48);
    std::memset(yuvUv.data, 0x5C, 24);
    ahb.planes.planeCount = 2;
    ahb.planes.planes[0] = {yuvY.data, 1, 8};
    ahb.planes.planes[1] = {yuvUv.data, 2, 8};
    g_shm->read_seq = 29;
    g_lockCalls = g_lockPlanesCalls = 0;
    CHECK(!replace_anwb(&anwb, -1, "TEST_YUV_UBWC", true));
    CHECK(g_lockCalls == 0 && g_lockPlanesCalls == 0 && g_shm->read_seq == 29);
    for (int i = 0; i < 48; i++) CHECK(yuvY.data[i] == 0x5C);
    for (int i = 0; i < 24; i++) CHECK(yuvUv.data[i] == 0x5C);
    CHECK(yuvY.guards() && yuvUv.guards());

    // 两个真实 QBC 入口都必须传递 route.rgba_layout_check。故意同时提供
    // 旧 RGBA 锁可写的 rgbaData：若入口漏传标记，旧路径就会修改它并使本测试失败。
    setup_aidl_stream_symbols();
    g_slot_qbc_os.orig_fn = (void*)qbc_original;
    g_slot_qbc_ss.orig_fn = (void*)qbc_original;
    for (int shared = 0; shared < 2; shared++) {
        setup_source(8, 6);
        g_shm->read_seq = 23;
        FakeStreamObject stream;
        init_fake_stream(stream, 90 + shared, 0, 1, GRALLOC_USAGE_HW_TEXTURE);
        reset_stream_routes_for_test();
        set_rgba_layout_check_required(&stream, true);

        FakeAnwb qbcAnwb;
        FakeAHB qbcAhb;
        setup_fake(qbcAnwb, qbcAhb, 8, 6, 1);
        PlaneMem qbcOpaque(64);
        PlaneMem legacyWritable(8 * 6 * 4);
        std::memset(qbcOpaque.data, 0x5C, 64);
        std::memset(legacyWritable.data, 0x5C, 8 * 6 * 4);
        qbcAhb.rgbaData = legacyWritable.data;
        qbcAhb.planes.planeCount = 1;
        qbcAhb.planes.planes[0] = {qbcOpaque.data, 0xFFFFFFFFu, 0xFFFFFFFFu};

        tl_in_process_result = false;
        tl_in_return_buffer = false;
        tl_replaced_count = 0;
        tl_replaced_seq = 0;
        g_lockCalls = g_lockPlanesCalls = g_ahbUnlockCalls = g_qbcOriginalCalls = 0;
        g_qbcOriginalResult = 0;
        int32_t rc = shared == 0 ?
                hook_queueBufferToConsumer_OS(&stream, nullptr, &qbcAnwb, -1, nullptr) :
                hook_queueBufferToConsumer_SS(&stream, nullptr, &qbcAnwb, -1, nullptr);
        CHECK(rc == 0 && g_qbcOriginalCalls == 1);
        CHECK(g_lockCalls == 1 && g_lockPlanesCalls == 1 && g_ahbUnlockCalls == 1);
        CHECK(g_shm->read_seq == 23);
        for (int i = 0; i < 8 * 6 * 4; i++) CHECK(legacyWritable.data[i] == 0x5C);
        for (int i = 0; i < 64; i++) CHECK(qbcOpaque.data[i] == 0x5C);
        CHECK(legacyWritable.guards() && qbcOpaque.guards());
        set_rgba_layout_check_required(&stream, false);
    }
    return true;
}

static bool decode_jpeg_for_test(const uint8_t* data, size_t size,
                                 uint32_t expectedW, uint32_t expectedH) {
    struct DecodeState {
        jpeg_decompress_struct cinfo;
        VcamJpegError error;
    };
    DecodeState* state = (DecodeState*)calloc(1, sizeof(DecodeState));
    if (!state) return false;
    state->cinfo.err = jpeg_std_error(&state->error.base);
    state->error.base.error_exit = vcam_jpeg_error_exit;
    if (setjmp(state->error.jump)) {
        jpeg_destroy_decompress(&state->cinfo);
        free(state);
        return false;
    }
    jpeg_create_decompress(&state->cinfo);
    jpeg_mem_src(&state->cinfo, const_cast<unsigned char*>(data), size);
    if (jpeg_read_header(&state->cinfo, TRUE) != JPEG_HEADER_OK) {
        jpeg_destroy_decompress(&state->cinfo);
        free(state);
        return false;
    }
    jpeg_start_decompress(&state->cinfo);
    bool dimensionsMatch = state->cinfo.output_width == expectedW &&
                           state->cinfo.output_height == expectedH &&
                           state->cinfo.output_components == 3;
    std::vector<uint8_t> row(state->cinfo.output_width * 3);
    while (state->cinfo.output_scanline < state->cinfo.output_height) {
        JSAMPROW rows[1] = {row.data()};
        if (jpeg_read_scanlines(&state->cinfo, rows, 1) != 1) {
            jpeg_destroy_decompress(&state->cinfo);
            free(state);
            return false;
        }
    }
    jpeg_finish_decompress(&state->cinfo);
    jpeg_destroy_decompress(&state->cinfo);
    free(state);
    return dimensionsMatch;
}

static bool test_jpeg_blob_replacement_and_failure_closed() {
    setup_source(8, 6);
    constexpr uint32_t capacity = 65536;
    FakeAnwb anwb;
    FakeAHB ahb;
    setup_fake(anwb, ahb, (int)capacity, 1, 0x21);
    PlaneMem blob(capacity);
    std::memset(blob.data, 0x5C, capacity);
    const uint8_t exifSegment[] = {
        0xFF, 0xE1, 0x00, 0x0E, 'E', 'x', 'i', 'f', 0x00, 0x00,
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06
    };
    SourceFrame initialSource;
    CHECK(snapshot_source(initialSource));
    EncodedJpeg initialJpeg;
    CHECK(encode_source_jpeg(initialSource, 16, 12, initialJpeg,
                             exifSegment, sizeof(exifSegment)));
    std::vector<uint8_t> originalBytes(initialJpeg.data,
                                       initialJpeg.data + initialJpeg.size);
    free(initialJpeg.data);
    CHECK(originalBytes.size() + sizeof(Camera3JpegBlob) <= capacity);
    std::memcpy(blob.data, originalBytes.data(), originalBytes.size());
    Camera3JpegBlob originalTrailer = {
        CAMERA3_JPEG_BLOB_ID, 0, (uint32_t)originalBytes.size()
    };
    std::memcpy(blob.data + capacity - sizeof(originalTrailer),
                &originalTrailer, sizeof(originalTrailer));
    ahb.rgbaData = blob.data;
    StreamRouteInfo route = {};
    route.stream_obj = (void*)0x110;
    route.hal_stream = (void*)0x120;
    route.id = 42;
    // 故意提供错误的路由格式、尺寸和超大配置容量：参考式 BLOB 路径必须
    // 只信真实 GraphicBuffer 和原 JPEG SOF，不得让旧路由阻断拍照替换。
    route.width = 32;
    route.height = 24;
    route.format = 0x23;
    route.buffer_size = capacity * 2;

    int fence = make_fence();
    expect_original_fence(fence);
    CHECK(replace_anwb(&anwb, fence, "TEST_JPEG", false, &route));
    CHECK(valid_fd(fence) && g_lockFenceWasDup);
    close(fence);
    CHECK(blob.data[0] == 0xFF && blob.data[1] == 0xD8);
    Camera3JpegBlob trailer = {};
    std::memcpy(&trailer, blob.data + capacity - sizeof(trailer), sizeof(trailer));
    CHECK(trailer.jpeg_blob_id == CAMERA3_JPEG_BLOB_ID && trailer.reserved == 0);
    CHECK(trailer.jpeg_size > 100 && trailer.jpeg_size + sizeof(trailer) <= capacity);
    CHECK(blob.data[trailer.jpeg_size - 2] == 0xFF &&
          blob.data[trailer.jpeg_size - 1] == 0xD9);
    CHECK(valid_encoded_jpeg(blob.data, trailer.jpeg_size));
    CHECK(decode_jpeg_for_test(blob.data, trailer.jpeg_size, 16, 12));
    CHECK(std::search(blob.data, blob.data + trailer.jpeg_size,
                      exifSegment, exifSegment + sizeof(exifSegment)) !=
          blob.data + trailer.jpeg_size);
    CHECK(g_shm->read_seq == 2 && blob.guards());

    // SOI/EOI 校验必须拒绝坏数据，不能只凭编码函数返回成功。
    uint8_t invalid[4] = {0xFF, 0xD8, 0xFF, 0xFF};
    CHECK(!valid_encoded_jpeg(invalid, sizeof(invalid)));
    CHECK(!valid_encoded_jpeg(blob.data, trailer.jpeg_size - 1));

    // 编码成功但容量不足时不得改写目标；可以为读取原 EXIF 短暂锁定，
    // 但必须正常解锁且保持原字节不变。capacity×1 之外的布局仍直接拒绝。
    setup_source(8, 6);
    PlaneMem small(512);
    std::memset(small.data, 0x5C, 512);
    const uint8_t originalSof[] = {
        0xFF, 0xD8,
        0xFF, 0xC0, 0x00, 0x11, 0x08, 0x00, 0x0C, 0x00, 0x10, 0x03,
        0x01, 0x22, 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01,
        0xFF, 0xD9
    };
    std::memcpy(small.data, originalSof, sizeof(originalSof));
    Camera3JpegBlob smallOriginalTrailer = {
        CAMERA3_JPEG_BLOB_ID, 0, (uint32_t)sizeof(originalSof)
    };
    std::memcpy(small.data + 512 - sizeof(smallOriginalTrailer),
                &smallOriginalTrailer, sizeof(smallOriginalTrailer));
    setup_fake(anwb, ahb, 512, 1, 0x21);
    ahb.rgbaData = small.data;
    route.buffer_size = 512;
    std::vector<uint8_t> smallOriginal(small.data, small.data + 512);
    int lockBefore = g_lockCalls;
    CHECK(!replace_anwb(&anwb, -1, "TEST_JPEG_SMALL", false, &route));
    CHECK(g_lockCalls == lockBefore + 1 && g_shm->read_seq == 0);
    CHECK(std::memcmp(small.data, smallOriginal.data(), 512) == 0);
    CHECK(small.guards());

    // 路由完全缺失且 trailer 不可信时，仍按真实 capacity 反向定位 EOI，
    // 并从原 JPEG SOF 取得 16×12；不得回退使用路由或配置尺寸。
    setup_fake(anwb, ahb, (int)capacity, 1, 0x21);
    ahb.rgbaData = blob.data;
    std::memset(blob.data, 0x5C, capacity);
    std::memcpy(blob.data, originalBytes.data(), originalBytes.size());
    std::memset(blob.data + capacity - sizeof(originalTrailer), 0,
                sizeof(originalTrailer));
    CHECK(replace_anwb(&anwb, -1, "TEST_JPEG_NO_ROUTE_EOI_FALLBACK", false, nullptr));
    std::memcpy(&trailer, blob.data + capacity - sizeof(trailer), sizeof(trailer));
    CHECK(trailer.jpeg_blob_id == CAMERA3_JPEG_BLOB_ID && trailer.jpeg_size > 100);
    CHECK(decode_jpeg_for_test(blob.data, trailer.jpeg_size, 16, 12));

    route.buffer_size = 512;
    ahb.desc.height = 12; // 2304x1728 这类图像尺寸不能冒充 BLOB 的 capacity×1 描述。
    CHECK(!replace_anwb(&anwb, -1, "TEST_JPEG_BAD_LAYOUT", false, &route));
    CHECK(g_lockCalls == lockBefore + 2);

    // 模拟设备 libjpeg 不可用：保持原 Buffer，不能写入 NV12 或半张 JPEG。
    JpegApi savedApi = g_jpeg;
    g_jpeg = JpegApi{};
    g_jpeg_unavailable_for_test = true;
    setup_fake(anwb, ahb, 512, 1, 0x21);
    ahb.rgbaData = small.data;
    int noEncoderLockBefore = g_lockCalls;
    CHECK(!replace_anwb(&anwb, -1, "TEST_JPEG_NO_ENCODER", false, &route));
    CHECK(g_lockCalls == noEncoderLockBefore + 1);
    CHECK(std::memcmp(small.data, smallOriginal.data(), 512) == 0);
    g_jpeg_unavailable_for_test = false;
    g_jpeg = savedApi;
    CHECK(small.guards());
    return true;
}

static void install_shared_photo_for_test(const std::vector<uint8_t>& jpeg,
                                          int width, int height) {
    const size_t total = VCAM_PHOTO_OFFSET + VCAM_MAX_PHOTO_BYTES;
    g_sourceStorage.resize(total, 0);
    g_shm = (VCamShm*)g_sourceStorage.data();
    g_shm_size = total;
    g_shm->photo_size = (uint32_t)jpeg.size();
    g_shm->photo_width = width;
    g_shm->photo_height = height;
    __atomic_store_n(&g_shm->photo_write_seq, 1u, __ATOMIC_RELEASE);
    std::memcpy((uint8_t*)g_shm + VCAM_PHOTO_OFFSET, jpeg.data(), jpeg.size());
    __atomic_store_n(&g_shm->photo_write_seq, 2u, __ATOMIC_RELEASE);
}

static bool test_jpeg_blob_preencoded_shared_photo() {
    setup_source(8, 6);
    SourceFrame sharedSource;
    CHECK(snapshot_source(sharedSource));
    EncodedJpeg sharedJpeg;
    CHECK(encode_source_jpeg(sharedSource, 16, 12, sharedJpeg));
    std::vector<uint8_t> sharedBytes(sharedJpeg.data,
                                     sharedJpeg.data + sharedJpeg.size);
    free(sharedJpeg.data);

    // 再生成一张不同的真实相机 JPEG，确保测试确实观察到替换而不是原图。
    publish_source_fill_for_test(0x40);
    SourceFrame realSource;
    CHECK(snapshot_source(realSource));
    EncodedJpeg realJpeg;
    CHECK(encode_source_jpeg(realSource, 16, 12, realJpeg));
    std::vector<uint8_t> realBytes(realJpeg.data, realJpeg.data + realJpeg.size);
    free(realJpeg.data);
    CHECK(sharedBytes != realBytes);

    constexpr uint32_t capacity = 65536;
    FakeAnwb anwb;
    FakeAHB ahb;
    setup_fake(anwb, ahb, (int)capacity, 1, 0x21);
    PlaneMem blob(capacity);
    std::memset(blob.data, 0x5C, capacity);
    std::memcpy(blob.data, realBytes.data(), realBytes.size());
    Camera3JpegBlob trailer = {
        CAMERA3_JPEG_BLOB_ID, 0, (uint32_t)realBytes.size()
    };
    std::memcpy(blob.data + capacity - sizeof(trailer), &trailer, sizeof(trailer));
    ahb.rgbaData = blob.data;
    install_shared_photo_for_test(sharedBytes, 16, 12);

    // 即使 cameraserver 完全不能加载 libjpeg，也必须能用 App 预编码 JPEG 替换。
    JpegApi savedApi = g_jpeg;
    g_jpeg = JpegApi{};
    g_jpeg_unavailable_for_test = true;
    CHECK(replace_anwb(&anwb, -1, "TEST_JPEG_SHARED", false, nullptr));
    std::memcpy(&trailer, blob.data + capacity - sizeof(trailer), sizeof(trailer));
    CHECK(trailer.jpeg_blob_id == CAMERA3_JPEG_BLOB_ID);
    CHECK(trailer.jpeg_size == sharedBytes.size());
    CHECK(std::memcmp(blob.data, sharedBytes.data(), sharedBytes.size()) == 0);
    CHECK(decode_jpeg_for_test(blob.data, trailer.jpeg_size, 16, 12));
    CHECK(blob.guards());
    g_jpeg_unavailable_for_test = false;
    g_jpeg = savedApi;
    return true;
}

int main() {
    g_anw_getHB = fake_get_hb;
    g_ahb_describe = fake_describe;
    g_ahb_lock = fake_lock;
    g_ahb_lockPlanes = fake_lock_planes;
    g_ahb_unlock = fake_unlock;
    g_gb_lockAsyncYCbCr = fake_gb_lock_ycbcr;
    g_gb_unlock = fake_gb_unlock;

    struct Test { const char* name; bool (*fn)(); } tests[] = {
        {"planar I420 with independent row strides", test_planar_i420},
        {"NV12 three-plane", test_nv12_three_plane},
        {"NV21 and two-plane NV12", test_nv21_and_two_plane},
        {"RGBA scale/mirror and implementation-defined RGBA", test_rgba_scale_mirror},
        {"center-crop NV12 aspect-fill without letterbox", test_center_crop_nv12_aspect_fill},
        {"portrait crop and rotation/mirror coordinates", test_portrait_crop_and_rotation_mirror_coordinates},
        {"90-degree NV12 real output avoids direct memcpy", test_rotation_90_nv12_real_output},
        {"known RGB conversion and 1000 continuous frames", test_known_rgb_and_continuous_frames},
        {"skip JPEG and publishing frames", test_skip_unsafe_states},
        {"stable source snapshot during publication", test_stable_source_snapshot_during_publication},
        {"cross-thread last complete frame reuse", test_cross_thread_last_complete_reuse},
        {"generation reset rejects previous complete frame", test_generation_reset_rejects_previous_complete_frame},
        {"video color range and BT.601/709/2020 matrices", test_video_color_range_and_matrix},
        {"standalone QBC replacement and vendor-format guard", test_standalone_qbc_and_vendor_format_guard},
        {"AOSP result ABI with/without metadata and QBC dedup", test_process_capture_result_and_dedup},
        {"multiple outputs, empty results and error-buffer safety", test_process_capture_result_multiple_and_safety},
        {"implementation-defined YCbCr fallback and fence ownership", test_implementation_defined_ycbcr_fallback_and_fence_ownership},
        {"returnBufferCheckedLocked deferred preview and dedup", test_return_buffer_checked_covers_deferred_preview_and_dedup},
        {"returnBufferCheckedLocked no-readout and legacy ABI variants", test_return_buffer_checked_no_readout_and_legacy_variants},
        {"stream route pointer reuse rejects stale capacity", test_stream_route_pointer_reuse_does_not_inherit_stale_capacity},
        {"configureStreams streamId routing and Analysis recovery", test_configure_streams_stream_id_routing_and_analysis_recovery},
        {"config original boundaries and vendor never locked", test_config_original_boundaries_and_vendor_never_locked},
        {"diagnostic failure reasons and UV layout names", test_diagnostic_failure_reasons_and_layout_names},
        {"AArch64 B/BL target uses current instruction PC", test_aarch64_branch_target_resolution},
        {"AIDL linear negotiation success and exclusions", test_aidl_linear_negotiation_success_and_exclusions},
        {"AIDL linear rejection restores original request", test_aidl_linear_rejection_restores_original},
        {"AIDL negotiated RGBA/YUV layout and UBWC guards", test_aidl_rgba_plane_validation},
        {"JPEG encoding, decode, trailer and failure-closed capacity", test_jpeg_blob_replacement_and_failure_closed},
        {"preencoded shared JPEG replaces photo without device libjpeg", test_jpeg_blob_preencoded_shared_photo},
    };
    int passed = 0;
    for (const auto& test : tests) {
        if (!test.fn()) {
            std::fprintf(stderr, "FAILED: %s\n", test.name);
            return 1;
        }
        std::printf("PASS: %s\n", test.name);
        passed++;
    }
    std::printf("ALL %d BUFFER TESTS PASSED\n", passed);
    return 0;
}

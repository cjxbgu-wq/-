#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

// 直接包含生产 JNI 源文件，测试实际发布函数，而不是复刻一份测试算法。
#include "../../../app/src/main/cpp/jni/vcam_jni.cpp"

#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "CHECK failed at line %d: %s\n", __LINE__, #cond); return false; \
} } while (0)

struct Storage {
    std::vector<uint8_t> bytes;
    size_t frameBytes;
    explicit Storage(int w, int h) : bytes(512 + (size_t)w * h * 3 / 2 + 32, 0xA5),
        frameBytes((size_t)w * h * 3 / 2) {
        g_shm = reinterpret_cast<VCamShm*>(bytes.data());
        g_shm_size = 512 + frameBytes;
        g_shm->magic = VCAM_MAGIC;
        g_shm->enabled = 1;
        g_shm->width = w;
        g_shm->height = h;
        g_shm->format = VCAM_FMT_NV12;
        g_shm->mirror = 0;
        g_shm->rotation = 0;
        g_shm->write_seq = 0;
        g_shm->read_seq = 0;
        g_shm->generation = 1;
        g_shm->color_standard = 0;
        g_shm->color_range = 0;
        g_shm->hook_abi = 0;
        g_shm->hook_pid = 0;
        g_shm->photo_write_seq = 0;
        g_shm->photo_size = 0;
        g_shm->photo_width = 0;
        g_shm->photo_height = 0;
    }
    bool guards() const {
        for (size_t i = 0; i < 32; i++) {
            if (bytes[512 + frameBytes + i] != 0xA5) return false;
        }
        return true;
    }
};

struct PhotoStorage {
    std::vector<uint8_t> bytes;
    explicit PhotoStorage()
        : bytes(VCAM_PHOTO_OFFSET + VCAM_MAX_PHOTO_BYTES + 32, 0xA5) {
        g_shm = reinterpret_cast<VCamShm*>(bytes.data());
        g_shm_size = VCAM_PHOTO_OFFSET + VCAM_MAX_PHOTO_BYTES;
        g_shm->magic = VCAM_MAGIC;
        g_shm->enabled = 1;
        g_shm->hook_abi = 0;
        g_shm->hook_pid = 0;
        g_shm->photo_write_seq = 0;
        g_shm->photo_size = 0;
        g_shm->photo_width = 0;
        g_shm->photo_height = 0;
    }
    bool guards() const {
        for (size_t i = 0; i < 32; i++) {
            if (bytes[g_shm_size + i] != 0xA5) return false;
        }
        return true;
    }
};

static bool test_complete_frames_publish_and_preserve_guards() {
    Storage storage(4, 4);
    uint8_t frame[24];
    for (int i = 0; i < 24; i++) frame[i] = (uint8_t)(i * 9 + 7);
    CHECK(publish_nv12_frame(frame, sizeof(frame), 4, 4));
    CHECK(g_shm->write_seq == 2);
    CHECK(g_shm->width == 4 && g_shm->height == 4 && g_shm->format == VCAM_FMT_NV12);
    CHECK(std::memcmp(g_shm->frame, frame, sizeof(frame)) == 0);
    CHECK(storage.guards());

    for (int i = 0; i < 24; i++) frame[i] ^= 0x5A;
    CHECK(publish_nv12_frame(frame, sizeof(frame), 4, 4));
    CHECK(g_shm->write_seq == 4);
    CHECK(std::memcmp(g_shm->frame, frame, sizeof(frame)) == 0);
    CHECK(storage.guards());
    return true;
}

static bool test_short_frame_does_not_publish_or_overwrite() {
    Storage storage(4, 4);
    uint8_t oldFrame[24];
    for (int i = 0; i < 24; i++) oldFrame[i] = (uint8_t)(100 + i);
    CHECK(publish_nv12_frame(oldFrame, sizeof(oldFrame), 4, 4));
    uint32_t seq = g_shm->write_seq;

    uint8_t shortFrame[23];
    std::memset(shortFrame, 0, sizeof(shortFrame));
    CHECK(!publish_nv12_frame(shortFrame, sizeof(shortFrame), 4, 4));
    CHECK(g_shm->write_seq == seq);
    CHECK(std::memcmp(g_shm->frame, oldFrame, sizeof(oldFrame)) == 0);
    CHECK(storage.guards());
    return true;
}

static bool test_invalid_dimensions_do_not_publish() {
    Storage storage(8, 6);
    uint8_t frame[72] = {};
    CHECK(publish_nv12_frame(frame, sizeof(frame), 8, 6));
    uint32_t seq = g_shm->write_seq;
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 7, 6));
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 8, 5));
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 0, 6));
    CHECK(!publish_nv12_frame(frame, sizeof(frame), -8, 6));
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 3840, 2160));
    CHECK(g_shm->write_seq == seq);
    CHECK(std::memcmp(g_shm->frame, frame, sizeof(frame)) == 0);
    return true;
}

static bool test_null_and_invalid_shm_do_not_publish() {
    Storage storage(4, 4);
    uint8_t frame[24] = {};
    CHECK(!publish_nv12_frame(nullptr, sizeof(frame), 4, 4));
    CHECK(g_shm->write_seq == 0);
    g_shm->magic = 0;
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 4, 4));
    CHECK(g_shm->write_seq == 0);
    g_shm = nullptr;
    CHECK(!publish_nv12_frame(frame, sizeof(frame), 4, 4));
    return true;
}

static bool test_capacity_check_precedes_sequence_change() {
    Storage storage(4, 4);
    uint8_t oldFrame[24];
    for (int i = 0; i < 24; i++) oldFrame[i] = (uint8_t)(i + 1);
    CHECK(publish_nv12_frame(oldFrame, sizeof(oldFrame), 4, 4));
    uint32_t seq = g_shm->write_seq;
    uint8_t larger[72] = {};
    CHECK(!publish_nv12_frame(larger, sizeof(larger), 8, 6));
    CHECK(g_shm->write_seq == seq);
    CHECK(g_shm->width == 4 && g_shm->height == 4);
    CHECK(std::memcmp(g_shm->frame, oldFrame, sizeof(oldFrame)) == 0);
    CHECK(storage.guards());
    return true;
}

static bool test_reserved_capacity_accepts_video_dimension_changes() {
    Storage storage(1920, 1080);
    std::vector<uint8_t> landscape((size_t)1280 * 720 * 3 / 2, 0x31);
    CHECK(publish_nv12_frame(landscape.data(), landscape.size(), 1280, 720));
    CHECK(g_shm->width == 1280 && g_shm->height == 720);
    CHECK(g_shm->write_seq == 2);
    CHECK(storage.guards());

    // 模拟运行中把横屏视频切换为竖屏：inode/mapping 不变，只发布新尺寸完整帧。
    std::vector<uint8_t> portrait((size_t)720 * 1280 * 3 / 2, 0x72);
    CHECK(publish_nv12_frame(portrait.data(), portrait.size(), 720, 1280));
    CHECK(g_shm->width == 720 && g_shm->height == 1280);
    CHECK(g_shm->write_seq == 4);
    CHECK(std::memcmp(g_shm->frame, portrait.data(), portrait.size()) == 0);
    CHECK(storage.guards());
    return true;
}

static bool test_color_metadata_and_clear_generation() {
    Storage storage(4, 4);
    uint8_t frame[24];
    for (int i = 0; i < 24; i++) frame[i] = (uint8_t)(i * 3 + 1);
    g_generation = g_shm->generation = 7;
    CHECK(publish_nv12_frame(frame, sizeof(frame), 4, 4, 1, 1));
    CHECK(g_shm->write_seq == 2 && g_shm->generation == 7);
    CHECK(g_shm->color_standard == 1 && g_shm->color_range == 1);

    Java_com_nvshen_chmp4_VCamManager_nativeClearFrame(nullptr, nullptr);
    CHECK(g_shm->write_seq == 0 && g_shm->read_seq == 0);
    CHECK(g_shm->generation == 8 && g_generation == 8);
    for (int i = 0; i < 24; i++) frame[i] ^= 0x7F;
    CHECK(publish_nv12_frame(frame, sizeof(frame), 4, 4, 6, 2));
    CHECK(g_shm->write_seq == 2 && g_shm->generation == 8);
    CHECK(g_shm->color_standard == 6 && g_shm->color_range == 2);
    CHECK(std::memcmp(g_shm->frame, frame, sizeof(frame)) == 0);
    CHECK(storage.guards());
    return true;
}

static bool test_checked_size_matches_nv12_contract() {
    size_t bytes = 0;
    CHECK(checked_nv12_size(1920, 1080, &bytes));
    CHECK(bytes == 1920u * 1080u * 3u / 2u);
    CHECK(!checked_nv12_size(1922, 1080, &bytes));
    CHECK(!checked_nv12_size(1920, 1081, &bytes));
    CHECK(!checked_nv12_size(1, 1, &bytes));
    CHECK(!checked_nv12_size(4, 4, nullptr));
    return true;
}

static bool test_display_transform_shared_abi() {
    Storage storage(4, 4);
    Java_com_nvshen_chmp4_VCamManager_nativeSetMirror(nullptr, nullptr, JNI_TRUE);
    Java_com_nvshen_chmp4_VCamManager_nativeSetRotation(nullptr, nullptr, 90);
    CHECK(g_shm->mirror == 1 && g_shm->rotation == 90);
    Java_com_nvshen_chmp4_VCamManager_nativeSetRotation(nullptr, nullptr, -90);
    CHECK(g_shm->rotation == 270);
    Java_com_nvshen_chmp4_VCamManager_nativeSetRotation(nullptr, nullptr, 45);
    CHECK(g_shm->rotation == 0);
    Java_com_nvshen_chmp4_VCamManager_nativeSetRotation(nullptr, nullptr, 450);
    CHECK(g_shm->rotation == 90);
    CHECK(offsetof(VCamShm, rotation) == 44);
    CHECK(offsetof(VCamShm, hook_abi) == 48);
    CHECK(offsetof(VCamShm, hook_pid) == 52);
    CHECK(offsetof(VCamShm, photo_write_seq) == 56);
    CHECK(offsetof(VCamShm, photo_size) == 60);
    CHECK(offsetof(VCamShm, photo_width) == 64);
    CHECK(offsetof(VCamShm, photo_height) == 68);
    CHECK(offsetof(VCamShm, frame) == 512);
    return true;
}

static bool test_hook_handshake_getters() {
    Storage storage(4, 4);
    g_shm->hook_abi = 3;
    g_shm->hook_pid = 4321;
    CHECK(Java_com_nvshen_chmp4_VCamManager_nativeGetHookAbi(nullptr, nullptr) == 3);
    CHECK(Java_com_nvshen_chmp4_VCamManager_nativeGetHookPid(nullptr, nullptr) == 4321);
    return true;
}

static bool test_photo_jpeg_publish_and_validation() {
    PhotoStorage storage;
    const uint8_t jpeg[] = {
        0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0x00,
        0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0xFF, 0xD9
    };
    CHECK(publish_photo_jpeg(jpeg, sizeof(jpeg), 640, 480));
    CHECK(g_shm->photo_write_seq == 2 && g_shm->photo_size == sizeof(jpeg));
    CHECK(g_shm->photo_width == 640 && g_shm->photo_height == 480);
    CHECK(Java_com_nvshen_chmp4_VCamManager_nativeGetPhotoSeq(nullptr, nullptr) == 2);
    CHECK(std::memcmp((uint8_t*)g_shm + VCAM_PHOTO_OFFSET, jpeg, sizeof(jpeg)) == 0);
    CHECK(storage.guards());

    uint32_t seq = g_shm->photo_write_seq;
    CHECK(!publish_photo_jpeg(jpeg, sizeof(jpeg) - 1, 640, 480));
    CHECK(!publish_photo_jpeg(jpeg, sizeof(jpeg), 0, 480));
    CHECK(g_shm->photo_write_seq == seq);
    Java_com_nvshen_chmp4_VCamManager_nativeClearPhotoJpeg(nullptr, nullptr);
    CHECK(g_shm->photo_write_seq == 0 && g_shm->photo_size == 0);

    Storage tiny(4, 4);
    CHECK(!publish_photo_jpeg(jpeg, sizeof(jpeg), 640, 480));
    return true;
}

int main() {
    struct Test { const char* name; bool (*fn)(); } tests[] = {
        {"complete frames publish and preserve guards", test_complete_frames_publish_and_preserve_guards},
        {"short frame keeps sequence and previous complete frame", test_short_frame_does_not_publish_or_overwrite},
        {"invalid dimensions do not publish", test_invalid_dimensions_do_not_publish},
        {"null input and invalid shm do not publish", test_null_and_invalid_shm_do_not_publish},
        {"capacity check precedes sequence change", test_capacity_check_precedes_sequence_change},
        {"reserved capacity accepts landscape/portrait dimension changes", test_reserved_capacity_accepts_video_dimension_changes},
        {"color metadata and clear generation", test_color_metadata_and_clear_generation},
        {"NV12 size and dimension contract", test_checked_size_matches_nv12_contract},
        {"display rotation/mirror shared ABI", test_display_transform_shared_abi},
        {"hook handshake fields and JNI getters", test_hook_handshake_getters},
        {"photo jpeg publisher seqlock and validation", test_photo_jpeg_publish_and_validation},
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
    std::printf("ALL %d NV12 PUBLISHER TESTS PASSED\n", passed);
    return 0;
}

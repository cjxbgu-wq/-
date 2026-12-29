#pragma once
#include <cstdint>
#include <cstring>
#include <sys/mman.h>
#include <unistd.h>
#include <cerrno>
#include <android/log.h>

#define HOOK_STUB_SIZE  16
#define TRAMP_SIZE      32

static inline size_t hook_page_size() {
    long ps = sysconf(_SC_PAGESIZE);
    return (ps > 0) ? (size_t)ps : 4096;
}

static inline uintptr_t page_align_down(uintptr_t addr) {
    return addr & ~(uintptr_t)(hook_page_size() - 1);
}

static inline uintptr_t page_align_up(uintptr_t addr) {
    size_t ps = hook_page_size();
    return (addr + ps - 1) & ~(uintptr_t)(ps - 1);
}

// PAC 序言检测（供调用方判断是否记录日志；不再用于拒绝 hook）
static inline bool hook_has_pac_prologue(uintptr_t target) {
    if (!target) return false;
    uint32_t first = *(const uint32_t*)target;
    if (first == 0xD503233Fu || first == 0xD50323BFu) return true;
    for (int i = 1; i < 4; i++) {
        uint32_t insn = *(const uint32_t*)(target + i * 4);
        if (insn == 0xD503233Fu || insn == 0xD50323BFu) return true;
    }
    return false;
}

// ★★★ 修改：移除 PAC 拒绝逻辑（Android 16 QBC 入口有 PACIASP）★★★
//   原因：trampoline 拷贝 target 处 16 字节（含 PACIASP），
//         hook_fn 调 trampoline 时 LR=R_hook，trampoline 里 PACIASP 签 R_hook；
//         原函数末尾 AUTIASP 验证签名的 R_hook 成功；
//         最后原函数 RET 跳到 R_hook（hook_fn 返回地址），hook_fn 继续收尾 RET 到 caller。
//         整套流程自洽，PAC 不会崩。
static inline bool hook_install(uintptr_t target, uintptr_t hook_fn,
                                 uint8_t* backup_out) {
    if (!target || !hook_fn) return false;
    if ((target & 3) != 0) return false;

    // 注意：不再在此处拒绝 PAC。调用方（camera_hook.cpp install_hook）负责记日志。
    // Android 13/14/15 上 PAC 是可选特性，此改动对旧版无影响。

    memcpy(backup_out, (void*)target, HOOK_STUB_SIZE);

    uintptr_t start = page_align_down(target);
    uintptr_t end   = page_align_up(target + HOOK_STUB_SIZE);
    size_t len = (size_t)(end - start);

    if (mprotect((void*)start, len, PROT_READ | PROT_WRITE) != 0)
        return false;

    uint32_t* p32 = (uint32_t*)target;
    p32[0] = 0x58000051u;   // LDR X17, [PC, #8]
    p32[1] = 0xD61F0220u;   // BR X17
    uint64_t* p64 = (uint64_t*)(target + 8);
    *p64 = (uint64_t)hook_fn;

    __builtin___clear_cache((char*)target, (char*)(target + HOOK_STUB_SIZE));
    __asm__ __volatile__("dsb ish; isb" ::: "memory");

    mprotect((void*)start, len, PROT_READ | PROT_EXEC);
    return true;
}

static inline void hook_make_trampoline(uintptr_t original_target,
                                         const uint8_t* backup,
                                         uint8_t* tramp) {
    memcpy(tramp, backup, HOOK_STUB_SIZE);

    uint32_t* p32 = (uint32_t*)(tramp + HOOK_STUB_SIZE);
    p32[0] = 0x58000051u;
    p32[1] = 0xD61F0220u;
    uint64_t* p64 = (uint64_t*)(tramp + HOOK_STUB_SIZE + 8);
    *p64 = original_target + HOOK_STUB_SIZE;

    __builtin___clear_cache((char*)tramp, (char*)(tramp + TRAMP_SIZE));
    __asm__ __volatile__("dsb ish; isb" ::: "memory");
}

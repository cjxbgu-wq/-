#pragma once
#include <cstdint>
#define HOOK_STUB_SIZE 16
#define TRAMP_SIZE 32
static inline bool hook_has_pac_prologue(uintptr_t) { return false; }
static inline bool hook_install(uintptr_t, uintptr_t, uint8_t*) { return false; }
static inline void hook_make_trampoline(uintptr_t, const uint8_t*, uint8_t*) {}

// injector.cpp
// ptrace-based injector for Android (arm64)
// Uses android_dlopen_ext with library_fd to bypass namespace path restrictions

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/ptrace.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/mman.h>
#include <sys/uio.h>
#include <sys/syscall.h>
#include <asm/ptrace.h>
#include <android/log.h>
#include <android/dlext.h>
#include <dlfcn.h>
#include <elf.h>

#ifndef NT_PRSTATUS
#define NT_PRSTATUS 1
#endif

#define TAG "vcam_injector"
#define LOG(...) __android_log_print(ANDROID_LOG_INFO, TAG, __VA_ARGS__)
#define ERR(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

static pid_t find_pid_by_name(const char* name) {
    DIR* d = opendir("/proc");
    if (!d) return -1;
    struct dirent* ent;
    while ((ent = readdir(d)) != nullptr) {
        pid_t pid = (pid_t)atoi(ent->d_name);
        if (pid <= 0) continue;
        char path[64], comm[256];
        snprintf(path, sizeof(path), "/proc/%d/cmdline", pid);
        FILE* f = fopen(path, "r");
        if (!f) continue;
        size_t n = fread(comm, 1, sizeof(comm) - 1, f);
        fclose(f);
        comm[n] = 0;
        if (strstr(comm, name)) {
            closedir(d);
            return pid;
        }
    }
    closedir(d);
    return -1;
}

static uintptr_t get_module_base(pid_t pid, const char* module) {
    char path[64];
    snprintf(path, sizeof(path), "/proc/%d/maps", pid);
    FILE* f = fopen(path, "r");
    if (!f) return 0;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (!strstr(line, module)) continue;
        uintptr_t base = strtoull(line, nullptr, 16);
        fclose(f);
        return base;
    }
    fclose(f);
    return 0;
}

static bool find_local_mapping_path(const char* substr, char* out, size_t out_len) {
    FILE* f = fopen("/proc/self/maps", "r");
    if (!f) return false;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (!strstr(line, substr)) continue;
        char* p = strrchr(line, ' ');
        if (!p) continue;
        p++;
        size_t n = strlen(p);
        while (n > 0 && (p[n - 1] == '\n' || p[n - 1] == '\r')) p[--n] = 0;
        if (p[0] != '/') continue;
        snprintf(out, out_len, "%s", p);
        fclose(f);
        return true;
    }
    fclose(f);
    return false;
}

static uintptr_t find_nx_addr(pid_t pid) {
    char path[64];
    snprintf(path, sizeof(path), "/proc/%d/maps", pid);
    FILE* f = fopen(path, "r");
    if (!f) return 0x1;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        uintptr_t start, end;
        char perms[8];
        if (sscanf(line, "%lx-%lx %7s", &start, &end, perms) != 3) continue;
        if (perms[0] == 'r' && perms[1] == '-' && perms[2] == '-') {
            if (end - start >= 4096) {
                fclose(f);
                return start;
            }
        }
    }
    fclose(f);
    return 0x1;
}

static bool find_symbol_offset_in_elf(const char* elf_path, const char* sym_name,
                                      uintptr_t* out_offset) {
    int fd = open(elf_path, O_RDONLY);
    if (fd < 0) return false;

    struct stat st;
    if (fstat(fd, &st) != 0) { close(fd); return false; }

    void* elf = mmap(nullptr, st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if (elf == MAP_FAILED) return false;

    bool found = false;
    Elf64_Ehdr* ehdr = (Elf64_Ehdr*)elf;
    if (memcmp(ehdr->e_ident, ELFMAG, SELFMAG) == 0 &&
        ehdr->e_ident[EI_CLASS] == ELFCLASS64) {

        Elf64_Shdr* shdrs = (Elf64_Shdr*)((char*)elf + ehdr->e_shoff);
        Elf64_Shdr* shstr_hdr = &shdrs[ehdr->e_shstrndx];
        const char* shstr = (char*)elf + shstr_hdr->sh_offset;

        Elf64_Shdr* dynsym_hdr = nullptr;
        Elf64_Shdr* dynstr_hdr = nullptr;
        for (int i = 0; i < ehdr->e_shnum; i++) {
            const char* name = shstr + shdrs[i].sh_name;
            if (strcmp(name, ".dynsym") == 0) dynsym_hdr = &shdrs[i];
            if (strcmp(name, ".dynstr") == 0) dynstr_hdr = &shdrs[i];
        }

        if (dynsym_hdr && dynstr_hdr) {
            Elf64_Sym* syms = (Elf64_Sym*)((char*)elf + dynsym_hdr->sh_offset);
            const char* strs = (char*)elf + dynstr_hdr->sh_offset;
            int nsym = dynsym_hdr->sh_size / sizeof(Elf64_Sym);

            for (int i = 0; i < nsym; i++) {
                if (syms[i].st_value == 0) continue;
                const char* name = strs + syms[i].st_name;
                if (strcmp(name, sym_name) == 0) {
                    *out_offset = (uintptr_t)syms[i].st_value;
                    found = true;
                    break;
                }
            }
        }
    }

    munmap(elf, st.st_size);
    return found;
}

static uintptr_t find_remote_symbol_from_elf(pid_t pid,
                                             const char* local_elf_path,
                                             const char* remote_module_substr,
                                             const char* sym_name) {
    uintptr_t offset = 0;
    if (!find_symbol_offset_in_elf(local_elf_path, sym_name, &offset)) {
        ERR("symbol %s not found in %s", sym_name, local_elf_path);
        return 0;
    }

    uintptr_t base = get_module_base(pid, remote_module_substr);
    if (!base) {
        ERR("remote module %s not found", remote_module_substr);
        return 0;
    }

    LOG("symbol %s: offset=0x%lx base=0x%lx -> 0x%lx",
        sym_name, offset, base, base + offset);
    return base + offset;
}

static int remote_read(pid_t pid, uintptr_t addr, void* buf, size_t len) {
    struct iovec local  = { buf,         len };
    struct iovec remote = { (void*)addr, len };
    ssize_t n = process_vm_readv(pid, &local, 1, &remote, 1, 0);
    return (n == (ssize_t)len) ? 0 : -1;
}

static int remote_write(pid_t pid, uintptr_t addr, const void* buf, size_t len) {
    struct iovec local  = { (void*)buf,  len };
    struct iovec remote = { (void*)addr, len };
    ssize_t n = process_vm_writev(pid, &local, 1, &remote, 1, 0);
    return (n == (ssize_t)len) ? 0 : -1;
}

static long remote_call6(pid_t pid, uintptr_t func,
                         uintptr_t a0, uintptr_t a1,
                         uintptr_t a2, uintptr_t a3,
                         uintptr_t a4, uintptr_t a5,
                         uintptr_t fake_ret_addr) {
    struct user_pt_regs saved_regs, regs;
    struct iovec iov = { &saved_regs, sizeof(saved_regs) };

    if (ptrace(PTRACE_GETREGSET, pid, (void*)NT_PRSTATUS, &iov) < 0) {
        ERR("GETREGSET failed: %s", strerror(errno));
        return -1;
    }
    memcpy(&regs, &saved_regs, sizeof(regs));

    regs.regs[0] = a0;
    regs.regs[1] = a1;
    regs.regs[2] = a2;
    regs.regs[3] = a3;
    regs.regs[4] = a4;
    regs.regs[5] = a5;
    regs.pc      = func;
    regs.regs[30] = fake_ret_addr;

    iov.iov_base = &regs;
    if (ptrace(PTRACE_SETREGSET, pid, (void*)NT_PRSTATUS, &iov) < 0) {
        ERR("SETREGSET failed: %s", strerror(errno));
        return -1;
    }

    if (ptrace(PTRACE_CONT, pid, nullptr, nullptr) < 0) {
        ERR("CONT failed: %s", strerror(errno));
        return -1;
    }

    int status;
    waitpid(pid, &status, 0);

    if (!WIFSTOPPED(status)) {
        ERR("process died during remote_call, status=0x%x", status);
        return -1;
    }

    struct user_pt_regs ret_regs;
    iov.iov_base = &ret_regs;
    iov.iov_len  = sizeof(ret_regs);
    ptrace(PTRACE_GETREGSET, pid, (void*)NT_PRSTATUS, &iov);
    long ret = (long)ret_regs.regs[0];

    iov.iov_base = &saved_regs;
    iov.iov_len  = sizeof(saved_regs);
    ptrace(PTRACE_SETREGSET, pid, (void*)NT_PRSTATUS, &iov);

    return ret;
}

static uintptr_t remote_mmap(pid_t pid, size_t length) {
    char libc_path[256] = {0};
    if (!find_local_mapping_path("libc.so", libc_path, sizeof(libc_path))) {
        strcpy(libc_path, "/apex/com.android.runtime/lib64/bionic/libc.so");
    }

    uintptr_t mmap_fn = find_remote_symbol_from_elf(pid, libc_path, "libc.so", "mmap");
    if (!mmap_fn) {
        ERR("Cannot find remote libc!mmap");
        return 0;
    }

    uintptr_t fake_ret = find_nx_addr(pid);

    long ret = remote_call6(pid, mmap_fn,
                            0, length,
                            PROT_READ | PROT_WRITE,
                            MAP_PRIVATE | MAP_ANONYMOUS,
                            (uintptr_t)-1, 0,
                            fake_ret);

    uintptr_t addr = (uintptr_t)ret;
    if (addr > 0xFFFFFFF000000000ULL || addr == 0) {
        ERR("remote_mmap failed: ret=0x%lx", ret);
        return 0;
    }
    LOG("remote_mmap OK: 0x%lx", addr);
    return addr;
}

static int inject_library(pid_t pid, const char* lib_path) {
    // ★ 新增：打印 host page size（Android 16 可能是 16384）
    LOG("Injecting %s into pid %d (host page_size=%ld)",
        lib_path, pid, (long)sysconf(_SC_PAGESIZE));

    if (ptrace(PTRACE_ATTACH, pid, nullptr, nullptr) < 0) {
        ERR("PTRACE_ATTACH failed: %s", strerror(errno));
        return -1;
    }
    int status;
    waitpid(pid, &status, 0);
    LOG("Attached");

    uintptr_t remote_mem = remote_mmap(pid, 4096);
    if (!remote_mem) {
        ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
        return -1;
    }

    // [0..63]   real path
    // [64..127] fake accessible path
    // [128..]   android_dlextinfo
    // [256]     fake ret
    size_t path_len = strlen(lib_path) + 1;
    if (remote_write(pid, remote_mem, lib_path, path_len) < 0) {
        ERR("remote_write real path failed");
        ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
        return -1;
    }

    const char* fake_path = "/system/lib64/libvcam_hook.so";
    remote_write(pid, remote_mem + 64, fake_path, strlen(fake_path) + 1);

    char libc_path[256] = {0};
    if (!find_local_mapping_path("libc.so", libc_path, sizeof(libc_path))) {
        strcpy(libc_path, "/apex/com.android.runtime/lib64/bionic/libc.so");
    }

    uintptr_t open_fn = find_remote_symbol_from_elf(pid, libc_path, "libc.so", "open");
    if (!open_fn) {
        ERR("Cannot find remote libc!open");
        ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
        return -1;
    }

    uintptr_t fake_ret = remote_mem + 256;
    long fd = remote_call6(pid, open_fn,
                           remote_mem, O_RDONLY,
                           0, 0, 0, 0,
                           fake_ret);
    LOG("remote open returned fd=%ld", fd);
    if (fd < 0) {
        ERR("remote open %s failed: %ld", lib_path, fd);
        ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
        return -1;
    }

    android_dlextinfo ext{};
    ext.flags = ANDROID_DLEXT_USE_LIBRARY_FD;
    ext.library_fd = (int)fd;
    ext.library_fd_offset = 0;

    uintptr_t ext_addr = remote_mem + 128;
    if (remote_write(pid, ext_addr, &ext, sizeof(ext)) < 0) {
        ERR("remote_write extinfo failed");
        ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
        return -1;
    }

    char linker_path[256] = {0};
    if (!find_local_mapping_path("linker64", linker_path, sizeof(linker_path))) {
        strcpy(linker_path, "/apex/com.android.runtime/bin/linker64");
    }

    uintptr_t dl_ext_fn = find_remote_symbol_from_elf(
        pid, linker_path, "linker64", "__loader_android_dlopen_ext");

    uintptr_t caller = get_module_base(pid, "libcameraservice.so");
    if (!caller) caller = get_module_base(pid, "libandroid.so");
    if (!caller) caller = get_module_base(pid, "libc.so");

    long handle = 0;

    if (dl_ext_fn) {
        LOG("Using linker64!__loader_android_dlopen_ext @ 0x%lx caller=0x%lx",
            dl_ext_fn, caller);
        handle = remote_call6(pid, dl_ext_fn,
                              remote_mem + 64, // fake accessible path
                              RTLD_NOW | RTLD_GLOBAL,
                              ext_addr,
                              caller,
                              0, 0,
                              fake_ret);
    } else {
        ERR("__loader_android_dlopen_ext not found, fallback to __loader_dlopen");
        uintptr_t dl_fn = find_remote_symbol_from_elf(
            pid, linker_path, "linker64", "__loader_dlopen");
        if (!dl_fn) {
            ERR("Cannot find remote dlopen");
            ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
            return -1;
        }
        handle = remote_call6(pid, dl_fn,
                              remote_mem,
                              0,
                              RTLD_NOW | RTLD_GLOBAL,
                              caller,
                              0, 0,
                              fake_ret);
    }

    LOG("android_dlopen_ext returned 0x%lx", (uintptr_t)handle);

    ptrace(PTRACE_DETACH, pid, nullptr, (void*)0);
    LOG("Detached");

    return handle ? 0 : -1;
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printf("Usage: vcam_injector <lib_path> [pid]\n");
        return 1;
    }

    const char* lib_path = argv[1];
    pid_t pid;

    if (argc >= 3) {
        pid = (pid_t)atoi(argv[2]);
    } else {
        pid = find_pid_by_name("cameraserver");
        if (pid < 0) {
            ERR("Cannot find cameraserver");
            return 1;
        }
    }

    LOG("Target: pid=%d lib=%s", pid, lib_path);
    int ret = inject_library(pid, lib_path);
    if (ret == 0) {
        LOG("Injection successful");
    } else {
        LOG("Injection failed");
    }
    return ret;
}

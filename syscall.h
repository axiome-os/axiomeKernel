#ifndef AXIOME_SYSCALL_H
#define AXIOME_SYSCALL_H

#include <stddef.h>
#include <stdint.h>

/*
 * Syscall numbers are defined in userspace/libc/syscall_numbers.h so the
 * kernel and the userspace libc share a single source of truth (issue #33).
 * Application space must never renumber these.
 */
#include "userspace/libc/syscall_numbers.h"

/* File-type bits for st_mode (subset of POSIX). */
#define S_IFREG 0x8000
#define S_IFDIR 0x4000
#define S_IFLNK 0xA000
#define S_IFIFO 0x1000

/* Stat structure returned by fstat/stat/lstat (layout must match userspace
   libc; Batch 0 expanded the old size/mode/nlink/ino-only layout, which is
   an intentional ABI break — all userspace is rebuilt from this tree). */
struct stat {
    uint64_t st_dev;
    uint64_t st_ino;
    uint32_t st_mode;
    uint32_t st_nlink;
    uint32_t st_uid;
    uint32_t st_gid;
    uint64_t st_size;
    int64_t  st_atime;
    int64_t  st_mtime;
    int64_t  st_ctime;
};

/* Filesystem statistics returned by statfs (must match userspace libc). */
struct statfs {
    uint64_t f_bsize;
    uint64_t f_blocks;
    uint64_t f_bfree;
    uint64_t f_bavail;
    uint64_t f_files;
    uint64_t f_ffree;
    uint32_t f_fsid;
    char     f_fstypename[16];
};

/* Physical memory totals returned by meminfo (must match userspace libc). */
struct meminfo {
    uint64_t total_bytes;
    uint64_t free_bytes;
};

/* System identity structure returned by uname (POSIX utsname). */
#define UTSNAME_LEN 65
struct utsname {
    char sysname[UTSNAME_LEN];
    char nodename[UTSNAME_LEN];
    char release[UTSNAME_LEN];
    char version[UTSNAME_LEN];
    char machine[UTSNAME_LEN];
    char domainname[UTSNAME_LEN];
};

void syscall_init(void);
/* Program STAR/LSTAR/SFMASK on the calling CPU (AP entry path). */
void syscall_cpu_init(void);
uint64_t syscall_dispatch(uint64_t n, uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6);

/* Validated userspace access (copy-in / copy-out). See kernel/syscall.c. */
int user_range_ok(uint64_t uptr, size_t n, int write);
long copy_from_user(void *dst, const void *src, size_t n);
long copy_to_user(void *dst, const void *src, size_t n);
/* Per-thread SHM/GEM tracking for detach + exit cleanup (syscall.c). */
void gem_track_owned(void *gem);
void gem_track_mapped(void *gem);

#endif

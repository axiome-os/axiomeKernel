#ifndef AXIOME_PTY_H
#define AXIOME_PTY_H

#include <stddef.h>
#include <stdint.h>

/* fd priv encoding in syscall.c (distinct from axw 1-based conn index). */
#define PTY_PRIV_MASTER_BIT 0x40000000u
#define PTY_PRIV_SLAVE_BIT  0x80000000u
#define PTY_PRIV_ENCODE(is_master, idx) \
    (((uint32_t)(idx) + 1u) | ((is_master) ? PTY_PRIV_MASTER_BIT : PTY_PRIV_SLAVE_BIT))
#define PTY_PRIV_IS(idx_priv) \
    (((idx_priv) & (PTY_PRIV_MASTER_BIT | PTY_PRIV_SLAVE_BIT)) != 0)
#define PTY_PRIV_IS_MASTER(idx_priv) \
    (((idx_priv) & PTY_PRIV_MASTER_BIT) != 0)
#define PTY_PRIV_INDEX(idx_priv) ((int)(((idx_priv) & 0x0FFFFFFFu) - 1u))

void pty_init(void);

/* Slot lifecycle (called from sys_open/sys_close/fork fd inheritance). */
void pty_ref(int idx, int is_master);
int pty_alloc_master(void);
void pty_close_master(int idx);
int pty_open_slave(int idx);
void pty_close_slave(int idx);

/* Byte streams (called from sys_read/sys_write). Return bytes or -errno. */
long pty_read_master(int idx, void *buf, size_t len, int nonblock);
long pty_read_slave(int idx, void *buf, size_t len, int nonblock);
int pty_pending(int idx, int is_master);
long pty_write_master(int idx, const void *buf, size_t len);
long pty_write_slave(int idx, const void *buf, size_t len);

/* ioctl routing (sys_ioctl). arg is the raw user pointer/value. */
long pty_ioctl(int idx, int is_master, uint32_t op, void *arg);

/* SYS_SETFG mirror for PTY session leaders; 1 when a slot matched. */
int pty_setfg_from_shell(int caller_pid, int fg_pid);

#endif

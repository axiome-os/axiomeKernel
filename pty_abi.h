#ifndef AXIOME_PTY_ABI_H
#define AXIOME_PTY_ABI_H

/* PTY ABI shared by kernel/pty.c and userspace (via -I kernel).
   Devices: /devices/ptmx (major 230 minor 0, allocates a slot on open),
   /devices/pts0..3 (minors 1..4, the slave ends). */

#include <stdint.h>

#define PTY_MAJOR 231 /* 227=input0 228=card0 229=axw0 230=aluminium0 */
#define PTY_MAX_SLOTS 4

/* ioctl numbers (own namespace, routed in sys_ioctl before DRM). */
#define PTY_IOC_GETIDX   0x50u /* arg: int* <- slot index (master fd) */
#define PTY_IOC_SETFG    0x51u /* arg: pid value (not a pointer)     */
#define PTY_IOC_GETTERM  0x52u /* arg: struct pty_termios* out       */
#define PTY_IOC_SETTERM  0x53u /* arg: struct pty_termios* in        */
#define TIOCGWINSZ_AX    0x5413u
#define TIOCSWINSZ_AX    0x5414u

/* termios-lite flags (subset, deliberately not POSIX layout). */
#define PTY_IFLAG_ICANON 0x01u /* line-buffered input with echo       */
#define PTY_IFLAG_ECHO   0x02u /* echo input back to the master       */
#define PTY_IFLAG_ISIG   0x04u /* Ctrl-C in canon mode -> SIGINT fg   */
#define PTY_IFLAG_ICRNL  0x08u /* CR -> NL on input                   */
#define PTY_OFLAG_OPOST  0x01u /* output post-processing              */
#define PTY_OFLAG_ONLCR  0x02u /* NL -> CR-NL on output               */

#define PTY_DEFAULT_IFLAG (PTY_IFLAG_ICANON | PTY_IFLAG_ECHO | \
                           PTY_IFLAG_ISIG | PTY_IFLAG_ICRNL)
#define PTY_DEFAULT_OFLAG (PTY_OFLAG_OPOST | PTY_OFLAG_ONLCR)

struct pty_termios {
    uint32_t iflag;
    uint32_t oflag;
    uint16_t rows;
    uint16_t cols;
    uint16_t pad;
};

struct pty_winsz {
    uint16_t rows;
    uint16_t cols;
    uint16_t x;
    uint16_t y;
};

#endif

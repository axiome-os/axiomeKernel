#ifndef AXIOME_AXFS2_H
#define AXIOME_AXFS2_H

/* AXFS2 root filesystem mount (see fs/axfs2 for the format core). */

struct block_dev;

/* Mount the AXFS2 volume found in partition `part` (0 = whole
   device) at `mp`. Mirrors axiomefs_mount_part. */
int axfs2_mount_part(int bus, int drive, int part, const char *mp);

/* Mount the AXFS2 volume on a generic block_dev. */
int axfs2_mount_block(struct block_dev *bd, int part, const char *mp);

#endif

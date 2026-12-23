#ifndef AXIOME_DEVFS_H
#define AXIOME_DEVFS_H

#include "driver.h"

struct dev_node {
    int kind;
    struct device *dev;
    /* Network pseudo-files (/Devices/Network/<if>/<attr>): which
       interface and which attribute this node refers to. */
    char ifname[16];
    int  net_file;
};

#endif

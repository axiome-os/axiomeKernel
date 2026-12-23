#include "vfs.h"
#include "driver.h"
#include "devfs.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "module.h"
#include "netdev.h"
#include "net_util.h"
#include "dhcp.h"
#include <stddef.h>

/* Synthetic filesystem mounted at "/Devices". The device registry (driver.c)
   is the source of truth; each registered device becomes a node. A synthetic
   "Network" directory exposes every netdev as /Devices/Network/<if>/<attr>. */

enum {
    DEV_ROOT = 0,
    DEV_NODE,      /* an ordinary device-registry entry */
    DEV_NET_ROOT,
    DEV_NET_IFACE,
    DEV_NET_FILE,
};

enum {
    NETF_IP = 0,
    NETF_NETMASK,
    NETF_GATEWAY,
    NETF_DNS,
    NETF_MAC,
    NETF_MTU,
    NETF_UP,
    NETF_STATS,
    NETF_DHCP,
    NETF_COUNT
};

static const char *const s_net_files[NETF_COUNT] = {
    "ip", "netmask", "gateway", "dns", "mac", "mtu", "up", "stats", "dhcp",
};

static void dcopy(char *dst, const char *src)
{
    int i = 0;
    for (; src[i] && i < MAX_NAME; i++)
        dst[i] = src[i];
    dst[i] = 0;
}

static void dev_inode_free(struct vnode *n);

/* ---- small text formatters (the kernel has no snprintf) ---- */

static int net_put(char *out, size_t cap, int pos, const char *s)
{
    while (*s && (size_t)pos + 1 < cap)
        out[pos++] = *s++;
    out[pos] = 0;
    return pos;
}

static int net_put_dec(char *out, size_t cap, int pos, uint64_t v)
{
    char tmp[21];
    int n = 0;
    if (v == 0)
        tmp[n++] = '0';
    while (v)
    {
        tmp[n++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (n > 0 && (size_t)pos + 1 < cap)
        out[pos++] = tmp[--n];
    out[pos] = 0;
    return pos;
}

static int net_put_ip(char *out, size_t cap, int pos, ip4_addr_t ip)
{
    for (int i = 0; i < 4; i++)
    {
        pos = net_put_dec(out, cap, pos, ip4_octet(ip, i));
        if (i < 3)
            pos = net_put(out, cap, pos, ".");
    }
    return pos;
}

/* Parse "a.b.c.d" (trailing newline allowed). 0 on success. */
static int parse_ip4(const char *s, ip4_addr_t *out)
{
    uint8_t o[4];
    for (int i = 0; i < 4; i++)
    {
        int v = 0, digits = 0;
        while (*s >= '0' && *s <= '9')
        {
            v = v * 10 + (*s - '0');
            if (v > 255)
                return -1;
            s++;
            digits++;
        }
        if (!digits)
            return -1;
        o[i] = (uint8_t)v;
        if (i < 3)
        {
            if (*s != '.')
                return -1;
            s++;
        }
    }
    if (*s && *s != '\n' && *s != '\r')
        return -1;
    *out = ip4_make(o[0], o[1], o[2], o[3]);
    return 0;
}

/* ---- /Devices/Network/<if>/<attr> ---- */

static size_t net_file_read(struct dev_node *dn, size_t off, void *buf,
                            size_t len)
{
    struct netdev *d = netdev_find(dn->ifname);
    if (!d)
        return 0;

    char tmp[512];
    int pos = 0;
    switch (dn->net_file)
    {
    case NETF_IP:
        pos = net_put_ip(tmp, sizeof(tmp), 0, d->ip);
        break;
    case NETF_NETMASK:
        pos = net_put_ip(tmp, sizeof(tmp), 0, d->netmask);
        break;
    case NETF_GATEWAY:
        pos = net_put_ip(tmp, sizeof(tmp), 0, d->gateway);
        break;
    case NETF_DNS:
        pos = net_put_ip(tmp, sizeof(tmp), 0, d->dns_server);
        break;
    case NETF_MAC:
        for (int i = 0; i < ETH_ALEN; i++)
        {
            static const char hex[] = "0123456789abcdef";
            char two[3] = { hex[d->mac[i] >> 4], hex[d->mac[i] & 0xF], 0 };
            if (i)
                pos = net_put(tmp, sizeof(tmp), pos, ":");
            pos = net_put(tmp, sizeof(tmp), pos, two);
        }
        break;
    case NETF_MTU:
        pos = net_put_dec(tmp, sizeof(tmp), 0, d->mtu);
        break;
    case NETF_UP:
        pos = net_put(tmp, sizeof(tmp), 0, d->admin_down ? "down" : "up");
        break;
    case NETF_DHCP:
        pos = net_put(tmp, sizeof(tmp), 0, dhcp_running() ? "running" : "idle");
        break;
    case NETF_STATS:
        pos = net_put(tmp, sizeof(tmp), pos, "rx packets ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->rx_packets);
        pos = net_put(tmp, sizeof(tmp), pos, " bytes ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->rx_bytes);
        pos = net_put(tmp, sizeof(tmp), pos, " dropped ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->rx_dropped);
        pos = net_put(tmp, sizeof(tmp), pos, "\ntx packets ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->tx_packets);
        pos = net_put(tmp, sizeof(tmp), pos, " bytes ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->tx_bytes);
        pos = net_put(tmp, sizeof(tmp), pos, " errors ");
        pos = net_put_dec(tmp, sizeof(tmp), pos, d->tx_errors);
        break;
    default:
        return 0;
    }
    pos = net_put(tmp, sizeof(tmp), pos, "\n");

    if (off >= (size_t)pos)
        return 0;
    size_t take = len;
    if (take > (size_t)pos - off)
        take = (size_t)pos - off;
    memcpy(buf, tmp + off, take);
    return take;
}

static size_t net_file_write(struct dev_node *dn, size_t off, const void *buf,
                             size_t len)
{
    struct netdev *d = netdev_find(dn->ifname);
    if (!d || off != 0 || len == 0 || len >= 64)
        return 0;

    char tmp[64];
    memcpy(tmp, buf, len);
    tmp[len] = 0;
    size_t orig = len;
    while (len > 0 && (tmp[len - 1] == '\n' || tmp[len - 1] == '\r'))
        tmp[--len] = 0;

    switch (dn->net_file)
    {
    case NETF_IP:
        if (parse_ip4(tmp, &d->ip) == 0) return orig;
        break;
    case NETF_NETMASK:
        if (parse_ip4(tmp, &d->netmask) == 0) return orig;
        break;
    case NETF_GATEWAY:
        if (parse_ip4(tmp, &d->gateway) == 0) return orig;
        break;
    case NETF_DNS:
        if (parse_ip4(tmp, &d->dns_server) == 0) return orig;
        break;
    case NETF_UP:
        if (strcmp(tmp, "up") == 0 || strcmp(tmp, "1") == 0)
        {
            d->admin_down = 0;
            return orig;
        }
        if (strcmp(tmp, "down") == 0 || strcmp(tmp, "0") == 0)
        {
            d->admin_down = 1;
            return orig;
        }
        break;
    case NETF_DHCP:
        if (strcmp(tmp, "start") == 0)
        {
            dhcp_start(d);
            return orig;
        }
        break;
    default:
        break;
    }
    return 0;
}

static int net_kind_is_dir(int kind)
{
    return kind == DEV_ROOT || kind == DEV_NET_ROOT || kind == DEV_NET_IFACE;
}

static struct vnode *dev_new(int kind, struct device *dev, const char *name,
                             const char *ifname, int net_file)
{
    struct vnode *n = (struct vnode *)kmalloc(sizeof(struct vnode));
    if (!n) return 0;
    memset(n, 0, sizeof(*n));
    dcopy(n->name, name);
    n->type = net_kind_is_dir(kind) ? VFS_DIR : VFS_FILE;
    /* Per-device permissions (root-owned, gid 0). ROLE_SYSTEM bypasses
       mode checks in the VFS, so daemons are unaffected; unprivileged
       users get nothing on sensitive devices. Previously every node
       was 0666: raw block write, fb mmap and keystroke capture were
       open()s away for any user. */
    n->v_uid = 0;
    n->v_gid = 0;
    if (net_kind_is_dir(kind))
        n->v_mode = 0755;
    else if (kind == DEV_NET_FILE)
        n->v_mode = (net_file == NETF_STATS || net_file == NETF_MAC ||
                     net_file == NETF_MTU) ? 0644 : 0600;
    else if ((dev && dev->type == DEV_BLOCK) ||
             strcmp(name, "fb0") == 0 || strcmp(name, "ttyS0") == 0 ||
             strcmp(name, "card0") == 0 ||
             /* input grab captures every keystroke incl. passwords */
             (name[0] == 'i' && name[1] == 'n' && name[2] == 'p' &&
              name[3] == 'u' && name[4] == 't'))
        n->v_mode = 0600;
    else
        n->v_mode = 0660;
    n->priv = kmalloc(sizeof(struct dev_node));
    if (!n->priv) { kfree(n); return 0; }
    struct dev_node *dn = (struct dev_node *)n->priv;
    dn->kind = kind;
    dn->dev = dev;
    dn->net_file = net_file;
    if (ifname)
    {
        int i = 0;
        for (; ifname[i] && i < 15; i++)
            dn->ifname[i] = ifname[i];
        dn->ifname[i] = 0;
    }
    /* Block device nodes report their capacity (in bytes) as the
     * vnode size, so stat()/lseek(SEEK_END) see the device length. */
    if (dev && dev->type == DEV_BLOCK && dev->total_sectors > 0)
        n->size = (size_t)(dev->total_sectors * 512);
    return n;
}

/* Resolve one path component below `dir`. */
static struct vnode *dev_lookup_one(struct vfs_super *sb, struct vnode *dir,
                                    const char *comp)
{
    if (!dir || dir->type != VFS_DIR)
        return 0;
    struct dev_node *base = (struct dev_node *)dir->priv;
    if (!base)
        return 0;

    struct vnode *n = 0;
    switch (base->kind)
    {
    case DEV_ROOT:
        if (strcmp(comp, "Network") == 0)
            n = dev_new(DEV_NET_ROOT, 0, comp, 0, 0);
        else
        {
            struct device *d = device_find(comp);
            if (d)
                n = dev_new(DEV_NODE, d, comp, 0, 0);
        }
        break;
    case DEV_NET_ROOT:
        if (netdev_find(comp))
            n = dev_new(DEV_NET_IFACE, 0, comp, comp, 0);
        break;
    case DEV_NET_IFACE:
        for (int i = 0; i < NETF_COUNT; i++)
            if (strcmp(comp, s_net_files[i]) == 0)
            {
                n = dev_new(DEV_NET_FILE, 0, comp, base->ifname, i);
                break;
            }
        break;
    default:
        break;
    }
    if (n)
        n->sb = sb;
    return n;
}

static struct vnode *dev_lookup(struct vfs_super *sb, struct vnode *dir,
                                const char *relpath)
{
    if (!dir || dir->type != VFS_DIR)
        return 0;
    const char *p = relpath;
    struct vnode *cur = dir;
    int cur_owned = 0;

    while (*p)
    {
        while (*p == '/') p++;
        if (!*p) break;
        const char *seg = p;
        while (*p && *p != '/') p++;
        size_t seglen = (size_t)(p - seg);
        if (seglen > MAX_NAME) seglen = MAX_NAME;
        char comp[MAX_NAME + 1];
        for (size_t i = 0; i < seglen; i++) comp[i] = seg[i];
        comp[seglen] = 0;

        if (strcmp(comp, ".") == 0)
            continue;
        if (strcmp(comp, "..") == 0)
            continue;   /* nothing above the /Devices root */

        struct vnode *next = dev_lookup_one(sb, cur, comp);
        if (cur_owned)
            dev_inode_free(cur);
        if (!next)
            return 0;
        cur = next;
        cur_owned = 1;
    }
    return cur;
}

static size_t dev_read(struct vfs_super *sb, struct vnode *n, size_t off,
                       void *buf, size_t len)
{
    (void)sb;
    if (!n || n->type == VFS_DIR || !n->priv)
        return 0;
    struct dev_node *dn = (struct dev_node *)n->priv;
    if (dn->kind == DEV_NET_FILE)
        return net_file_read(dn, off, buf, len);
    if (dn->kind == DEV_ROOT || !dn->dev)
        return 0;
    if (!dn->dev->ops.read)
        return 0;
    struct module *mod = module_of_device(dn->dev);
    if (!module_try_get(mod))
        return 0;
    long r = dn->dev->ops.read(dn->dev, off, buf, len);
    module_put(mod);
    /* size_t return: (size_t)-1 on error became a huge positive count
       to userspace (and advanced f->off by it). 0 = no progress. */
    return (r < 0) ? 0 : (size_t)r;
}

static size_t dev_write(struct vfs_super *sb, struct vnode *n, size_t off,
                        const void *buf, size_t len)
{
    (void)sb;
    if (!n || n->type == VFS_DIR || !n->priv)
        return 0;
    struct dev_node *dn = (struct dev_node *)n->priv;
    if (dn->kind == DEV_NET_FILE)
        return net_file_write(dn, off, buf, len);
    if (dn->kind == DEV_ROOT || !dn->dev)
        return 0;
    if (!dn->dev->ops.write)
        return 0;
    {
        struct module *mod = module_of_device(dn->dev);
        if (!module_try_get(mod))
            return 0;
        long r = dn->dev->ops.write(dn->dev, off, buf, len);
        module_put(mod);
        return (r < 0) ? 0 : (size_t)r;
    }
}

static int dev_list(struct vfs_super *sb, struct vnode *dir,
                    struct vfs_dirent *ents, int max)
{
    (void)sb;
    if (!dir || dir->type != VFS_DIR || !dir->priv)
        return -1;
    struct dev_node *dn = (struct dev_node *)dir->priv;

    int count = 0;
    if (count < max) { ents[count].type = DT_DIR; dcopy(ents[count].name, "."); }
    count++;
    if (count < max) { ents[count].type = DT_DIR; dcopy(ents[count].name, ".."); }
    count++;

    switch (dn->kind)
    {
    case DEV_ROOT:
    {
        struct device *devs[64];
        int n = device_enumerate(devs, 64);
        for (int i = 0; i < n; i++)
        {
            if (count < max)
            {
                ents[count].type =
                    (devs[i]->type == DEV_BLOCK) ? DT_DIR : DT_FILE;
                dcopy(ents[count].name, devs[i]->name);
            }
            count++;
        }
        if (count < max)
        {
            ents[count].type = DT_DIR;
            dcopy(ents[count].name, "Network");
        }
        count++;
        break;
    }
    case DEV_NET_ROOT:
    {
        struct netdev *nds[16];
        int n = netdev_enumerate(nds, 16);
        for (int i = 0; i < n; i++)
        {
            if (count < max)
            {
                ents[count].type = DT_DIR;
                dcopy(ents[count].name, nds[i]->name);
            }
            count++;
        }
        break;
    }
    case DEV_NET_IFACE:
        for (int i = 0; i < NETF_COUNT; i++)
        {
            if (count < max)
            {
                ents[count].type = DT_FILE;
                dcopy(ents[count].name, s_net_files[i]);
            }
            count++;
        }
        break;
    default:
        return -1;
    }
    return count;
}

static void dev_inode_free(struct vnode *n)
{
    if (!n) return;
    if (n->sb && n == n->sb->root)
        return;   /* keep the cached root inode (sb holds a reference) */
    if (n->priv) kfree(n->priv);
    kfree(n);
}

static long dev_mmap(struct vfs_super *sb, struct vnode *n, uint64_t off,
                      uint64_t virt, size_t len, uint64_t flags)
{
    (void)sb;
    if (!n || n->type == VFS_DIR || !n->priv)
        return -1;
    struct dev_node *dn = (struct dev_node *)n->priv;
    if (!dn->dev)
        return -1;
    if (!dn->dev->ops.mmap)
        return -1;
    {
        struct module *mod = module_of_device(dn->dev);
        if (!module_try_get(mod))
            return -1;
        long r = dn->dev->ops.mmap(dn->dev, off, virt, len, flags);
        module_put(mod);
        return r;
    }
}

static struct vfs_fops g_dev_ops = {
    .lookup = dev_lookup,
    .read   = dev_read,
    .write  = dev_write,
    .list   = dev_list,
    .mmap   = dev_mmap,
    .inode_free = dev_inode_free,
};

void devfs_init(void)
{
    struct vnode *root = dev_new(DEV_ROOT, 0, "/", 0, 0);
    if (!root) return;
    struct vfs_super *sb = vfs_mount("/Devices", FS_DEV, &g_dev_ops, 0);
    if (!sb)
    {
        dev_inode_free(root);
        return;
    }
    root->sb = sb;
    sb->root = root;
    printk("VFS: /Devices device filesystem mounted\n");
}

#include "elf.h"
#include "dynlink.h"
#include "printk.h"
#include "vmm.h"
#include "pmm.h"
#include "sched.h"
#include "string.h"
#include "slab.h"
#include "vfs.h"

/* AT_* tags for the initial auxiliary vector placed on the user stack
   (see linux/auxvec.h). */
#define AT_NULL     0
#define AT_PAGESZ   6
#define AT_ENTRY    9

/* Bounds on how many user pages one image may claim, so the per-page
   protection bookkeeping stays small even for hostile headers. */
#define ELF_MAX_SEG_PAGES (1u << 20)

/* Per-page coverage bits used to derive W^X protections. */
#define SEG_COVER_W 1
#define SEG_COVER_X 2

#define ELF_MAX_IMAGES 8
#define ELF_MAX_DEP_NAME 64

/* Initial user-stack pages mapped up front; the rest grows on demand via
   page-fault handling in isr_handlers.c (demand-paged stack, like Linux). */
#define INITIAL_STACK_PAGES 16

/* Where on the root partition a DT_NEEDED library (e.g. "libc.sl") may
   live. Tried in order; the image build plants libc.sl under /Libraries. */
static const char *const elf_lib_dirs[] = { "/Libraries/", "/Binaries/", "/bin/", "/", 0 };

/* Runtime image bookkeeping: the mapped segments plus the dynamic-link
   description of the image's ELF bytes (kept in kernel memory). */
struct elf_image {
    uint64_t span_lo;
    size_t span_pages;
    uint8_t *cover;                 /* W^(X) coverage bits per page */
    uint64_t highest;               /* end of mapped segments */
    int owns_buf;                   /* loader owns dyn.buf, free after reloc */
    char name[32];
    struct elf_object dyn;          /* points at the image file bytes */
};

static void elf_free_image(struct elf_image *img)
{
    if (img->cover)
    {
        kfree(img->cover);
        img->cover = 0;
    }
}

/* Release the loader-owned file-byte buffers after relocation, when the
   dynamic tables they back are no longer needed. */
static void elf_free_owned_buffers(struct elf_image *imgs, size_t nimg)
{
    for (size_t o = 0; o < nimg; o++)
    {
        if (imgs[o].owns_buf)
        {
            kfree((void *)(uintptr_t)imgs[o].dyn.buf);
            imgs[o].owns_buf = 0;
        }
    }
}

static int elf_valid(const struct elf64_ehdr *h)
{
    if (h->ei_magic != ELF_MAGIC)
        return 0;
    if (h->ei_class != ELFCLASS64)
        return 0;
    if (h->ei_data != ELFDATA2LSB)
        return 0;
    if (h->e_machine != EM_X86_64)
        return 0;
    if (h->e_phnum == 0)
        return 0;
    return 1;
}

/* Map every PT_LOAD segment of `data` into `mmu` (which must already be
   the active address space) and record the per-page protection coverage.
   Pages are left writable so the relocation pass can fill GOT/PLT slots;
   elf_load make_images_readonly() applies the final W^X protections. */
static int elf_map_image(struct mmu_root *mmu, const uint8_t *data, size_t size,
                         struct elf_image *img, int require_entry)
{
    memset(img, 0, sizeof(*img));
    img->dyn.buf = data;
    img->dyn.size = size;

    if (size < sizeof(struct elf64_ehdr))
        return -1;

    const struct elf64_ehdr *h = (const struct elf64_ehdr *)data;
    if (!elf_valid(h))
    {
        printk("ELF(%s): invalid header\n", img->name);
        return -1;
    }
    if (h->e_phentsize != sizeof(struct elf64_phdr) ||
        h->e_phoff > size || h->e_phnum > 1024 ||
        (uint64_t)h->e_phnum > (size - h->e_phoff) / sizeof(struct elf64_phdr))
    {
        printk("ELF(%s): invalid program headers\n", img->name);
        return -1;
    }

    const struct elf64_phdr *ph = (const struct elf64_phdr *)(data + h->e_phoff);

    if (require_entry)
    {
        int entry_ok = 0;
        for (uint16_t i = 0; i < h->e_phnum; i++)
        {
            if (ph[i].p_type != PT_LOAD)
                continue;
            if ((ph[i].p_flags & PF_X) && h->e_entry >= ph[i].p_vaddr &&
                h->e_entry < ph[i].p_vaddr + ph[i].p_memsz)
                entry_ok = 1;
        }
        if (!entry_ok)
        {
            printk("ELF(%s): entry outside executable segment\n", img->name);
            return -1;
        }
    }

    /* Compute the union of all PT_LOAD pages so per-page protections can be
       applied. A page shared by an executable and a writable segment must
       stay writable, and therefore non-executable. */
    uint64_t span_lo = UINT64_MAX;
    uint64_t span_hi = 0;
    for (uint16_t i = 0; i < h->e_phnum; i++)
    {
        if (ph[i].p_type != PT_LOAD)
            continue;
        if (ph[i].p_filesz > ph[i].p_memsz || ph[i].p_offset > size ||
            ph[i].p_filesz > size - ph[i].p_offset ||
            ph[i].p_vaddr + ph[i].p_memsz < ph[i].p_vaddr)
        {
            printk("ELF(%s): invalid segment\n", img->name);
            return -1;
        }
        /* Segments must live in the user window. The loader switches
           to the new root, whose kernel-half entries are shared with
           the kernel root: a PT_LOAD at a kernel VA would split
           shared kernel huge pages or publish USER|WRITE entries in
           shared kernel tables (global kernel-VA alias). */
        if (ph[i].p_memsz > 0 &&
            (ph[i].p_vaddr < USERSPACE_BASE ||
             ph[i].p_vaddr + ph[i].p_memsz > 0x0000800000000000ULL))
        {
            printk("ELF(%s): segment outside user window\n", img->name);
            return -1;
        }
        /* Byte-range overlap between PT_LOADs is malformed (adjacent
           segments may share a boundary page, handled by the cover
           pass, but overlapping bytes silently dropped data). */
        for (uint16_t j = 0; j < i; j++)
        {
            if (ph[j].p_type != PT_LOAD || ph[j].p_memsz == 0 ||
                ph[i].p_memsz == 0)
                continue;
            if (ph[i].p_vaddr < ph[j].p_vaddr + ph[j].p_memsz &&
                ph[j].p_vaddr < ph[i].p_vaddr + ph[i].p_memsz)
            {
                printk("ELF(%s): overlapping segments\n", img->name);
                return -1;
            }
        }
        uint64_t vlo = ph[i].p_vaddr & ~0xFFFULL;
        uint64_t vhi = (ph[i].p_vaddr + ph[i].p_memsz + 0xFFFULL) & ~0xFFFULL;
        if (vlo < span_lo) span_lo = vlo;
        if (vhi > span_hi) span_hi = vhi;
    }
    uint64_t span_pages = (span_hi - span_lo) / PAGE_SIZE;
    if (span_pages > ELF_MAX_SEG_PAGES)
    {
        printk("ELF(%s): segment span too large (%lu pages)\n",
               img->name, (unsigned long)span_pages);
        return -1;
    }
    uint8_t *cover = kmalloc(span_pages ? (size_t)span_pages : 1);
    if (!cover)
        return -1;
    memset(cover, 0, span_pages ? (size_t)span_pages : 1);
    /* Publish immediately: every failure return below relies on the
       caller's elf_free_image() cleanup, which only frees img->cover.
       Assigning on success leaked up to 1 MiB per failed execve. */
    img->cover = cover;

    for (uint16_t i = 0; i < h->e_phnum; i++)
    {
        if (ph[i].p_type != PT_LOAD)
            continue;
        uint64_t vstart = ph[i].p_vaddr & ~0xFFFULL;
        uint64_t vend   = (ph[i].p_vaddr + ph[i].p_memsz + 0xFFFULL) & ~0xFFFULL;
        for (uint64_t va = vstart; va < vend; va += PAGE_SIZE)
        {
            uint64_t idx = (va - span_lo) / PAGE_SIZE;
            if (ph[i].p_flags & PF_W)
                cover[idx] |= SEG_COVER_W;
            if (ph[i].p_flags & PF_X)
                cover[idx] |= SEG_COVER_X;
        }
    }

    uint64_t highest = 0;
    for (uint16_t i = 0; i < h->e_phnum; i++)
    {
        if (ph[i].p_type != PT_LOAD)
            continue;

        uint64_t vaddr  = ph[i].p_vaddr;
        uint64_t filesz = ph[i].p_filesz;
        uint64_t memsz  = ph[i].p_memsz;
        uint64_t offset = ph[i].p_offset;

        uint64_t vstart = vaddr & ~0xFFFULL;
        uint64_t vend   = (vaddr + memsz + 0xFFFULL) & ~0xFFFULL;
        uint64_t pages  = (vend - vstart) / PAGE_SIZE;

        for (uint64_t p = 0; p < pages; p++)
        {
            /* Loading multi-megabyte images sector-by-sector under
               TCG can take seconds; yield periodically so the syscall
               (IF off) does not monopolize this CPU - elf_load already
               records the new mmu in cur->mmu, so a switch-out/resume
               restores the right CR3 via the switch tail. */
            if ((p & 0xFF) == 0 && sched_current())
                sched_yield();
            uint64_t va = vstart + p * PAGE_SIZE;
            if (vmm_virt_to_phys_in(mmu, va) != 0)
                continue;   /* page shared with a previous segment */

            uint64_t phys = (uint64_t)pmm_alloc_frame();
            if (!phys)
            {
                printk("ELF(%s): OOM mapping 0x%lx\n", img->name, va);
                return -1;
            }
            /* Map writable temporarily so image bytes and relocation data
               can be written; final W^X protections come afterwards. */
            if (vmm_map_page_in(mmu, va, phys, MMU_USER | MMU_WRITE) < 0)
            {
                pmm_free_frame((void *)phys);
                printk("ELF(%s): map failed 0x%lx\n", img->name, va);
                return -1;
            }

            uint64_t copy_off = va - vaddr;
            uint64_t file_off = offset + copy_off;
            uint64_t file_end = offset + filesz;

            if (file_off < file_end)
            {
                uint64_t copy_len = PAGE_SIZE;
                if (file_off + copy_len > file_end)
                    copy_len = file_end - file_off;
                memcpy((void *)va, data + file_off, (size_t)copy_len);
                if (copy_len < PAGE_SIZE)
                    memset((void *)(va + copy_len), 0,
                           PAGE_SIZE - copy_len);
            }
            else
            {
                memset((void *)va, 0, PAGE_SIZE);
            }
        }

        if (vaddr + memsz > highest)
            highest = vaddr + memsz;
    }

    img->span_lo = span_lo;
    img->span_pages = (size_t)span_pages;
    img->cover = cover;
    img->highest = highest;

    if (elf_parse_dynamic(&img->dyn) < 0)
    {
        printk("ELF(%s): bad dynamic data\n", img->name);
        return -1;
    }
    return 0;
}

/* Load the DT_NEEDED libraries of the main image (imgs[0]) into the same
   address space, appending them after it. */
static int elf_load_dependencies(struct mmu_root *mmu, struct elf_image *imgs,
                                 size_t *nimg)
{
    struct elf_image *main = &imgs[0];
    if (!main->dyn.info.has_dynamic)
        return 0;

    const struct elf_dyninfo *di = &main->dyn.info;
    if (di->dynstr_off == 0 && di->nneeded > 0)
        return -1;

    /* Load dependencies iteratively. Each newly loaded library may itself
       have DT_NEEDED entries, so we keep scanning until no new libraries are
       added. This handles transitive dependencies (e.g. axmui.sl -> libfreetype.sl). */
    for (size_t i = 0; i < *nimg; i++)
    {
        struct elf_image *cur = &imgs[i];
        if (!cur->dyn.info.has_dynamic)
            continue;

        const struct elf_dyninfo *cdi = &cur->dyn.info;
        if (cdi->dynstr_off == 0 && cdi->nneeded > 0)
            return -1;

        char name[ELF_MAX_DEP_NAME];
        for (int d = 0; d < cdi->nneeded; d++)
        {
            uint32_t off = cdi->needed_off[d];
            if (off >= cdi->dynstr_size)
                return -1;
            const uint8_t *s = cur->dyn.buf + cdi->dynstr_off + off;
            size_t limit = cdi->dynstr_size - off;
            size_t n = 0;
            while (n < sizeof(name) - 1 && n < limit && s[n])
            {
                name[n] = (char)s[n];
                n++;
            }
            if (n >= limit)
                return -1; /* no NUL inside the dynstr: malformed */
            name[n] = 0;
            if (n == 0 || n >= sizeof(name) - 1)
                return -1;

            /* Skip if already loaded. */
            int already = 0;
            for (size_t k = 0; k < *nimg; k++)
            {
                if (strcmp(imgs[k].name, name) == 0)
                {
                    already = 1;
                    break;
                }
            }
            if (already)
                continue;

            int loaded = 0;
            for (int dir = 0; elf_lib_dirs[dir]; dir++)
            {
                char path[128];
                size_t pl = 0;
                while (elf_lib_dirs[dir][pl])
                {
                    path[pl] = elf_lib_dirs[dir][pl];
                    pl++;
                }
                if (pl + n >= sizeof(path))
                    return -1;
                memcpy(path + pl, name, n + 1);

                uint8_t *buf = 0;
                size_t sz = 0;
                if (vfs_read_file(path, &buf, &sz) != 0)
                    continue;
                if (*nimg >= ELF_MAX_IMAGES)
                {
                    printk("DYN: too many images for '%s'\n", name);
                    kfree(buf);
                    return -1;
                }
                struct elf_image *dep = &imgs[(*nimg)++];
                memset(dep, 0, sizeof(*dep));
                memcpy(dep->name, name, strlen(name) < sizeof(dep->name) ?
                            strlen(name) : sizeof(dep->name) - 1);
                if (elf_map_image(mmu, buf, sz, dep, 0) < 0)
                {
                    printk("DYN: failed to map library '%s'\n", path);
                    kfree(buf);
                    elf_free_image(dep);
                    (*nimg)--;
                    return -1;
                }
                dep->owns_buf = 1;  /* keep bytes until relocation is applied */
                loaded = 1;
                break;
            }
            if (!loaded)
            {
                printk("DYN: library '%s' not found\n", name);
                return -1;
            }
        }
    }
    return 0;
}

/* The new address space owns these user mappings, but is not yet the active
   page table. Callers switch to it before writing to the user virtual
   addresses; this closure writes one relocated pointer slot. */
struct reloc_ctx {
    struct mmu_root *mmu;
    uint64_t lo;                /* image span [lo, hi) */
    uint64_t hi;
};

static void elf_place_reloc(uint64_t target_va, uint64_t value, void *ctx)
{
    struct reloc_ctx *rc = (struct reloc_ctx *)ctx;
    /* The dynlink range check uses the union span [seg_lo, seg_hi),
       which includes unmapped gaps between segments: writing through
       a gap faults in kernel mode, and a gap VA resolving via a
       shared identity PTE would write kernel phys. Require the
       target inside this image's span and actually mapped there. */
    if (!rc || target_va < rc->lo || target_va + 8 > rc->hi ||
        target_va + 8 < target_va)
        return;
    if (vmm_virt_to_phys_in(rc->mmu, target_va) == 0 ||
        vmm_virt_to_phys_in(rc->mmu, target_va + 7) == 0)
        return;
    *(volatile uint64_t *)(uintptr_t)target_va = value;
}

/* Apply the final W^X per-page protections for one image. */
static int elf_image_readonly(struct elf_image *img, struct mmu_root *mmu)
{
    for (size_t idx = 0; idx < img->span_pages; idx++)
    {
        uint64_t va = img->span_lo + idx * PAGE_SIZE;
        if (vmm_virt_to_phys_in(mmu, va) == 0)
            continue;
        uint32_t flags = MMU_USER;
        if (img->cover[idx] & SEG_COVER_W)
            flags |= MMU_WRITE;
        if ((img->cover[idx] & SEG_COVER_W) || !(img->cover[idx] & SEG_COVER_X))
            flags |= MMU_NX;
        if (vmm_protect_page(mmu, va, flags) < 0)
        {
            printk("ELF(%s): protect failed 0x%lx\n", img->name, va);
            return -1;
        }
    }
    return 0;
}

static int setup_user_stack(uint64_t stack_base, uint64_t stack_pages,
                            int argc, char **argv, int envc, char **envp,
                            uint64_t entry, uint64_t *stack_top);

int elf_load(struct mmu_root *mmu, const uint8_t *data, size_t size,
              uint64_t *entry, uint64_t *stack_top, uint64_t *stack_base,
              int argc, char **argv, int envc, char **envp)
{
    struct elf_image imgs[ELF_MAX_IMAGES];
    memset(imgs, 0, sizeof(imgs));
    size_t nimg = 0;

    /* The new address space must be active to copy image bytes and to apply
       relocations into the freshly mapped pages. Record it as the current
       thread's mmu as well: if the timer preempts us mid-load, sched_yield
       restores CR3 from current->mmu on resume, and a stale value there
       would resume the copies on the wrong address space (page fault). */
    struct mmu_root *saved = vmm_current_root();
    struct thread *cur = sched_current();
    struct mmu_root *saved_thread_mmu = cur ? cur->mmu : 0;
    if (cur)
        cur->mmu = mmu;
    vmm_switch(mmu);

    memcpy(imgs[nimg].name, "main", 5);
    if (elf_map_image(mmu, data, size, &imgs[nimg], 1) < 0)
        goto fail;
    nimg++;

    if (elf_load_dependencies(mmu, imgs, &nimg) < 0)
        goto fail;

    /* Relocate everything (eager binding). The scope is the executable
       followed by its shared libraries, so symbols resolve the same way the
       host dynamic linker would. */
    struct elf_object scope[ELF_MAX_IMAGES];
    for (size_t o = 0; o < nimg; o++)
        scope[o] = imgs[o].dyn;
    for (size_t o = 0; o < nimg; o++)
    {
        int applied = 0;
        struct reloc_ctx rc = { mmu, imgs[o].span_lo,
                                imgs[o].span_lo +
                                    (uint64_t)imgs[o].span_pages * PAGE_SIZE };
        if (elf_apply_relocations(&imgs[o].dyn, scope, nimg,
                                  elf_place_reloc, &rc, &applied) < 0)
        {
            printk("DYN: relocation of '%s' failed\n", imgs[o].name);
            goto fail;
        }
    }

    elf_free_owned_buffers(imgs, nimg);

    for (size_t o = 0; o < nimg; o++)
    {
        if (elf_image_readonly(&imgs[o], mmu) < 0)
            goto fail;
        elf_free_image(&imgs[o]);
    }

    const struct elf64_ehdr *h = (const struct elf64_ehdr *)data;
    *entry = h->e_entry;

    uint64_t highest = 0;
    for (size_t o = 0; o < nimg; o++)
        if (imgs[o].highest > highest)
            highest = imgs[o].highest;

    uint64_t stack_top_ptr = 0;
    uint64_t stack_guard = (highest + 0x10000ULL + 0xFFFULL) & ~0xFFFULL;
    uint64_t stack_pages = 256;

    /* Guard page: the page below the mapped stack is left unmapped so a
       downward stack overflow faults instead of silently corrupting. */
    uint64_t stack = stack_guard + PAGE_SIZE;
    uint64_t stack_hi = stack + stack_pages * PAGE_SIZE;

    /* Demand-paged stack: only map the top INITIAL_STACK_PAGES pages up
       front; the rest grows on demand via page-fault handling
       (isr_handlers.c, int 14, user mode). */
    uint64_t mapped_lo = stack_hi - INITIAL_STACK_PAGES * PAGE_SIZE;
    if (mapped_lo < stack)
        mapped_lo = stack;

    for (uint64_t va = mapped_lo; va < stack_hi; va += PAGE_SIZE)
    {
        uint64_t phys = (uint64_t)pmm_alloc_frame();
        if (!phys)
        {
            printk("ELF: OOM stack\n");
            goto fail;
        }
        if (vmm_map_page_in(mmu, va, phys, MMU_USER | MMU_WRITE | MMU_NX) < 0)
        {
            pmm_free_frame((void *)phys);
            goto fail;
        }
    }

    if (setup_user_stack(stack, stack_pages, argc, argv, envc, envp,
                         *entry, &stack_top_ptr))
        goto fail;

    *stack_top = stack_top_ptr;
    *stack_base = stack;   /* lowest mappable user stack page */

    if (cur)
        cur->mmu = saved_thread_mmu;
    vmm_switch(saved);
    return 0;

fail:
    if (cur)
        cur->mmu = saved_thread_mmu;
    vmm_switch(saved);
    elf_free_owned_buffers(imgs, nimg);
    for (size_t o = 0; o < nimg; o++)
        elf_free_image(&imgs[o]);
    return -1;
}

/* Build an initial user stack: argc, argv[], NULL, envp[], NULL, then the
   auxiliary vector (AT_PAGESZ, AT_ENTRY, AT_NULL), with the
   argument and environment strings copied just above the auxv. */
static int setup_user_stack(uint64_t stack_base, uint64_t stack_pages,
                            int argc, char **argv, int envc, char **envp,
                            uint64_t entry, uint64_t *stack_top)
{
    uint64_t top = stack_base + stack_pages * PAGE_SIZE;
    uint64_t sp = top & ~0xFULL;

    if (argc < 0) argc = 0;
    if (argc > 32) argc = 32;
    if (envc < 0) envc = 0;
    if (envc > 32) envc = 32;

    /* Pre-check total size before writing any string: the copies go
       downward from the stack top, and the bounds check used to run
       only after they had already overwritten below the mapped
       stack window (kernel fault / segment clobber). */
    {
        uint64_t need = 8UL * ((uint64_t)argc + (uint64_t)envc + 3) + 48 + 16;
        for (int i = 0; i < argc; i++)
            need += strlen(argv[i] ? argv[i] : "") + 1;
        for (int i = 0; i < envc; i++)
            need += strlen(envp[i] ? envp[i] : "") + 1;
        if (need > top - stack_base)
            return -1;
    }
    uint64_t str_ptrs[32];
    for (int i = 0; i < argc; i++)
    {
        const char *s = argv[i] ? argv[i] : "";
        size_t l = strlen(s) + 1;
        sp -= l;
        memcpy((void *)(uintptr_t)sp, s, l);
        str_ptrs[i] = sp;
    }
    uint64_t env_ptrs[32];
    for (int i = 0; i < envc; i++)
    {
        const char *s = envp[i] ? envp[i] : "";
        size_t l = strlen(s) + 1;
        sp -= l;
        memcpy((void *)(uintptr_t)sp, s, l);
        env_ptrs[i] = sp;
    }
    sp &= ~0xFULL;                 /* lowest string address, 16-aligned */
    uint64_t str_lo = sp;

    /* Vector words: argc, argv[0..argc-1], argv NULL, envp[0..envc-1],
       envp NULL. The auxv block (3 pairs) sits between the vectors
       and the strings. */
    uint64_t vec_bytes = 8UL * ((uint64_t)argc + (uint64_t)envc + 3);
    uint64_t aux_bytes = 48;     /* 3 auxv pairs * 16 bytes */

    /* Vectors (high -> low): [envp NULL][envp...][argv NULL][argv...][argc].
       Reserve them just below the auxv and strings, and 16-byte align
       the entry RSP so that, at process entry, %rsp points at argc
       (16-aligned) with argv[0] at %rsp+8 (so `call main` in crt0
       yields RSP%16==8 inside main, per the SysV ABI). */
    uint64_t base = str_lo - vec_bytes - aux_bytes;
    base &= ~0xFULL;              /* entry RSP, 16-aligned, points at argc */

    if (base < stack_base)
        return -1;                /* args too big; would underflow the stack */

    uint64_t w = base + 8UL * (argc + envc + 2);   /* envp NULL slot */
    *(uint64_t *)(uintptr_t)w = 0;
    for (int i = envc - 1; i >= 0; i--)
    {
        w -= 8;
        *(uint64_t *)(uintptr_t)w = env_ptrs[i];
    }
    w -= 8;
    *(uint64_t *)(uintptr_t)w = 0;          /* argv NULL terminator */
    for (int i = argc - 1; i >= 0; i--)
    {
        w -= 8;
        *(uint64_t *)(uintptr_t)w = str_ptrs[i];
    }
    /* w == base + 8 == argv[0] slot */
    *(uint64_t *)(uintptr_t)base = (uint64_t)argc;

    /* Auxiliary vector, immediately above the vectors (envp NULL):
       (AT_PAGESZ, AT_ENTRY, AT_NULL). */
    uint64_t aux = base + vec_bytes;
    uint64_t *au = (uint64_t *)(uintptr_t)aux;
    au[0] = AT_PAGESZ;
    au[1] = PAGE_SIZE;
    au[2] = AT_ENTRY;
    au[3] = entry;
    au[4] = AT_NULL;
    au[5] = 0;
    *stack_top = base;

    return 0;
}

int exec_user_program(const uint8_t *elf, size_t size, const char *name)
{
    struct mmu_root *mmu = vmm_new_user_root();
    if (!mmu)
    {
        printk("EXEC: no address space for '%s'\n", name);
        return -1;
    }
    char *av[1];
    av[0] = (char *)name;
    uint64_t entry, stack_top, stack_base;
    if (elf_load(mmu, elf, size, &entry, &stack_top, &stack_base, 1, av, 0, 0) < 0)
    {
        printk("EXEC: failed to load ELF '%s'\n", name);
        vmm_free_root(mmu);
        return -1;
    }
    printk("EXEC: loaded '%s' entry=0x%lx stack=0x%lx\n",
            name, entry, stack_top);
    struct thread *t = sched_spawn_user_in(mmu, (void *)entry, (void *)stack_top,
                                           0x202, name, 0, 0, 0, 0, 0, 0,
                                           stack_base, stack_base + 256 * PAGE_SIZE, 1);
    if (!t)
    {
        vmm_free_root(mmu);
        return -1;
    }
    sched_mark_init(t);
    return 0;
}

int spawn_process_with_args(const uint8_t *elf, size_t size, const char *name,
                            int argc, char **argv)
{
    return spawn_process_with_env(elf, size, name, argc, argv, 0, 0);
}

int spawn_process_with_env(const uint8_t *elf, size_t size, const char *name,
                           int argc, char **argv, int envc, char **envp)
{
    struct mmu_root *mmu = vmm_new_user_root();
    if (!mmu)
        return -1;
    uint64_t entry, stack_top, stack_base;
    if (elf_load(mmu, elf, size, &entry, &stack_top, &stack_base, argc, argv, envc, envp) < 0)
    {
        printk("SPAWN: elf_load '%s' failed\n", name);
        vmm_free_root(mmu);
        return -1;
    }
    struct thread *t = sched_spawn_user_in(mmu, (void *)entry, (void *)stack_top, 0x202,
                                            name, 0, 0, 0, 0, 0, 0,
                                            stack_base, stack_base + 256 * PAGE_SIZE, 1);
    if (!t)
    {
        printk("SPAWN: sched_spawn_user_in '%s' failed\n", name);
        vmm_free_root(mmu);
    }
    return t ? (int)t->pid : -1;
}

int fork_process(uint64_t rip, uint64_t rsp, uint64_t rflags,
                 uint64_t rbx, uint64_t rbp, uint64_t r12,
                 uint64_t r13, uint64_t r14, uint64_t r15)
{
    struct thread *cur = sched_current();
    if (!cur)
        return -1;
    struct mmu_root *mmu = vmm_clone_root(cur->mmu);
    if (!mmu)
        return -1;
    struct thread *t = sched_spawn_user_in(mmu, (void *)(uintptr_t)rip,
                                            (void *)(uintptr_t)rsp, rflags, cur->name,
                                            rbx, rbp, r12, r13, r14, r15,
                                            cur->ustack_base, cur->ustack_top, 0);
    if (t)
    {
        /* Inherit signal dispositions (pending cleared) and IPC channels. */
        for (int i = 0; i < NSIG; i++)
            t->sig_actions[i] = cur->sig_actions[i];
        t->sig_mask = cur->sig_mask;
        t->sig_pending = 0;
        for (int i = 0; i < IPC_MAX; i++)
            t->ipc[i] = cur->ipc[i];
    }
    if (!t)
        vmm_free_root(mmu); /* cloned root would leak per failed fork */
    return t ? (int)t->pid : -1;
}
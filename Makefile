REPO_ROOT := $(realpath ..)
BUILD_DIR := $(REPO_ROOT)/build/kernel

# Tool locations are overridable via environment or command line, e.g.:
#   make CROSS_PREFIX=/opt/axiome/cross/bin
CROSS_PREFIX ?= $(HOME)/opt/cross/bin
CC      ?= $(CROSS_PREFIX)/x86_64-elf-gcc
CXX     ?= $(CROSS_PREFIX)/x86_64-elf-g++
AS      ?= $(CROSS_PREFIX)/x86_64-elf-as
LD      ?= $(CROSS_PREFIX)/x86_64-elf-ld
PYTHON  ?= python3

# Kconfig-style subsystem configuration. Edit kernel/.config (or run
# `make menuconfig`) instead of passing feature switches on the command line.
KDIR              := $(CURDIR)
KCONFIG           := $(KDIR)/Kconfig
KCONFIG_DEFCONFIG := $(KDIR)/configs/axiome_defconfig
KCONFIG_FILE     ?= $(KDIR)/.config
KCONFIG_SCRIPT    := $(REPO_ROOT)/tools/kconfig.py

# Load CONFIG_* values into make before deciding which sources to compile.
# The helper falls back to Kconfig defaults when .config is absent.
KCONFIG_CMD = $(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) \
	--config $(KCONFIG_FILE) --defconfig $(KCONFIG_DEFCONFIG)
CONFIG_GFX    := $(shell $(KCONFIG_CMD) --get CONFIG_GFX)
CONFIG_SERIAL := $(shell $(KCONFIG_CMD) --get CONFIG_SERIAL)

CONFIG_HEADER := $(BUILD_DIR)/generated/autoconf.h

CFLAGS  = -ffreestanding -nostdlib -nostartfiles
CFLAGS += -mno-red-zone -mcmodel=kernel -mno-mmx -mno-sse -mno-sse2
CFLAGS += -fno-PIC -fno-pie
CFLAGS += -O2 -g -pipe
CFLAGS += -Wall -Wextra -Wpedantic
CFLAGS += -I$(REPO_ROOT) -I$(REPO_ROOT)/kernel -I$(REPO_ROOT)/include \
           -I$(REPO_ROOT)/axdrivers/include \
           -I$(REPO_ROOT)/fs/axfs2/format -I$(REPO_ROOT)/fs/axfs2/storage \
           -I$(REPO_ROOT)/fs/axfs2/core
CFLAGS += -DSCHED_POLICY_CYCLE_REPORT
CFLAGS += -DGIT_COMMIT=\"$(shell git rev-parse --short HEAD)\"
CFLAGS += -DBUILD_TIME=\"$(shell date +%s)\"
CFLAGS += -DBUILD_TIME_UNIX=$(shell date +%s)ULL
CFLAGS += -DBUILD_TZ_OFFSET_SEC=$(shell python3 -c "import time; print(-time.timezone if not time.daylight else -time.altzone)")LL
CFLAGS += -include $(CONFIG_HEADER)

# C++ is used for the hardware abstraction layer. Exceptions/RTTI and the
# standard library are unavailable in the kernel; placement new into static
# storage means no .init_array support is required.
CXXFLAGS = $(CFLAGS) -fno-exceptions -fno-rtti -fno-threadsafe-statics
CXXFLAGS += -fno-use-cxa-atexit -fno-unwind-tables -fno-asynchronous-unwind-tables

LDFLAGS = -nostdlib -T $(REPO_ROOT)/linker.ld

C_SRCS := $(wildcard *.c) $(wildcard arch/x86_64/*.c)
# AXFS2 format core (volume, dir, file, extent tree) for the
# AXFS2 root filesystem mount.
AXFS2_CORE_SRCS := $(REPO_ROOT)/fs/axfs2/core/volume.c \
                    $(REPO_ROOT)/fs/axfs2/core/dir.c \
                    $(REPO_ROOT)/fs/axfs2/core/file.c \
                    $(REPO_ROOT)/fs/axfs2/core/extent_tree.c \
                    $(REPO_ROOT)/fs/axfs2/core/transaction.c
AXFS2_CORE_OBJS := $(patsubst $(REPO_ROOT)/%.c,$(BUILD_DIR)/%.o,$(AXFS2_CORE_SRCS))
C_SRCS += $(AXFS2_CORE_OBJS)
# axdrivers-core (registry, matching, lifecycle).
AXDRV_CORE_SRCS := $(wildcard ../axdrivers/kernel/core/*.c)
C_SRCS += $(AXDRV_CORE_SRCS)
# axdrivers resource manager (records, MMIO/IRQ/DMA acquire/release).
AXDRV_RESOURCE_SRCS := $(wildcard ../axdrivers/kernel/resource/*.c)
C_SRCS += $(AXDRV_RESOURCE_SRCS)
# Built-in storage drivers: their sources live under modules/ but they link
# into kernel.elf (not .kxt) and register via driver_init(). The define
# switches their packaging tail from MODULE_INIT to *_driver_init().
C_SRCS += modules/sata.c modules/nvme.c modules/virtio_net.c
C_SRCS += modules/rtl8168.c modules/rtl8168_hw.c
# DRM/KMS/GEM graphics subsystem (wraps GOP). Omitted with CONFIG_GFX=n
# together with framebuffer.c/splash.c/virtio_gpu.c and gfx/*.cpp;
# stubs/gfx_stubs.c keeps the remaining C API calls linkable as no-ops.
ifeq ($(CONFIG_GFX),y)
C_SRCS += drm/drm.c drm/kms.c drm/gem.c drm/gop_drm.c drm/axw_dev.c
else
C_SRCS := $(filter-out framebuffer.c splash.c virtio_gpu.c,$(C_SRCS))
C_SRCS += stubs/gfx_stubs.c
endif
# Bugcheck subsystem: terminal failure handling (serial-first, no alloc/locks).
C_SRCS += bugcheck/bugcheck.c bugcheck/capture.c bugcheck/bc_format.c \
          bugcheck/diagnostics.c bugcheck/serial.c \
          bugcheck/selftest.c bugcheck/symbols.c \
          bugcheck/stackwalk.c bugcheck/warn.c bugcheck/dump.c
ifeq ($(CONFIG_GFX),y)
C_SRCS += bugcheck/framebuffer.c bugcheck/renderer.c
endif
$(BUILD_DIR)/drm/drm.o $(BUILD_DIR)/drm/kms.o $(BUILD_DIR)/drm/gem.o $(BUILD_DIR)/drm/gop_drm.o $(BUILD_DIR)/drm/axw_dev.o: CFLAGS += -Idrm
$(BUILD_DIR)/modules/sata.o $(BUILD_DIR)/modules/nvme.o $(BUILD_DIR)/modules/virtio_net.o: CFLAGS += -DAXIOME_BUILTIN_DRIVER
$(BUILD_DIR)/modules/rtl8168.o $(BUILD_DIR)/modules/rtl8168_hw.o: CFLAGS += -DAXIOME_BUILTIN_DRIVER
CXX_SRCS := $(wildcard hal/*.cpp) $(wildcard arch/x86_64/hal/*.cpp)
ifneq ($(CONFIG_SERIAL),y)
CXX_SRCS := $(filter-out arch/x86_64/hal/x86_serial.cpp,$(CXX_SRCS))
endif
ifeq ($(CONFIG_GFX),y)
CXX_SRCS += $(wildcard gfx/*.cpp)
endif
ASM_SRCS := $(wildcard arch/x86_64/*.S)
C_OBJS := $(patsubst %.c, $(BUILD_DIR)/%.o, $(C_SRCS))
CXX_OBJS := $(patsubst %.cpp, $(BUILD_DIR)/%.o, $(CXX_SRCS))
ASM_OBJS := $(patsubst %.S, $(BUILD_DIR)/%.o, $(ASM_SRCS))

.PHONY: all clean modules menuconfig defconfig olddefconfig FORCE

all: $(BUILD_DIR)/kernel.elf modules

FORCE:

# Create .config on demand from Kconfig defaults/defconfig; regenerate the
# generated autoconf header only when its contents actually change (the
# stamp's mtime drives the rebuild of every object).
$(KCONFIG_FILE): $(KCONFIG_DEFCONFIG)
	@mkdir -p $(@D)
	$(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) --config $@ \
		--defconfig $(KCONFIG_DEFCONFIG) defconfig

$(CONFIG_HEADER): $(KCONFIG_FILE) $(KCONFIG) $(KCONFIG_DEFCONFIG) FORCE
	@mkdir -p $(@D)
	@$(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) --config $(KCONFIG_FILE) \
		--defconfig $(KCONFIG_DEFCONFIG) --sync-header $@

menuconfig:
	$(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) --config $(KCONFIG_FILE) \
		--defconfig $(KCONFIG_DEFCONFIG) menuconfig

defconfig:
	$(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) --config $(KCONFIG_FILE) \
		--defconfig $(KCONFIG_DEFCONFIG) defconfig

olddefconfig:
	$(PYTHON) $(KCONFIG_SCRIPT) --kconfig $(KCONFIG) --config $(KCONFIG_FILE) \
		--defconfig $(KCONFIG_DEFCONFIG) olddefconfig

# Build loadable .kxt modules (e1000, hello, ...) into the source tree so the
# disk image builder (mkfs_axiomefs) can embed them under /System/Extensions.
modules:
	$(MAKE) -C modules

# Two-pass link for the bugcheck symbol table: link once, generate
# kallsyms.c from pass-1 text symbols (tools/mkallsyms.py, .kallsyms sits
# after .text/.rodata so pass-1 addresses stay valid), then link final.
$(BUILD_DIR)/kernel.elf: $(ASM_OBJS) $(C_OBJS) $(CXX_OBJS) $(BUILD_DIR)/kallsyms.o
	@mkdir -p $(@D)
	$(LD) $(LDFLAGS) -o $@ $^ -z max-page-size=0x1000

$(BUILD_DIR)/kernel-pass1.elf: $(ASM_OBJS) $(C_OBJS) $(CXX_OBJS)
	@mkdir -p $(@D)
	$(LD) $(LDFLAGS) -o $@ $^ -z max-page-size=0x1000

$(BUILD_DIR)/kallsyms.c: $(BUILD_DIR)/kernel-pass1.elf $(REPO_ROOT)/tools/mkallsyms.py
	@mkdir -p $(@D)
	python3 $(REPO_ROOT)/tools/mkallsyms.py $< > $@

$(BUILD_DIR)/kallsyms.o: $(BUILD_DIR)/kallsyms.c $(CONFIG_HEADER)
	$(CC) $(CFLAGS) -c -o $@ $<

$(BUILD_DIR)/%.o: %.c $(CONFIG_HEADER)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -MMD -MP -MF $(@:.o=.d) -c -o $@ $<

$(BUILD_DIR)/%.o: %.cpp $(CONFIG_HEADER)
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -MMD -MP -MF $(@:.o=.d) -c -o $@ $<

$(BUILD_DIR)/%.o: %.S $(CONFIG_HEADER)
	@mkdir -p $(@D)
	$(AS) -c -o $@ $<

clean:
	rm -rf $(BUILD_DIR)
	$(MAKE) -C modules clean

# Auto-generated header dependencies (see -MMD -MP on the compile rules
# above): a header edit rebuilds every object that includes it, so struct
# layout changes can never again leave stale .o files behind.
-include $(C_OBJS:.o=.d) $(CXX_OBJS:.o=.d)

# AXFS2 core objects (absolute source paths).
$(AXFS2_CORE_OBJS): $(BUILD_DIR)/%.o: $(REPO_ROOT)/%.c $(CONFIG_HEADER)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -MF $(@:.o=.d) -c -o $@ $<

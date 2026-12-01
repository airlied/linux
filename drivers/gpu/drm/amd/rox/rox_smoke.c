// SPDX-License-Identifier: GPL-2.0
//
// rox userspace smoke test: create a GEM object, fill it with a pattern
// via the SDMA (interrupt-synchronized), mmap it and verify the readback.
//
// Build:  cc -O2 -o /tmp/rox_smoke rox_smoke.c
// Run:    /tmp/rox_smoke            (expects rox bound to /dev/dri/card0)

#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

/* Minimal copies of the rox uapi (include/uapi/drm/rox_drm.h). */
#define DRM_IOCTL_BASE 0x64
#define DRM_COMMAND_BASE 0x40

struct rox_gem_create {
	uint64_t size;
	uint32_t handle;
	uint32_t pad;
};

struct rox_gem_info {
	uint32_t handle;
	uint32_t pad;
	uint64_t size;
	uint64_t offset;
};

struct rox_fill {
	uint32_t handle;
	uint32_t pad;
	uint64_t value;
};

#define ROX_GEM_CREATE	0x00
#define ROX_GEM_INFO	0x01
#define ROX_FILL	0x02

#define ROX_IOCTL_GEM_CREATE	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + ROX_GEM_CREATE, struct rox_gem_create)
#define ROX_IOCTL_GEM_INFO	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + ROX_GEM_INFO, struct rox_gem_info)
#define ROX_IOCTL_FILL		_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + ROX_FILL, struct rox_fill)

#define PATTERN 0xCAFEBABEULL
#define BUF_SIZE (16 * 1024)

static int die(const char *what)
{
	perror(what);
	return 1;
}

int main(void)
{
	int fd = open("/dev/dri/card0", O_RDWR | O_CLOEXEC);
	if (fd < 0)
		return die("open /dev/dri/card0");

	struct rox_gem_create gc = { .size = BUF_SIZE };
	if (ioctl(fd, ROX_IOCTL_GEM_CREATE, &gc))
		return die("GEM_CREATE");
	printf("created %d-byte object, handle %u\n", BUF_SIZE, gc.handle);

	struct rox_fill fill = { .handle = gc.handle, .value = PATTERN };
	if (ioctl(fd, ROX_IOCTL_FILL, &fill))
		return die("FILL");
	printf("SDMA fill with %#llx complete (fence signalled)\n",
	       (unsigned long long)PATTERN);

	struct rox_gem_info gi = { .handle = gc.handle };
	if (ioctl(fd, ROX_IOCTL_GEM_INFO, &gi))
		return die("GEM_INFO");

	void *map = mmap(NULL, BUF_SIZE, PROT_READ, MAP_SHARED, fd, gi.offset);
	if (map == MAP_FAILED)
		return die("mmap");

	uint32_t *buf = map;
	int bad = 0;
	for (unsigned i = 0; i < BUF_SIZE / 4; i++) {
		if (buf[i] != (uint32_t)PATTERN) {
			if (bad < 4)
				printf("MISMATCH at +%#x: %#x != %#x\n",
				       i * 4, buf[i], (uint32_t)PATTERN);
			bad++;
		}
	}

	if (bad) {
		printf("FAIL: %d of %d dwords wrong\n", bad, BUF_SIZE / 4);
		return 1;
	}
	printf("PASS: all %d dwords read back %#x\n", BUF_SIZE / 4,
	       (uint32_t)PATTERN);
	return 0;
}

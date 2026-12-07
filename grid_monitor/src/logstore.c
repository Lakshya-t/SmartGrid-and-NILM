/*
 * logstore.c - Thread-safe persistent configuration and circular fault log
 *              stored in STM32F446RE internal flash via Zephyr NVS.
 *
 * Flash Layout (defined in boards/nucleo_f446re.overlay):
 *   - `code_partition`    : 0x00000000 .. 0x0003FFFF (256 KB firmware code)
 *   - `storage_partition` : 0x00040000 .. 0x0007FFFF (256 KB = 2 × 128 KB)
 *
 * Data Integrity & Wear Management:
 *   - `app_cfg` is stored under ID_CFG (1) with CFG_MAGIC ('GRID'),
 *     CFG_VERSION (2), and IEEE CRC-32 validation before acceptance.
 *   - Up to FAULT_MAX (32) fault records rotate across IDs 16..47 indexed by
 *     monotonic counter ID_COUNT (2), allowing newest-first inspection.
 *   - All NVS operations are serialized by mutex `ls_lock` so Priority-5
 *     telemetry and UART shell commands cannot collide on flash writes.
 *
 * Error Handling:
 *   If `nvs_mount()` fails (e.g., blank chip or corrupted flash header),
 *   logstore_init() automatically formats `storage_partition` and retries.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/sys/crc.h>
#include <zephyr/logging/log.h>
#include <stddef.h>
#include <string.h>
#include "logstore.h"

LOG_MODULE_REGISTER(logstore, LOG_LEVEL_INF);

/* NVS entry IDs within `storage_partition`. */
#define ID_CFG     1   /* Persistent struct app_cfg                        */
#define ID_COUNT   2   /* Total fault events ever written                  */
#define ID_FAULT0  16  /* Base ID for circular 32-slot fault event ring    */
#define FAULT_MAX  32  /* Ring capacity (oldest slot overwritten on wrap)  */

/* NVS filesystem descriptor, readiness flag, and access serialization mutex. */
static struct nvs_fs fs;
static bool ready;
K_MUTEX_DEFINE(ls_lock);

/*
 * logstore_init - Bind Zephyr NVS to `storage_partition` and mount it.
 *                 Automatically formats the two 128 KB sectors if uninitialized.
 */
int logstore_init(void)
{
	struct flash_pages_info info;

	/* Resolve internal STM32 flash device backing `storage_partition`. */
	fs.flash_device = FIXED_PARTITION_DEVICE(storage_partition);
	if (!device_is_ready(fs.flash_device)) {
		LOG_ERR("flash not ready");
		return -ENODEV;
	}

	/* Query flash sector geometry at storage partition start (0x40000). */
	fs.offset = FIXED_PARTITION_OFFSET(storage_partition);
	int rc = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);

	if (rc) {
		LOG_ERR("page info %d", rc);
		return rc;
	}

	/* STM32F446 upper sectors are 128 KB each; 256 KB gives 2 NVS sectors
	 * (minimum required by Zephyr NVS for garbage collection). */
	fs.sector_size = info.size;
	fs.sector_count = FIXED_PARTITION_SIZE(storage_partition) / info.size;

	/* Attempt mount; format partition automatically on first boot or error. */
	rc = nvs_mount(&fs);
	if (rc) {
		LOG_WRN("nvs_mount failed (%d), formatting", rc);
		(void)nvs_clear(&fs);
		rc = nvs_mount(&fs);
	}
	if (rc) {
		LOG_ERR("nvs_mount failed (%d)", rc);
		return rc;
	}

	/* Mark subsystem ready for subsequent load/save/fault_log calls. */
	ready = true;
	LOG_INF("flash log ready (%u sectors of %u bytes)", (unsigned)fs.sector_count,
		(unsigned)fs.sector_size);
	return 0;
}

/*
 * logstore_load_cfg - Read saved configuration from NVS into `*c`.
 *                     Returns true only if size, magic, version, and CRC match.
 */
bool logstore_load_cfg(struct app_cfg *c)
{
	struct app_cfg t;

	/* Bail early if flash partition failed to mount during boot. */
	if (!ready) {
		return false;
	}

	/* Read saved configuration blob atomically under mutex protection. */
	k_mutex_lock(&ls_lock, K_FOREVER);
	ssize_t n = nvs_read(&fs, ID_CFG, &t, sizeof(t));

	k_mutex_unlock(&ls_lock);

	/* Reject record unless exact length, magic, schema version, and CRC match.
	 * On rejection, caller keeps compiled-in cfg_defaults(). */
	if (n != (ssize_t)sizeof(t) || t.magic != CFG_MAGIC || t.version != CFG_VERSION ||
	    t.crc != crc32_ieee((const uint8_t *)&t, offsetof(struct app_cfg, crc))) {
		return false;
	}
	*c = t;
	return true;
}

/*
 * logstore_save_cfg - Stamp magic, version, and IEEE CRC-32 onto a local copy
 *                     of `*c` and write it persistently to NVS flash.
 */
int logstore_save_cfg(const struct app_cfg *c)
{
	/* Copy caller struct locally before stamping magic/version/CRC-32. */
	struct app_cfg t = *c;

	/* Refuse write if NVS failed initialization at startup. */
	if (!ready) {
		return -ENODEV;
	}

	/* Stamp header metadata and compute IEEE CRC-32 up to `crc` field. */
	t.magic = CFG_MAGIC;
	t.version = CFG_VERSION;
	t.crc = crc32_ieee((const uint8_t *)&t, offsetof(struct app_cfg, crc));

	/* Write updated config into NVS (Zephyr NVS deduplicates identical data). */
	k_mutex_lock(&ls_lock, K_FOREVER);
	ssize_t n = nvs_write(&fs, ID_CFG, &t, sizeof(t));

	k_mutex_unlock(&ls_lock);
	return (n < 0) ? (int)n : 0;
}

/*
 * logstore_fault_count - Return total number of trip events ever logged since
 *                        last `grid fault_log clear`. Returns 0 if uninitialized.
 */
uint32_t logstore_fault_count(void)
{
	uint32_t cnt = 0;

	/* Return zero cleanly when NVS is unavailable. */
	if (!ready) {
		return 0;
	}

	/* Return 0 if ID_COUNT has never been written (e.g., fresh format). */
	k_mutex_lock(&ls_lock, K_FOREVER);
	if (nvs_read(&fs, ID_COUNT, &cnt, sizeof(cnt)) != (ssize_t)sizeof(cnt)) {
		cnt = 0;
	}
	k_mutex_unlock(&ls_lock);
	return cnt;
}

/*
 * logstore_append_fault - Stamp monotonic sequence number into `ev->seq`, store
 *                         the record in ring slot `cnt % FAULT_MAX`, and
 *                         persist the incremented total fault counter.
 */
int logstore_append_fault(struct fault_event *ev)
{
	/* Refuse write if NVS failed initialization at startup. */
	if (!ready) {
		return -ENODEV;
	}

	/* Read monotonic fault counter to determine next circular slot index. */
	uint32_t cnt = logstore_fault_count();

	/* Assign sequence number and write record into slot (cnt % 32). */
	ev->seq = cnt;
	k_mutex_lock(&ls_lock, K_FOREVER);
	ssize_t n = nvs_write(&fs, ID_FAULT0 + (cnt % FAULT_MAX), ev, sizeof(*ev));

	/* Persist incremented counter only after event record succeeds. */
	if (n >= 0) {
		cnt++;
		n = nvs_write(&fs, ID_COUNT, &cnt, sizeof(cnt));
	}
	k_mutex_unlock(&ls_lock);
	return (n < 0) ? (int)n : 0;
}

/*
 * logstore_read_fault - Fetch stored fault record `k` (newest first: k=0 is
 *                       most recent, k < FAULT_MAX) into `*ev`.
 */
int logstore_read_fault(uint32_t k, struct fault_event *ev)
{
	uint32_t cnt = logstore_fault_count();

	/* k = 0 returns the newest fault (cnt - 1); clamp at FAULT_MAX depth
	 * because older entries beyond 32 have been overwritten in the ring. */
	if (k >= cnt || k >= FAULT_MAX) {
		return -ENOENT;
	}
	uint32_t seq = cnt - 1u - k;

	/* Fetch matching fault record from circular ring slot. */
	k_mutex_lock(&ls_lock, K_FOREVER);
	ssize_t n = nvs_read(&fs, ID_FAULT0 + (seq % FAULT_MAX), ev, sizeof(*ev));

	k_mutex_unlock(&ls_lock);
	return (n == (ssize_t)sizeof(*ev)) ? 0 : -EIO;
}

/*
 * logstore_clear_faults - Erase all 32 circular fault log slots from NVS and
 *                         reset the monotonic event counter back to zero.
 */
int logstore_clear_faults(void)
{
	uint32_t zero = 0;

	/* Refuse clear if NVS failed initialization at startup. */
	if (!ready) {
		return -ENODEV;
	}

	/* Delete all 32 ring slots and reset monotonic fault count to 0. */
	k_mutex_lock(&ls_lock, K_FOREVER);
	for (int i = 0; i < FAULT_MAX; i++) {
		(void)nvs_delete(&fs, ID_FAULT0 + i);
	}
	ssize_t n = nvs_write(&fs, ID_COUNT, &zero, sizeof(zero));

	k_mutex_unlock(&ls_lock);
	return (n < 0) ? (int)n : 0;
}

/*
 * logstore.h - Persistent configuration and fault history storage via Zephyr NVS.
 *
 * Flash Partitioning (defined in boards/nucleo_f446re.overlay):
 *   - `code_partition`    : 0x00000000 .. 0x0003FFFF (256 KB firmware image)
 *   - `storage_partition` : 0x00040000 .. 0x0007FFFF (256 KB = 2 × 128 KB sectors)
 *
 * NVS Record Layout:
 *   - ID 1      : struct app_cfg (validated by CFG_MAGIC, CFG_VERSION, CRC-32)
 *   - ID 2      : Total fault counter (monotonic uint32_t)
 *   - ID 16..47 : Circular ring buffer holding the 32 newest struct fault_events
 */
#ifndef LOGSTORE_H_
#define LOGSTORE_H_

#include <stdbool.h>
#include "app.h"

/* Mount NVS filesystem on storage_partition (auto-formatting if blank/corrupt). */
int      logstore_init(void);

/* Load CRC-validated configuration into *c; returns false if absent or invalid. */
bool     logstore_load_cfg(struct app_cfg *c);

/* Stamp magic/version/CRC-32 and commit configuration *c to flash. */
int      logstore_save_cfg(const struct app_cfg *c);

/* Append fault event to the 32-entry circular NVS ring and increment counter. */
int      logstore_append_fault(struct fault_event *ev);

/* Return total number of fault events ever recorded since last clear. */
uint32_t logstore_fault_count(void);

/* Read fault entry k (k = 0 is newest, k < 32). Returns 0 on success. */
int      logstore_read_fault(uint32_t k, struct fault_event *ev);

/* Delete all stored fault records and reset fault counter to zero. */
int      logstore_clear_faults(void);

#endif /* LOGSTORE_H_ */

// SPDX-License-Identifier: BSD-2-Clause-Patent
// PERIDOT_F394_MPSS_BRINGUP: Qualcomm SM8635 (Peridot) MPSS Modem Bring-up,
// Read-Only-Protected RMTFS (QMI svc 14), GLINK/QRTR, and QMI DMS/UIM/NAS Probe.
#ifndef PERIDOT_MPSS_H
#define PERIDOT_MPSS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void peridot_mpss_probe(void);
uint32_t peridot_mpss_status_text(char *buf, uint32_t cap);
const char *peridot_mpss_get_log(uint32_t *outLen);
int peridot_mpss_trigger_online(void);
int peridot_mpss_step(int step);

#ifdef __cplusplus
}
#endif

#endif /* PERIDOT_MPSS_H */

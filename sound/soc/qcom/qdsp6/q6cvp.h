/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);
int q6cvp_set_tx_mute(struct q6voice_session *cvp, bool mute);
int q6cvp_set_rx_volume_step(struct q6voice_session *cvp, u32 step);

#endif /*_Q6_CVP_H */

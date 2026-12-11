/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE		= 0,
	Q6VOICE_PATH_VOIP		= 1,
	Q6VOICE_PATH_VOLTE		= 2,
	Q6VOICE_PATH_VOICE2		= 3,
	Q6VOICE_PATH_QCHAT		= 4,
	Q6VOICE_PATH_VOWLAN		= 5,
	Q6VOICE_PATH_VOICEMMODE1	= 6,
	Q6VOICE_PATH_VOICEMMODE2	= 7,
	Q6VOICE_PATH_COUNT
};

struct q6voice;

struct q6voice *q6voice_create(struct device *dev);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);

bool q6voice_get_tx_mute(struct q6voice *v);
int q6voice_set_tx_mute(struct q6voice *v, bool mute);

enum q6voice_tx_topology {
	Q6VOICE_TX_TOPOLOGY_SM_ECNS,
	Q6VOICE_TX_TOPOLOGY_NONE,
	Q6VOICE_TX_TOPOLOGY_COUNT
};

unsigned int q6voice_get_tx_topology(struct q6voice *v);
int q6voice_set_tx_topology(struct q6voice *v, unsigned int topology);

#define Q6VOICE_RX_VOLUME_STEP_MAX	100

int q6voice_get_rx_volume_step(struct q6voice *v);
int q6voice_set_rx_volume_step(struct q6voice *v, unsigned int step);

#endif /*_Q6_VOICE_H */

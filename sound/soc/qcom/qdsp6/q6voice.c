// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	/* The call runs in the DSP, on the ports the vocproc was made for */
	bool running;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
	/* Microphone of the calls muted, for the running and the next ones */
	bool tx_mute;
	/*
	 * Step of the receive volume of the calls, for the running and the
	 * next ones. Negative until it is set: the DSP keeps its default.
	 */
	int rx_volume_step;
	/* Topology of the transmit path of the vocprocs created from now on */
	enum q6voice_tx_topology tx_topology;
};

static const u32 q6voice_tx_topology_ids[Q6VOICE_TX_TOPOLOGY_COUNT] = {
	[Q6VOICE_TX_TOPOLOGY_SM_ECNS]	= VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS,
	[Q6VOICE_TX_TOPOLOGY_NONE]	= VSS_IVOCPROC_TOPOLOGY_ID_NONE,
};

static bool q6voice_path_routed(struct q6voice_path *p)
{
	return p->tx_port && p->rx_port;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp;
	int ret, step;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		cvp = q6cvp_session_create(p->type,
					   q6afe_get_port_id(p->tx_port),
					   q6afe_get_port_id(p->rx_port),
					   q6voice_tx_topology_ids[READ_ONCE(p->v->tx_topology)]);
		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	if (READ_ONCE(p->v->tx_mute) && q6cvp_set_tx_mute(cvp, true))
		dev_warn(dev, "failed to mute the microphone\n");

	/* A new vocproc starts at the default volume of the DSP */
	step = READ_ONCE(p->v->rx_volume_step);
	if (step >= 0 && q6cvp_set_rx_volume_step(cvp, step))
		dev_warn(dev, "failed to set the receive volume\n");

	p->runtime->running = true;

	return ret;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	/* Not routed to a device yet: the call starts when it is */
	if (!q6voice_path_routed(p))
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);

	p->runtime->running = false;
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->running)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->running)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->rx_volume_step = -1;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

/*
 * A vocproc is made for one pair of device ports. To move a running call to
 * another port (from the earpiece to a loudspeaker behind another interface,
 * say), or to take it off a port that is about to stop, the call is stopped
 * in the DSP, and started again with a new vocproc once it has both of its
 * ports. The voice stream and the session with the modem are kept.
 */
void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];
	struct q6voice_path_runtime *runtime;
	int *port = capture ? &p->tx_port : &p->rx_port;

	mutex_lock(&p->lock);
	if (*port == index)
		goto out;

	*port = index;

	runtime = p->runtime;
	if (!runtime || runtime->started != 3)
		goto out;

	dev_dbg(v->dev, "path %d: %s port %d\n", path, capture ? "tx" : "rx",
		index);

	if (runtime->running)
		q6voice_path_stop(p);

	if (runtime->sessions[Q6VOICE_SERVICE_CVP]) {
		q6voice_session_release(runtime->sessions[Q6VOICE_SERVICE_CVP]);
		runtime->sessions[Q6VOICE_SERVICE_CVP] = NULL;
	}

	if (q6voice_path_routed(p) && q6voice_path_start(p))
		dev_err(v->dev, "failed to start path %d on its new ports\n",
			path);

out:
	mutex_unlock(&p->lock);
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

bool q6voice_get_tx_mute(struct q6voice *v)
{
	return READ_ONCE(v->tx_mute);
}
EXPORT_SYMBOL_GPL(q6voice_get_tx_mute);

int q6voice_set_tx_mute(struct q6voice *v, bool mute)
{
	enum q6voice_path_type path;
	int ret = 0;

	WRITE_ONCE(v->tx_mute, mute);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->running) {
			int err = q6cvp_set_tx_mute(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
						    mute);
			if (err)
				ret = err;
		}
		mutex_unlock(&p->lock);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_tx_mute);

unsigned int q6voice_get_tx_topology(struct q6voice *v)
{
	return READ_ONCE(v->tx_topology);
}
EXPORT_SYMBOL_GPL(q6voice_get_tx_topology);

int q6voice_set_tx_topology(struct q6voice *v, unsigned int topology)
{
	if (topology >= Q6VOICE_TX_TOPOLOGY_COUNT)
		return -EINVAL;

	WRITE_ONCE(v->tx_topology, topology);
	return 0;
}
EXPORT_SYMBOL_GPL(q6voice_set_tx_topology);

int q6voice_get_rx_volume_step(struct q6voice *v)
{
	return READ_ONCE(v->rx_volume_step);
}
EXPORT_SYMBOL_GPL(q6voice_get_rx_volume_step);

int q6voice_set_rx_volume_step(struct q6voice *v, unsigned int step)
{
	enum q6voice_path_type path;
	int ret = 0;

	if (step > Q6VOICE_RX_VOLUME_STEP_MAX)
		return -EINVAL;

	WRITE_ONCE(v->rx_volume_step, step);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		struct q6voice_session *cvp;
		int err;

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->running) {
			cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
			err = q6cvp_set_rx_volume_step(cvp, step);
			if (err)
				ret = err;
		}
		mutex_unlock(&p->lock);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_rx_volume_step);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");

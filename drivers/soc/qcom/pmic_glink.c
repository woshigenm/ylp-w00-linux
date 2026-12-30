// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Linaro Ltd
 */
#include <linux/auxiliary_bus.h>
#include <linux/completion.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rpmsg.h>
#include <linux/rpmsg/qcom_glink.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>

#define PMIC_GLINK_SEND_TIMEOUT (5 * HZ)

enum {
	PMIC_GLINK_CLIENT_BATT = 0,
	PMIC_GLINK_CLIENT_ALTMODE,
	PMIC_GLINK_CLIENT_UCSI,
};

struct pmic_glink_data {
	unsigned long	client_mask;
	const char	*charger_pdr_service_name;
	const char	*charger_pdr_service_path;
};

struct pmic_glink {
	struct device *dev;
	struct pdr_handle *pdr;

	struct rpmsg_endpoint *ept;

	const struct pmic_glink_data *data;

	struct auxiliary_device altmode_aux;
	struct auxiliary_device ps_aux;
	struct auxiliary_device ucsi_aux;

	/* serializing client_state and pdr_state updates */
	struct mutex state_lock;
	unsigned int client_state;
	u32 session;
	unsigned int pdr_state;
	bool pdr_available;
	bool ylp_w00;

	/* in-flight sends keep ept alive while state_lock is not held */
	unsigned int send_inflight;
	struct completion send_idle;

	/* serializing clients list updates */
	spinlock_t client_lock;
	struct list_head clients;
};

static struct pmic_glink *__pmic_glink;
static DEFINE_MUTEX(__pmic_glink_lock);

struct pmic_glink_client {
	struct list_head node;

	struct pmic_glink *pg;
	unsigned int id;

	void (*cb)(const void *data, size_t len, void *priv);
	void (*pdr_notify)(void *priv, int state);
	void *priv;
	bool registered;
};

static void _devm_pmic_glink_release_client(struct device *dev, void *res)
{
	pmic_glink_client_unregister(res);
}

struct pmic_glink_client *devm_pmic_glink_client_alloc(struct device *dev,
						       unsigned int id,
						       void (*cb)(const void *, size_t, void *),
						       void (*pdr)(void *, int),
						       void *priv)
{
	struct pmic_glink_client *client;
	struct pmic_glink *pg = dev_get_drvdata(dev->parent);

	client = devres_alloc(_devm_pmic_glink_release_client, sizeof(*client), GFP_KERNEL);
	if (!client)
		return ERR_PTR(-ENOMEM);

	client->pg = pg;
	client->id = id;
	client->cb = cb;
	client->pdr_notify = pdr;
	client->priv = priv;
	INIT_LIST_HEAD(&client->node);

	devres_add(dev, client);

	return client;
}
EXPORT_SYMBOL_GPL(devm_pmic_glink_client_alloc);

void pmic_glink_client_register(struct pmic_glink_client *client)
{
	struct pmic_glink *pg = client->pg;
	unsigned long flags;

	guard(mutex)(&pg->state_lock);
	spin_lock_irqsave(&pg->client_lock, flags);
	if (client->registered) {
		spin_unlock_irqrestore(&pg->client_lock, flags);
		return;
	}

	list_add(&client->node, &pg->clients);
	client->registered = true;
	client->pdr_notify(client->priv, pg->client_state);

	spin_unlock_irqrestore(&pg->client_lock, flags);
}
EXPORT_SYMBOL_GPL(pmic_glink_client_register);

void pmic_glink_client_unregister(struct pmic_glink_client *client)
{
	struct pmic_glink *pg;
	unsigned long flags;

	if (!client || !client->pg)
		return;
	pg = client->pg;

	spin_lock_irqsave(&pg->client_lock, flags);
	if (client->registered) {
		list_del_init(&client->node);
		client->registered = false;
	}
	spin_unlock_irqrestore(&pg->client_lock, flags);
}
EXPORT_SYMBOL_GPL(pmic_glink_client_unregister);

static int pmic_glink_get_ept(struct pmic_glink *pg, u32 session,
			      bool check_session, struct rpmsg_endpoint **ept)
{
	guard(mutex)(&pg->state_lock);
	if (check_session) {
		if (!pg->ept ||
		    pg->client_state != SERVREG_SERVICE_STATE_UP ||
		    pg->session != session)
			return -ENOTCONN;
	} else if (!pg->ept) {
		return -ECONNRESET;
	}

	*ept = pg->ept;
	if (pg->send_inflight == 0)
		reinit_completion(&pg->send_idle);
	pg->send_inflight++;
	return 0;
}

static void pmic_glink_put_ept(struct pmic_glink *pg)
{
	mutex_lock(&pg->state_lock);
	if (--pg->send_inflight == 0)
		complete_all(&pg->send_idle);
	mutex_unlock(&pg->state_lock);
}

int pmic_glink_send(struct pmic_glink_client *client, void *data, size_t len)
{
	struct pmic_glink *pg = client->pg;
	struct rpmsg_endpoint *ept;
	bool timeout_reached = false;
	unsigned long start;
	int ret;

	ret = pmic_glink_get_ept(pg, 0, false, &ept);
	if (ret)
		return ret;

	start = jiffies;
	for (;;) {
		ret = rpmsg_send(ept, data, len);
		if (ret != -EAGAIN)
			break;

		if (timeout_reached) {
			ret = -ETIMEDOUT;
			break;
		}

		usleep_range(1000, 5000);
		timeout_reached = time_after(jiffies, start + PMIC_GLINK_SEND_TIMEOUT);
	}

	pmic_glink_put_ept(pg);
	return ret;
}
EXPORT_SYMBOL_GPL(pmic_glink_send);

/* Recheck this session under state_lock before sending deferred work. */
u32 pmic_glink_session(struct pmic_glink_client *client)
{
	return READ_ONCE(client->pg->session);
}
EXPORT_SYMBOL_GPL(pmic_glink_session);

int pmic_glink_send_session(struct pmic_glink_client *client, u32 session,
			    const void *data, size_t len)
{
	struct pmic_glink *pg = client->pg;
	struct rpmsg_endpoint *ept;
	int ret;

	ret = pmic_glink_get_ept(pg, session, true, &ept);
	if (ret)
		return ret;

	ret = qcom_glink_send_once(ept, data, len);
	pmic_glink_put_ept(pg);
	return ret;
}
EXPORT_SYMBOL_GPL(pmic_glink_send_session);

static int pmic_glink_rpmsg_callback(struct rpmsg_device *rpdev, void *data,
				     int len, void *priv, u32 addr)
{
	struct pmic_glink_client *client;
	struct pmic_glink_hdr *hdr;
	struct pmic_glink *pg = dev_get_drvdata(&rpdev->dev);
	unsigned long flags;

	if (len < sizeof(*hdr)) {
		dev_warn(pg->dev, "ignoring truncated message\n");
		return 0;
	}

	hdr = data;

	spin_lock_irqsave(&pg->client_lock, flags);
	if (pg->ylp_w00 &&
	    (pg->client_state != SERVREG_SERVICE_STATE_UP ||
	     READ_ONCE(pg->ept) != rpdev->ept))
		goto unlock;

	list_for_each_entry(client, &pg->clients, node) {
		if (client->id == le32_to_cpu(hdr->owner))
			client->cb(data, len, client->priv);
	}
unlock:
	spin_unlock_irqrestore(&pg->client_lock, flags);

	return 0;
}

static void pmic_glink_aux_release(struct device *dev)
{
	of_node_put(dev->of_node);
}

static int pmic_glink_add_aux_device(struct pmic_glink *pg,
				     struct auxiliary_device *aux,
				     const char *name)
{
	struct device *parent = pg->dev;
	int ret;

	aux->name = name;
	aux->dev.parent = parent;
	aux->dev.release = pmic_glink_aux_release;
	device_set_of_node_from_dev(&aux->dev, parent);
	ret = auxiliary_device_init(aux);
	if (ret) {
		of_node_put(aux->dev.of_node);
		return ret;
	}

	ret = auxiliary_device_add(aux);
	if (ret)
		auxiliary_device_uninit(aux);

	return ret;
}

static void pmic_glink_del_aux_device(struct pmic_glink *pg,
				      struct auxiliary_device *aux)
{
	auxiliary_device_delete(aux);
	auxiliary_device_uninit(aux);
}

static void pmic_glink_state_notify_clients(struct pmic_glink *pg)
{
	struct pmic_glink_client *client;
	unsigned int new_state = pg->client_state;
	unsigned long flags;

	if (pg->client_state != SERVREG_SERVICE_STATE_UP) {
		if (pg->pdr_state == SERVREG_SERVICE_STATE_UP && pg->ept)
			new_state = SERVREG_SERVICE_STATE_UP;
	} else {
		if (pg->pdr_state == SERVREG_SERVICE_STATE_DOWN || !pg->ept)
			new_state = SERVREG_SERVICE_STATE_DOWN;
	}

	if (new_state != pg->client_state) {
		spin_lock_irqsave(&pg->client_lock, flags);
		if (new_state == SERVREG_SERVICE_STATE_UP)
			WRITE_ONCE(pg->session, pg->session + 1);
		pg->client_state = new_state;
		list_for_each_entry(client, &pg->clients, node)
			client->pdr_notify(client->priv, new_state);
		spin_unlock_irqrestore(&pg->client_lock, flags);
	}
}

static void pmic_glink_pdr_callback(int state, char *svc_path, void *priv)
{
	struct pmic_glink *pg = priv;

	guard(mutex)(&pg->state_lock);
	pg->pdr_state = state;

	pmic_glink_state_notify_clients(pg);
}

static int pmic_glink_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct pmic_glink *pg;

	guard(mutex)(&__pmic_glink_lock);
	pg = __pmic_glink;
	if (!pg)
		return dev_err_probe(&rpdev->dev, -EPROBE_DEFER,
				     "no pmic_glink device to attach to\n");

	guard(mutex)(&pg->state_lock);
	if (pg->ylp_w00) {
		struct device_link *link;

		if (pg->ept)
			return -EBUSY;

		/* The endpoint and the devm provider live on different buses.
		 * Drain rpmsg (including its callback) before supplier removal
		 * and reprobe the consumer when the supplier returns.
		 */
		link = device_link_add(&rpdev->dev, pg->dev,
				       DL_FLAG_AUTOPROBE_CONSUMER);
		if (!link)
			return dev_err_probe(&rpdev->dev, -EINVAL,
					     "cannot link PMIC GLINK supplier\n");
		if (READ_ONCE(link->status) != DL_STATE_CONSUMER_PROBE) {
			/*
			 * A persistent link survives consumer re-probe or a
			 * supplier rebind, so device_link_add() returns the
			 * existing link without resetting its state.  Wait for
			 * the supplier to be bound and then re-arm the managed
			 * link for this consumer probe.
			 */
			if (READ_ONCE(pg->dev->links.status) != DL_DEV_DRIVER_BOUND)
				return -EPROBE_DEFER;
			WRITE_ONCE(link->status, DL_STATE_CONSUMER_PROBE);
		}
	}

	dev_set_drvdata(&rpdev->dev, pg);
	pg->pdr_available = rpdev->id.driver_data;
	WRITE_ONCE(pg->ept, rpdev->ept);
	if (!pg->pdr_available)
		pg->pdr_state = SERVREG_SERVICE_STATE_UP;
	pmic_glink_state_notify_clients(pg);

	return 0;
}

static void pmic_glink_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct pmic_glink *pg;
	bool wait_idle = false;

	mutex_lock(&__pmic_glink_lock);
	pg = __pmic_glink;
	if (!pg || pg != dev_get_drvdata(&rpdev->dev)) {
		mutex_unlock(&__pmic_glink_lock);
		return;
	}

	mutex_lock(&pg->state_lock);
	if (pg->ept != rpdev->ept) {
		mutex_unlock(&pg->state_lock);
		mutex_unlock(&__pmic_glink_lock);
		return;
	}

	WRITE_ONCE(pg->ept, NULL);
	if (!pg->pdr_available)
		pg->pdr_state = SERVREG_SERVICE_STATE_DOWN;
	pmic_glink_state_notify_clients(pg);
	wait_idle = pg->send_inflight > 0;
	mutex_unlock(&pg->state_lock);

	if (wait_idle)
		wait_for_completion(&pg->send_idle);
	mutex_unlock(&__pmic_glink_lock);
}

static const struct rpmsg_device_id pmic_glink_rpmsg_id_match[] = {
	{.name = "PMIC_RTR_ADSP_APPS", .driver_data = true },
	{.name = "PMIC_RTR_SOCCP_APPS", .driver_data = false },
	{}
};

static struct rpmsg_driver pmic_glink_rpmsg_driver = {
	.probe = pmic_glink_rpmsg_probe,
	.remove = pmic_glink_rpmsg_remove,
	.callback = pmic_glink_rpmsg_callback,
	.id_table = pmic_glink_rpmsg_id_match,
	.drv  = {
		.name  = "qcom_pmic_glink_rpmsg",
	},
};

static int pmic_glink_probe(struct platform_device *pdev)
{
	struct pdr_service *service;
	struct pmic_glink *pg;
	int ret;

	pg = devm_kzalloc_obj(&pdev->dev, *pg);
	if (!pg)
		return -ENOMEM;

	dev_set_drvdata(&pdev->dev, pg);

	pg->dev = &pdev->dev;
	pg->ylp_w00 = ylp_w00_machine();

	INIT_LIST_HEAD(&pg->clients);
	spin_lock_init(&pg->client_lock);
	mutex_init(&pg->state_lock);
	init_completion(&pg->send_idle);

	pg->data = of_device_get_match_data(&pdev->dev);
	if (!pg->data)
		return -EINVAL;

	pg->pdr = pdr_handle_alloc(pmic_glink_pdr_callback, pg);
	if (IS_ERR(pg->pdr)) {
		ret = dev_err_probe(&pdev->dev, PTR_ERR(pg->pdr),
				    "failed to initialize pdr\n");
		return ret;
	}

	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_UCSI)) {
		ret = pmic_glink_add_aux_device(pg, &pg->ucsi_aux, "ucsi");
		if (ret)
			goto out_release_pdr_handle;
	}
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_ALTMODE)) {
		ret = pmic_glink_add_aux_device(pg, &pg->altmode_aux, "altmode");
		if (ret)
			goto out_release_ucsi_aux;
	}
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_BATT)) {
		ret = pmic_glink_add_aux_device(pg, &pg->ps_aux, "power-supply");
		if (ret)
			goto out_release_altmode_aux;
	}

	if (pg->data->charger_pdr_service_name && pg->data->charger_pdr_service_path) {
		service = pdr_add_lookup(pg->pdr, pg->data->charger_pdr_service_name,
					 pg->data->charger_pdr_service_path);
		if (IS_ERR(service)) {
			ret = dev_err_probe(&pdev->dev, PTR_ERR(service),
					    "failed adding pdr lookup for charger_pd\n");
			goto out_release_aux_devices;
		}
	}

	mutex_lock(&__pmic_glink_lock);
	__pmic_glink = pg;
	mutex_unlock(&__pmic_glink_lock);

	return 0;

out_release_aux_devices:
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_BATT))
		pmic_glink_del_aux_device(pg, &pg->ps_aux);
out_release_altmode_aux:
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_ALTMODE))
		pmic_glink_del_aux_device(pg, &pg->altmode_aux);
out_release_ucsi_aux:
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_UCSI))
		pmic_glink_del_aux_device(pg, &pg->ucsi_aux);
out_release_pdr_handle:
	pdr_handle_release(pg->pdr);

	return ret;
}

static void pmic_glink_remove(struct platform_device *pdev)
{
	struct pmic_glink *pg = dev_get_drvdata(&pdev->dev);

	mutex_lock(&__pmic_glink_lock);
	if (__pmic_glink == pg)
		__pmic_glink = NULL;
	mutex_unlock(&__pmic_glink_lock);

	pdr_handle_release(pg->pdr);

	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_BATT))
		pmic_glink_del_aux_device(pg, &pg->ps_aux);
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_ALTMODE))
		pmic_glink_del_aux_device(pg, &pg->altmode_aux);
	if (pg->data->client_mask & BIT(PMIC_GLINK_CLIENT_UCSI))
		pmic_glink_del_aux_device(pg, &pg->ucsi_aux);
}

static const struct pmic_glink_data pmic_glink_adsp_data = {
	.client_mask = BIT(PMIC_GLINK_CLIENT_BATT) |
		       BIT(PMIC_GLINK_CLIENT_ALTMODE) |
		       BIT(PMIC_GLINK_CLIENT_UCSI),
	.charger_pdr_service_name = "tms/servreg",
	.charger_pdr_service_path = "msm/adsp/charger_pd",
};

static const struct pmic_glink_data pmic_glink_soccp_data = {
	.client_mask = BIT(PMIC_GLINK_CLIENT_BATT) |
		       BIT(PMIC_GLINK_CLIENT_ALTMODE) |
		       BIT(PMIC_GLINK_CLIENT_UCSI),
};

static const struct of_device_id pmic_glink_of_match[] = {
	{ .compatible = "qcom,glymur-pmic-glink", .data = &pmic_glink_soccp_data },
	{ .compatible = "qcom,kaanapali-pmic-glink", .data = &pmic_glink_soccp_data },
	{ .compatible = "qcom,pmic-glink", .data = &pmic_glink_adsp_data },
	{}
};
MODULE_DEVICE_TABLE(of, pmic_glink_of_match);

static struct platform_driver pmic_glink_driver = {
	.probe = pmic_glink_probe,
	.remove = pmic_glink_remove,
	.driver = {
		.name = "qcom_pmic_glink",
		.of_match_table = pmic_glink_of_match,
	},
};

static int pmic_glink_init(void)
{
	int ret;

	ret = platform_driver_register(&pmic_glink_driver);
	if (ret < 0)
		return ret;

	ret = register_rpmsg_driver(&pmic_glink_rpmsg_driver);
	if (ret < 0) {
		platform_driver_unregister(&pmic_glink_driver);
		return ret;
	}

	return 0;
}
module_init(pmic_glink_init);

static void pmic_glink_exit(void)
{
	unregister_rpmsg_driver(&pmic_glink_rpmsg_driver);
	platform_driver_unregister(&pmic_glink_driver);
}
module_exit(pmic_glink_exit);

MODULE_DESCRIPTION("Qualcomm PMIC GLINK driver");
MODULE_LICENSE("GPL");

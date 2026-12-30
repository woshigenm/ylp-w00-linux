// SPDX-License-Identifier: GPL-2.0-only
/*
 * Compatibility char device exposing the vendor /dev/smcinvoke ioctl ABI
 * on top of the mainline qcomtee object transport.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": smcinvoke: " fmt

#include <linux/anon_inodes.h>
#include <linux/capability.h>
#include <linux/completion.h>
#include <linux/cred.h>
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/overflow.h>
#include <linux/proc_fs.h>
#include <linux/reboot.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <linux/smcinvoke.h>

#include "qcomtee.h"
#include "qcomtee_compat.h"

#define SMCI_DEVICE_NAME	"smcinvoke"
#define SMCI_USERSPACE_OBJ_NULL	SMCINVOKE_USERSPACE_OBJ_NULL

/* IClientEnv operation numbers used by the vendor ABI. */
#define SMCI_OP_notify_domain_change	4
#define SMCI_OP_register_creds		5
#define SMCI_OP_adci_accept		8
#define SMCI_OP_adci_shutdown		9

#define SMCI_OBJECT_OP_RELEASE		0xFFFFUL

#define SMCI_COUNTS_BI(c)		(((c) >> 0) & 0xfU)
#define SMCI_COUNTS_BO(c)		(((c) >> 4) & 0xfU)
#define SMCI_COUNTS_IO(c)		(((c) >> 8) & 0xfU)
#define SMCI_COUNTS_OO(c)		(((c) >> 12) & 0xfU)
#define SMCI_COUNTS_TOTAL(c)		(SMCI_COUNTS_BI(c) + SMCI_COUNTS_BO(c) + \
					 SMCI_COUNTS_IO(c) + SMCI_COUNTS_OO(c))
#define SMCI_COUNTS_PACK(ib, ob, io, oo) \
	((u32)(((ib) & 0xfU) | (((ob) & 0xfU) << 4) | \
	       (((io) & 0xfU) << 8) | (((oo) & 0xfU) << 12)))

struct smci_server {
	char comm[TASK_COMM_LEN];
	struct kref refcount;
	int dead;
	struct list_head cb_tx_list;
	wait_queue_head_t Q;
};

enum smci_txn_state {
	XST_NEW = 0,
	XST_PENDING,
	XST_PROCESSING,
	XST_PROCESSED,
	XST_TIMEDOUT,
};

struct smci_cb_txn {
	struct kref refcount;
	u64 txn_id;
	s64 u_handle;
	unsigned long op;
	struct qcomtee_arg *args;
	int nargs;
	int err;
	enum smci_txn_state processing;
	struct list_head node;
	struct completion completion;
};

struct smci_cb_object {
	struct qcomtee_object object;
	int notify_on_release;
	s64 u_handle;
	struct smci_server *si;
};

static DEFINE_MUTEX(smci_mutex);
static atomic64_t smci_txn_seq = ATOMIC64_INIT(0);
static atomic_t smci_log_budget = ATOMIC_INIT(2000);
static atomic_t smci_invoke_seq = ATOMIC_INIT(0);
#ifdef CONFIG_YLP_W00_DEBUG
static unsigned int debug_invoke;
module_param(debug_invoke, uint, 0644);
MODULE_PARM_DESC(debug_invoke, "Dump IB/OB buffers for 1-in/1-out invocations");

unsigned int qcomtee_debug_io;
module_param_named(debug_io, qcomtee_debug_io, uint, 0644);
MODULE_PARM_DESC(debug_io, "Dump IO/object arguments and qcomtee callback flow");
#else
static const unsigned int debug_invoke;
#endif

static bool smci_log(void)
{
	return atomic_dec_if_positive(&smci_log_budget) >= 0;
}

static void smci_dump_user_buf(const char *tag, u64 addr, size_t size)
{
	size_t len = min_t(size_t, size, 512);
	void *buf;

	if (!len)
		return;
	buf = kmalloc(len, GFP_KERNEL);
	if (!buf)
		return;
	if (copy_from_user(buf, u64_to_user_ptr(addr), len)) {
		pr_err("smci: %s copy_from_user failed addr=0x%llx len=%zu\n",
		       tag, addr, len);
		kfree(buf);
		return;
	}
	pr_err("smci: %s addr=0x%llx size=%zu dump=%zu\n",
	       tag, addr, size, len);
	print_hex_dump(KERN_ERR, "smci:   ", DUMP_PREFIX_OFFSET, 32, 1,
		       buf, len, false);
	kfree(buf);
}

#ifdef CONFIG_YLP_W00_DEBUG
static unsigned int debug_reboot_secs;
module_param(debug_reboot_secs, uint, 0644);
MODULE_PARM_DESC(debug_reboot_secs, "Emergency restart after N seconds (debug)");

static void smci_debug_reboot_work(struct work_struct *work)
{
	pr_err("smcinvoke: debug auto-reboot timer fired\n");
	emergency_restart();
}
static DECLARE_DELAYED_WORK(smci_reboot_work, smci_debug_reboot_work);

static struct proc_dir_entry *smci_proc_dir;

static ssize_t smci_kick_write(struct file *file, char *buf,
			       size_t count, loff_t *ppos)
{
	if (debug_reboot_secs)
		mod_delayed_work(system_wq, &smci_reboot_work,
				 msecs_to_jiffies(debug_reboot_secs * 1000));
	else
		cancel_delayed_work(&smci_reboot_work);

	pr_debug("smcinvoke: debug reboot timer kicked, secs=%u\n",
		 debug_reboot_secs);
	return count;
}

static const struct proc_ops smci_kick_pops = {
	.proc_write_buf = smci_kick_write,
};
#endif

static const struct file_operations smci_root_fops;
static const struct file_operations smci_server_fops;
static const struct file_operations smci_qtee_fops;
static struct qcomtee_object_operations smci_cb_ops;

static void smci_server_destroy(struct kref *kref)
{
	struct smci_server *si = container_of(kref, struct smci_server,
					      refcount);

	kfree(si);
}

static void smci_txn_free(struct smci_cb_txn *txn)
{
	int i;

	if (txn->args) {
		for (i = 0; i < txn->nargs; i++) {
			struct qcomtee_arg *a = &txn->args[i];

			switch (a->type) {
			case QCOMTEE_ARG_TYPE_IB:
			case QCOMTEE_ARG_TYPE_OB:
				kfree(a->b.addr);
				break;
			case QCOMTEE_ARG_TYPE_IO:
				if (a->o)
					qcomtee_object_put(a->o);
				break;
			case QCOMTEE_ARG_TYPE_OO:
				if (a->o) {
					if (typeof_qcomtee_object(a->o) ==
					    QCOMTEE_OBJECT_TYPE_CB)
						qcomtee_object_put(a->o);
					qcomtee_object_put(a->o);
				}
				break;
			default:
				break;
			}
		}
		kfree(txn->args);
	}
	kfree(txn);
}

static void smci_txn_release(struct kref *kref)
{
	struct smci_cb_txn *txn = container_of(kref, struct smci_cb_txn,
					       refcount);

	smci_txn_free(txn);
}

static void smci_put_txn(struct smci_cb_txn *txn)
{
	kref_put(&txn->refcount, smci_txn_release);
}

static struct smci_cb_txn *smci_txn_alloc(int nargs)
{
	struct smci_cb_txn *txn;

	txn = kzalloc_obj(*txn);
	if (!txn)
		return ERR_PTR(-ENOMEM);

	kref_init(&txn->refcount);
	txn->nargs = nargs;
	txn->processing = XST_NEW;
	init_completion(&txn->completion);
	INIT_LIST_HEAD(&txn->node);

	return txn;
}

static int smci_fd_alloc(const char *name, const struct file_operations *fops,
			 void *priv, s64 *fd_out)
{
	struct file *file;
	int fd;

	fd = get_unused_fd_flags(O_RDWR | O_CLOEXEC);
	if (fd < 0)
		return fd;

	file = anon_inode_getfile(name, fops, priv, O_RDWR);
	if (IS_ERR(file)) {
		put_unused_fd(fd);
		return PTR_ERR(file);
	}

	fd_install(fd, file);
	*fd_out = fd;

	return 0;
}

static struct file *smci_file_of_type(int fd,
				      const struct file_operations *fops)
{
	struct file *filp;

	filp = fget(fd);
	if (!filp)
		return NULL;

	if (filp->f_op != fops) {
		fput(filp);
		return NULL;
	}

	return filp;
}

static struct smci_server *smci_server_from_fd(s64 fd)
{
	struct file *filp;
	struct smci_server *si;

	if (fd < 0 || fd > INT_MAX)
		return ERR_PTR(-EBADF);

	filp = smci_file_of_type((int)fd, &smci_server_fops);
	if (!filp)
		return ERR_PTR(-EBADF);

	si = filp->private_data;
	kref_get(&si->refcount);
	fput(filp);

	return si;
}

/* Convert a qcomtee object to a vendor userspace handle, consuming its ref. */
static int smci_obj_to_handle(struct qcomtee_object *object, s64 *u_handle,
			      struct smci_server **si_out)
{
	int ret;

	if (si_out)
		*si_out = NULL;

	switch (typeof_qcomtee_object(object)) {
	case QCOMTEE_OBJECT_TYPE_NULL:
		*u_handle = SMCI_USERSPACE_OBJ_NULL;
		return 0;
	case QCOMTEE_OBJECT_TYPE_TEE:
		ret = smci_fd_alloc("smcinvoke", &smci_qtee_fops, object,
				    u_handle);
		if (ret)
			return ret;
		return 0;
	case QCOMTEE_OBJECT_TYPE_CB: {
		struct smci_cb_object *cbo;
		struct dma_buf *dma_buf;
		s64 fd;

		dma_buf = qcomtee_mem_object_dma_buf(object);
		if (dma_buf) {
			get_dma_buf(dma_buf);
			fd = dma_buf_fd(dma_buf, O_CLOEXEC);
			if (fd < 0) {
				dma_buf_put(dma_buf);
				return -EBADF;
			}
			*u_handle = fd;
			qcomtee_object_put(object);
			return 0;
		}

		if (object->ops != &smci_cb_ops)
			return -EINVAL;

		cbo = container_of(object, struct smci_cb_object, object);
		*u_handle = cbo->u_handle;
		if (si_out)
			*si_out = cbo->si;
		qcomtee_object_put(object);
		return 0;
	}
	case QCOMTEE_OBJECT_TYPE_ROOT:
	default:
		return -EBADF;
	}
}

/* Convert a vendor userspace handle to a qcomtee object with a caller ref. */
static int smci_obj_from_handle(const struct smcinvoke_obj *o,
				struct qcomtee_object **object)
{
	struct qcomtee_object *obj;
	s64 u_handle = o->fd;

	if (u_handle == SMCI_USERSPACE_OBJ_NULL) {
		*object = NULL_QCOMTEE_OBJECT;
		return 0;
	}

	if (u_handle < SMCI_USERSPACE_OBJ_NULL) {
		struct smci_server *si;
		struct smci_cb_object *cbo;
		int err;

		si = smci_server_from_fd(o->cb_server_fd);
		if (IS_ERR(si))
			return PTR_ERR(si);

		cbo = kzalloc_obj(*cbo);
		if (!cbo) {
			kref_put(&si->refcount, smci_server_destroy);
			return -ENOMEM;
		}

		cbo->si = si;
		cbo->u_handle = u_handle;
		cbo->notify_on_release = 1;

		err = qcomtee_object_user_init(&cbo->object,
					       QCOMTEE_OBJECT_TYPE_CB,
					       &smci_cb_ops,
					       "smci-cbo-%lld", u_handle);
		if (err) {
			kref_put(&si->refcount, smci_server_destroy);
			kfree(cbo);
			return err;
		}

		qcomtee_object_get(&cbo->object);
		*object = &cbo->object;

		return 0;
	}

	if (u_handle > INT_MAX)
		return -EBADF;

	{
		struct dma_buf *dma_buf;
		struct file *filp;

		if (u_handle <= INT_MAX) {
			dma_buf = dma_buf_get((int)u_handle);
			if (!IS_ERR(dma_buf)) {
				obj = qcomtee_mem_object_from_dma_buf(dma_buf);
				if (!obj)
					return -ENOMEM;
				qcomtee_object_get(obj);
				*object = obj;
				return 0;
			}
		}

		filp = smci_file_of_type((int)u_handle, &smci_qtee_fops);
		if (!filp)
			return -EINVAL;

		obj = filp->private_data;
		qcomtee_object_get(obj);
		fput(filp);

		*object = obj;
		return 0;
	}
}

static void smci_put_oo_unshared(struct qcomtee_object *obj)
{
	if (!obj)
		return;

	if (typeof_qcomtee_object(obj) == QCOMTEE_OBJECT_TYPE_CB)
		qcomtee_object_put(obj);
	qcomtee_object_put(obj);
}

static void smci_release_txn_oo_unshared(struct smci_cb_txn *txn)
{
	int i;

	for (i = 0; i < txn->nargs; i++) {
		if (txn->args[i].type != QCOMTEE_ARG_TYPE_OO)
			continue;
		if (!txn->args[i].o)
			continue;
		smci_put_oo_unshared(txn->args[i].o);
		txn->args[i].o = NULL;
	}
}

static int smci_queue_txn(struct smci_server *si, struct smci_cb_txn *txn)
{
	int dead;

	mutex_lock(&smci_mutex);
	dead = READ_ONCE(si->dead);
	if (!dead) {
		list_add_tail(&txn->node, &si->cb_tx_list);
		txn->processing = XST_PENDING;
	}
	mutex_unlock(&smci_mutex);

	return dead;
}

static void smci_remove_txn_from_list(struct smci_server *si,
				      struct smci_cb_txn *txn)
{
	mutex_lock(&smci_mutex);
	if (!list_empty(&txn->node))
		list_del_init(&txn->node);
	mutex_unlock(&smci_mutex);
}

static int smci_set_txn_state_locked(struct smci_cb_txn *txn,
				     enum smci_txn_state state)
{
	if (state == XST_PROCESSING) {
		if (txn->processing != XST_PENDING)
			return -1;
	} else if (state == XST_PROCESSED) {
		if (txn->processing != XST_PROCESSING)
			return -1;
	} else if (state == XST_TIMEDOUT) {
		if (txn->processing != XST_PENDING &&
		    txn->processing != XST_PROCESSING)
			return -1;
	} else {
		return -1;
	}

	txn->processing = state;
	return 0;
}

static int smci_set_txn_state(struct smci_cb_txn *txn,
			      enum smci_txn_state state)
{
	int ret;

	mutex_lock(&smci_mutex);
	ret = smci_set_txn_state_locked(txn, state);
	mutex_unlock(&smci_mutex);

	return ret;
}

static int smci_wait_for_pending_txn(struct smci_server *si,
				     struct smci_cb_txn **out)
{
	struct smci_cb_txn *txn = NULL;
	DEFINE_WAIT_FUNC(wait, woken_wake_function);
	int ret = 0;

	add_wait_queue(&si->Q, &wait);
	for (;;) {
		if (signal_pending(current)) {
			ret = -ERESTARTSYS;
			break;
		}

		mutex_lock(&smci_mutex);
		txn = NULL;
		{
			struct smci_cb_txn *t;

			list_for_each_entry(t, &si->cb_tx_list, node) {
				if (t->processing != XST_PENDING)
					continue;
				if (!kref_get_unless_zero(&t->refcount))
					continue;
				smci_set_txn_state_locked(t, XST_PROCESSING);
				txn = t;
				break;
			}
		}
		mutex_unlock(&smci_mutex);

		if (txn)
			break;

		wait_woken(&wait, TASK_INTERRUPTIBLE, MAX_SCHEDULE_TIMEOUT);
	}
	remove_wait_queue(&si->Q, &wait);

	*out = txn;
	return ret;
}

static struct smci_cb_txn *smci_get_txn_for_response(struct smci_server *si,
						     u64 txn_id)
{
	struct smci_cb_txn *txn, *found = NULL;

	mutex_lock(&smci_mutex);
	list_for_each_entry(txn, &si->cb_tx_list, node) {
		if (txn->txn_id == txn_id &&
		    txn->processing == XST_PROCESSING) {
			if (kref_get_unless_zero(&txn->refcount))
				found = txn;
			break;
		}
	}
	mutex_unlock(&smci_mutex);

	return found;
}

static int smci_marshal_in_cb_req(struct smci_cb_txn *txn,
				  struct smcinvoke_accept *accept,
				  struct smci_server *target_si)
{
	size_t slot = sizeof(union smcinvoke_arg);
	u64 ubuf = accept->buf_addr;
	u64 ulen = accept->buf_len;
	u64 slots_len = ALIGN((u64)txn->nargs * slot, 8);
	u64 off = slots_len;
	u64 end;
	u32 ib = 0, ob = 0, io = 0, oo = 0;
	union smcinvoke_arg tmp;
	int i;

	if (check_add_overflow(ubuf, ulen, &end) || ulen < slots_len)
		return -EINVAL;

	for (i = 0; i < txn->nargs; i++) {
		struct qcomtee_arg *a = &txn->args[i];

		memset(&tmp, 0, sizeof(tmp));

		switch (a->type) {
		case QCOMTEE_ARG_TYPE_IB:
			if (off > ulen || a->b.size > ulen - off)
				return -EINVAL;
			tmp.b.addr = ubuf + off;
			tmp.b.size = a->b.size;
			if (copy_to_user(u64_to_user_ptr(ubuf + i * slot),
					 &tmp, slot))
				return -EFAULT;
			if (a->b.size &&
			    copy_to_user(u64_to_user_ptr(tmp.b.addr),
					 a->b.addr, a->b.size))
				return -EFAULT;
			off = ALIGN(off + a->b.size, 8);
			ib++;
			break;
		case QCOMTEE_ARG_TYPE_OB:
			if (off > ulen || a->b.size > ulen - off)
				return -EINVAL;
			tmp.b.addr = ubuf + off;
			tmp.b.size = a->b.size;
			if (copy_to_user(u64_to_user_ptr(ubuf + i * slot),
					 &tmp, slot))
				return -EFAULT;
			off = ALIGN(off + a->b.size, 8);
			ob++;
			break;
		case QCOMTEE_ARG_TYPE_IO: {
			struct qcomtee_object *obj = a->o;
			struct smci_cb_object *cbo;
			s64 fd = SMCI_USERSPACE_OBJ_NULL;
			int ret;

			if (obj) {
				if (typeof_qcomtee_object(obj) ==
				    QCOMTEE_OBJECT_TYPE_CB &&
				    obj->ops == &smci_cb_ops) {
					cbo = container_of(obj,
							   struct smci_cb_object,
							   object);
					if (target_si && cbo->si != target_si)
						return -EINVAL;
					fd = cbo->u_handle;
					qcomtee_object_put(obj);
					a->o = NULL;
				} else if (typeof_qcomtee_object(obj) ==
					   QCOMTEE_OBJECT_TYPE_CB &&
					   qcomtee_mem_object_dma_buf(obj)) {
					ret = smci_obj_to_handle(obj, &fd, NULL);
					if (ret)
						return ret;
					a->o = NULL;
				} else {
					ret = smci_obj_to_handle(obj, &fd, NULL);
					if (ret)
						return ret;
					a->o = NULL;
				}
			}
			tmp.o.fd = fd;
			tmp.o.cb_server_fd = 0;
			tmp.o.reserved = 0;
			if (copy_to_user(u64_to_user_ptr(ubuf + i * slot),
					 &tmp, slot))
				return -EFAULT;
			io++;
			break;
		}
		case QCOMTEE_ARG_TYPE_OO:
			if (copy_to_user(u64_to_user_ptr(ubuf + i * slot),
					 &tmp, slot))
				return -EFAULT;
			oo++;
			break;
		default:
			return -EINVAL;
		}
	}

	accept->counts = SMCI_COUNTS_PACK(ib, ob, io, oo);
	accept->cbobj_id = txn->u_handle;
	accept->op = txn->op;
	accept->txn_id = txn->txn_id;
	accept->argsize = sizeof(union smcinvoke_arg);
	accept->has_resp = 0;
	accept->result = 0;
	accept->reserved = 0;

	return 0;
}

static int smci_marshal_out_cb_req(struct smci_cb_txn *txn,
				   struct smcinvoke_accept *accept)
{
	size_t slot = sizeof(union smcinvoke_arg);
	u64 ubuf = accept->buf_addr;
	u64 ulen = accept->buf_len;
	u64 slots_len = ALIGN((u64)txn->nargs * slot, 8);
	u64 end;
	int i;

	if (accept->result)
		return 0;

	if (check_add_overflow(ubuf, ulen, &end) || ulen < slots_len)
		return -EINVAL;

	for (i = 0; i < txn->nargs; i++) {
		struct qcomtee_arg *a = &txn->args[i];
		union smcinvoke_arg tmp;

		if (a->type == QCOMTEE_ARG_TYPE_OB) {
			if (copy_from_user(&tmp,
					   u64_to_user_ptr(ubuf + i * slot),
					   slot))
				return -EFAULT;
			if (tmp.b.size > a->b.size)
				return -EINVAL;
			if (tmp.b.size &&
			    copy_from_user(a->b.addr,
					   u64_to_user_ptr(tmp.b.addr),
					   tmp.b.size))
				return -EFAULT;
			a->b.size = tmp.b.size;
		} else if (a->type == QCOMTEE_ARG_TYPE_OO) {
			struct qcomtee_object *obj;
			int ret;

			if (copy_from_user(&tmp,
					   u64_to_user_ptr(ubuf + i * slot),
					   slot))
				return -EFAULT;

			ret = smci_obj_from_handle(&tmp.o, &obj);
			if (ret)
				goto err;

			if (a->o)
				smci_put_oo_unshared(a->o);
			a->o = obj;
		}
	}

	return 0;

err:
	smci_release_txn_oo_unshared(txn);
	return -EINVAL;
}

static int smci_dispatcher_marshal_in(struct smci_cb_txn *txn,
				      struct qcomtee_arg *args)
{
	int i;

	/* Take ownership of object arguments first. */
	for (i = 0; i < txn->nargs; i++) {
		struct qcomtee_arg *a = &args[i];
		struct qcomtee_arg *t = &txn->args[i];

		t->type = a->type;
		t->flags = 0;
		if (a->type == QCOMTEE_ARG_TYPE_IO) {
			t->o = a->o;
			a->o = NULL;
		} else if (a->type == QCOMTEE_ARG_TYPE_OO) {
			/* OO slots are filled by the callback response, not TEE. */
			t->o = NULL_QCOMTEE_OBJECT;
			a->o = NULL_QCOMTEE_OBJECT;
		} else if (a->type == QCOMTEE_ARG_TYPE_IB ||
			   a->type == QCOMTEE_ARG_TYPE_OB) {
			t->b.size = a->b.size;
		} else {
			return -EINVAL;
		}
	}

	for (i = 0; i < txn->nargs; i++) {
		struct qcomtee_arg *a = &args[i];
		struct qcomtee_arg *t = &txn->args[i];

		if (a->type == QCOMTEE_ARG_TYPE_IB) {
			t->b.addr = kmalloc(max_t(size_t, a->b.size, 1),
					    GFP_KERNEL);
			if (!t->b.addr)
				return -ENOMEM;
			if (a->b.size)
				memcpy(t->b.addr, a->b.addr, a->b.size);
		} else if (a->type == QCOMTEE_ARG_TYPE_OB) {
			t->b.addr = kzalloc(max_t(size_t, a->b.size, 1),
					    GFP_KERNEL);
			if (!t->b.addr)
				return -ENOMEM;
		}
	}

	txn->args[txn->nargs].type = QCOMTEE_ARG_TYPE_INV;

	return 0;
}

static void smci_dispatcher_marshal_out(struct smci_cb_txn *txn,
					struct qcomtee_arg *args)
{
	int i;

	for (i = 0; i < txn->nargs; i++) {
		struct qcomtee_arg *a = &args[i];
		struct qcomtee_arg *t = &txn->args[i];

		if (a->type == QCOMTEE_ARG_TYPE_OB) {
			a->b.size = t->b.size;
			if (t->b.size)
				memcpy(a->b.addr, t->b.addr, t->b.size);
		} else if (a->type == QCOMTEE_ARG_TYPE_OO) {
			a->o = t->o;
			t->o = NULL;
		}
	}
}

static void smci_cbo_notify(struct qcomtee_object_invoke_ctx *oic,
			    struct qcomtee_object *object, int err)
{
	struct qcomtee_arg *u = oic->u;
	int i;

	qcomtee_arg_for_each_output_object(i, u) {
		if (!u[i].o)
			continue;
		if (err && typeof_qcomtee_object(u[i].o) ==
			   QCOMTEE_OBJECT_TYPE_CB)
			qcomtee_object_put(u[i].o);
		qcomtee_object_put(u[i].o);
		u[i].o = NULL;
	}
}

static int smci_cbo_dispatch(struct qcomtee_object_invoke_ctx *oic,
			     struct qcomtee_object *object, u32 op,
			     struct qcomtee_arg *args)
{
	struct smci_cb_object *cbo =
		container_of(object, struct smci_cb_object, object);
	struct smci_cb_txn *txn;
	int nargs = qcomtee_args_len(args);
	int errno, ret;

	txn = smci_txn_alloc(nargs);
	if (IS_ERR(txn))
		return PTR_ERR(txn);

	txn->txn_id = atomic64_inc_return(&smci_txn_seq);
	if (!txn->txn_id)
		txn->txn_id = atomic64_inc_return(&smci_txn_seq);

	if (nargs) {
		txn->args = kcalloc(nargs + 1, sizeof(*txn->args),
				    GFP_KERNEL);
		if (!txn->args) {
			smci_put_txn(txn);
			return -ENOMEM;
		}
	} else {
		txn->args = kcalloc(1, sizeof(*txn->args), GFP_KERNEL);
		if (!txn->args) {
			smci_put_txn(txn);
			return -ENOMEM;
		}
		txn->args[0].type = QCOMTEE_ARG_TYPE_INV;
	}

	txn->u_handle = cbo->u_handle;
	txn->op = op;

	pr_debug_ratelimited("%s: callback op=%u nargs=%d handle=%lld txn=%llu\n",
			     current->comm, op, nargs, cbo->u_handle,
			     txn->txn_id);

	if (nargs) {
		errno = smci_dispatcher_marshal_in(txn, args);
		if (errno) {
			smci_put_txn(txn);
			return errno;
		}
	}

	if (smci_queue_txn(cbo->si, txn)) {
		smci_put_txn(txn);
		return -EINVAL;
	}

	wake_up_interruptible_all(&cbo->si->Q);

	wait_for_completion_state(&txn->completion,
				  TASK_KILLABLE | TASK_FREEZABLE);

	ret = smci_set_txn_state(txn, XST_TIMEDOUT);
	if (ret)
		errno = txn->err;
	else
		errno = -ERESTARTSYS;

	if (!errno)
		smci_dispatcher_marshal_out(txn, args);

	smci_remove_txn_from_list(cbo->si, txn);
	smci_put_txn(txn);

	return errno;
}

static void smci_cbo_release(struct qcomtee_object *object)
{
	struct smci_cb_object *cbo =
		container_of(object, struct smci_cb_object, object);
	struct smci_server *si = cbo->si;

	if (cbo->notify_on_release) {
		struct smci_cb_txn *txn;

		txn = smci_txn_alloc(0);
		if (!IS_ERR(txn)) {
			txn->txn_id = 0;
			txn->u_handle = cbo->u_handle;
			txn->op = SMCI_OBJECT_OP_RELEASE;
			txn->args = kcalloc(1, sizeof(*txn->args),
					    GFP_KERNEL);
			if (txn->args) {
				txn->args[0].type = QCOMTEE_ARG_TYPE_INV;
				if (!smci_queue_txn(si, txn))
					wake_up_interruptible_all(&si->Q);
				else
					smci_put_txn(txn);
			} else {
				smci_put_txn(txn);
			}
		}
	}

	kref_put(&si->refcount, smci_server_destroy);
	kfree(cbo);
}

static struct qcomtee_object_operations smci_cb_ops = {
	.release = smci_cbo_release,
	.dispatch = smci_cbo_dispatch,
	.notify = smci_cbo_notify,
};

static long smci_process_accept_req(struct smci_server *si,
				    struct smcinvoke_accept *accept)
{
	struct smci_cb_txn *txn;
	int ret, errno;

	pr_debug_ratelimited("%s: accept has_resp=%u txn=%llu cbobj=%lld op=%u counts=0x%x argsize=%u buf_len=%llu\n",
			     current->comm, accept->has_resp, accept->txn_id,
			     accept->cbobj_id, accept->op, accept->counts,
			     accept->argsize, accept->buf_len);

	if (accept->argsize != sizeof(union smcinvoke_arg))
		return -EINVAL;

	if (accept->has_resp) {
		txn = smci_get_txn_for_response(si, accept->txn_id);
		if (!txn)
			goto wait_request;

		errno = accept->result;
		if (!errno) {
			ret = smci_marshal_out_cb_req(txn, accept);
			if (ret)
				errno = ret;
		}

		txn->err = errno;

		if (smci_set_txn_state(txn, XST_PROCESSED)) {
			if (!errno)
				smci_release_txn_oo_unshared(txn);
		} else {
			complete(&txn->completion);
		}

		smci_put_txn(txn);

		if (errno && !accept->result)
			goto wait_request;
	}

wait_request:
	for (;;) {
		ret = smci_wait_for_pending_txn(si, &txn);
		if (ret)
			return ret;

		ret = smci_marshal_in_cb_req(txn, accept, si);
		if (ret) {
			txn->err = (ret == -EFAULT) ? -EFAULT : -EINVAL;
			if (!smci_set_txn_state(txn, XST_PROCESSED))
				complete(&txn->completion);

			if (txn->txn_id == 0) {
				smci_remove_txn_from_list(si, txn);
				smci_put_txn(txn);
				smci_put_txn(txn);
			} else {
				smci_put_txn(txn);
			}
			continue;
		}

		if (txn->txn_id == 0) {
			smci_remove_txn_from_list(si, txn);
			smci_put_txn(txn);
			smci_put_txn(txn);
			return 0;
		}

		smci_put_txn(txn);
		return 0;
	}
}

static long smci_server_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct smci_server *si = filp->private_data;
	long ret;

	switch (cmd) {
	case SMCINVOKE_IOCTL_ACCEPT_REQ: {
		struct smcinvoke_accept accept;

		if (_IOC_SIZE(cmd) != sizeof(accept))
			return -EINVAL;

		if (copy_from_user(&accept, (void __user *)arg,
				   sizeof(accept)))
			return -EFAULT;

		ret = smci_process_accept_req(si, &accept);
		if (ret == -ERESTARTSYS) {
			struct smcinvoke_accept __user *a =
				(struct smcinvoke_accept __user *)arg;

			if (put_user(0, &a->has_resp))
				return -EFAULT;
		} else if (!ret) {
			accept.has_resp = 0;
			if (copy_to_user((void __user *)arg, &accept,
					 sizeof(accept)))
				return -EFAULT;
		}
		break;
	}
	default:
		if (smci_log())
			pr_err("%s: server unhandled ioctl cmd=0x%x\n", current->comm, cmd);
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

static int smci_server_release(struct inode *inode, struct file *filp)
{
	struct smci_server *si = filp->private_data;
	struct smci_cb_txn *txn, *tmp;

	mutex_lock(&smci_mutex);
	si->dead = 1;

	list_for_each_entry_safe(txn, tmp, &si->cb_tx_list, node) {
		if (txn->processing == XST_PENDING ||
		    txn->processing == XST_PROCESSING) {
			if (!txn->txn_id) {
				if (txn->processing == XST_PENDING) {
					list_del_init(&txn->node);
					smci_txn_free(txn);
				}
			} else {
				complete(&txn->completion);
			}
		}
	}
	mutex_unlock(&smci_mutex);

	kref_put(&si->refcount, smci_server_destroy);

	return 0;
}

static const struct file_operations smci_server_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = smci_server_ioctl,
	.compat_ioctl = smci_server_ioctl,
	.release = smci_server_release,
};

static void smci_close_oo_fds(struct qcomtee_arg *u,
			      union smcinvoke_arg *u_args, u32 end)
{
	u32 i;

	for (i = 0; i < end; i++) {
		if (u[i].type != QCOMTEE_ARG_TYPE_OO || u[i].o)
			continue;
		if (u_args[i].o.fd < 0 || u_args[i].o.fd > INT_MAX)
			continue;
		close_fd((unsigned int)u_args[i].o.fd);
	}
}

static long smci_process_invoke_req(struct qcomtee_object *target,
				    unsigned int cmd, unsigned long arg)
{
	struct smcinvoke_cmd_req u_req;
	union smcinvoke_arg *u_args = NULL;
	struct qcomtee_arg *u = NULL;
	struct qcomtee_object_invoke_ctx *oic = NULL;
	u32 ib, ob, io, oo, total, i, seq = 0;
	bool dump_buf;
	int ret;

	if (_IOC_SIZE(cmd) != sizeof(u_req))
		return -EINVAL;

	if (copy_from_user(&u_req, (void __user *)arg, sizeof(u_req)))
		return -EFAULT;

	if (u_req.argsize != sizeof(union smcinvoke_arg))
		return -EINVAL;

	/*
	 * Match qcomtee_object_do_invoke() validation: transport uses the
	 * upper 16 op bits and RELEASE/RETAIN are reserved for the kernel.
	 */
	if (u_req.op & ~QCOMTEE_MSG_OBJECT_OP_MASK)
		return -EINVAL;
	if (u_req.op == QCOMTEE_MSG_OBJECT_OP_RELEASE ||
	    u_req.op == QCOMTEE_MSG_OBJECT_OP_RETAIN)
		return -EINVAL;

	pr_debug_ratelimited("%s: invoke %s op=%u counts=0x%x argsize=%u\n",
			     current->comm,
			     target == ROOT_QCOMTEE_OBJECT ? "root" :
			     qcomtee_object_name(target),
			     u_req.op, u_req.counts, u_req.argsize);

	if (target == ROOT_QCOMTEE_OBJECT) {
		if (u_req.op == SMCI_OP_notify_domain_change ||
		    u_req.op == SMCI_OP_adci_accept ||
		    u_req.op == SMCI_OP_adci_shutdown)
			return -EINVAL;

		if (u_req.op == SMCI_OP_register_creds &&
		    u_req.counts != SMCI_COUNTS_PACK(0, 0, 1, 1))
			return -EINVAL;
	}

	ib = SMCI_COUNTS_BI(u_req.counts);
	ob = SMCI_COUNTS_BO(u_req.counts);
	io = SMCI_COUNTS_IO(u_req.counts);
	oo = SMCI_COUNTS_OO(u_req.counts);
	total = ib + ob + io + oo;

	if (total > QCOMTEE_ARGS_MAX)
		return -EINVAL;

	if (total) {
		u_args = kcalloc(total, sizeof(*u_args), GFP_KERNEL);
		if (!u_args)
			return -ENOMEM;

		if (copy_from_user(u_args, u64_to_user_ptr(u_req.args),
				   total * sizeof(*u_args))) {
			ret = -EFAULT;
			goto out_free;
		}
	}

	if (target == ROOT_QCOMTEE_OBJECT &&
	    u_req.op == SMCI_OP_register_creds &&
	    u_args[0].o.fd == SMCI_USERSPACE_OBJ_NULL) {
		ret = -EINVAL;
		goto out_free;
	}

	u = kcalloc(total + 1, sizeof(*u), GFP_KERNEL);
	if (!u) {
		ret = -ENOMEM;
		goto out_free;
	}

	for (i = 0; i < total; i++) {
		if (i < ib) {
			u[i].type = QCOMTEE_ARG_TYPE_IB;
			u[i].flags = QCOMTEE_ARG_FLAGS_UADDR;
			u[i].b.uaddr = u64_to_user_ptr(u_args[i].b.addr);
			u[i].b.size = u_args[i].b.size;
		} else if (i < ib + ob) {
			u[i].type = QCOMTEE_ARG_TYPE_OB;
			u[i].flags = QCOMTEE_ARG_FLAGS_UADDR;
			u[i].b.uaddr = u64_to_user_ptr(u_args[i].b.addr);
			u[i].b.size = u_args[i].b.size;
		} else if (i < ib + ob + io) {
			u[i].type = QCOMTEE_ARG_TYPE_IO;
			ret = smci_obj_from_handle(&u_args[i].o, &u[i].o);
			if (ret) {
				if (smci_log())
					pr_err("%s: bad IO handle fd=%lld srv=%lld ret=%d\n",
						current->comm, u_args[i].o.fd,
						u_args[i].o.cb_server_fd, ret);
				goto out_cleanup_pre;
			}
		} else {
			u[i].type = QCOMTEE_ARG_TYPE_OO;
			u[i].o = NULL;
		}
	}
	u[total].type = QCOMTEE_ARG_TYPE_INV;

	if (qcomtee_debug_io) {
		pr_err("%s: IO-DUMP target=%s op=%u counts=0x%x total=%u\n",
		       current->comm,
		       target == ROOT_QCOMTEE_OBJECT ? "root" :
		       qcomtee_object_name(target),
		       u_req.op, u_req.counts, total);
		for (i = 0; i < total; i++) {
			struct qcomtee_arg *a = &u[i];

			if (a->type == QCOMTEE_ARG_TYPE_IB ||
			    a->type == QCOMTEE_ARG_TYPE_OB) {
				u8 tmp[32];
				size_t n = min_t(size_t, a->b.size, sizeof(tmp));

				memset(tmp, 0, sizeof(tmp));
				if (n && !copy_from_user(tmp, a->b.uaddr, n))
					pr_err("%s:   arg%u %s addr=0x%llx size=%zu data=%*phN\n",
					       current->comm, i,
					       a->type == QCOMTEE_ARG_TYPE_IB ? "IB" : "OB",
					       (u64)(uintptr_t)a->b.uaddr,
					       a->b.size, (int)n, tmp);
				else
					pr_err("%s:   arg%u %s addr=0x%llx size=%zu\n",
					       current->comm, i,
					       a->type == QCOMTEE_ARG_TYPE_IB ? "IB" : "OB",
					       (u64)(uintptr_t)a->b.uaddr,
					       a->b.size);
			} else if (a->type == QCOMTEE_ARG_TYPE_IO) {
				struct dma_buf *db = a->o ?
					qcomtee_mem_object_dma_buf(a->o) : NULL;

				pr_err("%s:   arg%u IO fd=%lld srv=%lld obj=%s type=%d db=%px\n",
				       current->comm, i, u_args[i].o.fd,
				       u_args[i].o.cb_server_fd,
				       a->o ? qcomtee_object_name(a->o) : "null",
				       a->o ? (int)typeof_qcomtee_object(a->o) : -1,
				       db);
			} else {
				pr_err("%s:   arg%u OO\n", current->comm, i);
			}
		}
	}

	dump_buf = debug_invoke && ib == 1 && ob == 1 && !io && !oo;
	if (dump_buf) {
		seq = atomic_inc_return(&smci_invoke_seq);
		pr_err("smci: INVOKE#%u comm=%s target=%s op=%u ib=%llu ob=%llu\n",
		       seq, current->comm,
		       target == ROOT_QCOMTEE_OBJECT ? "root" : qcomtee_object_name(target),
		       u_req.op, u_args[0].b.size, u_args[1].b.size);
		smci_dump_user_buf("IB", u_args[0].b.addr, u_args[0].b.size);
	}

	if (!READ_ONCE(qcomtee_global)) {
		ret = -ENODEV;
		goto out_cleanup_pre;
	}

	oic = qcomtee_object_invoke_ctx_alloc(qcomtee_global->ctx);
	if (!oic) {
		ret = -ENOMEM;
		goto out_cleanup_pre;
	}

	if (target != ROOT_QCOMTEE_OBJECT)
		qcomtee_object_get(target);

	u_req.result = QCOMTEE_MSG_ERROR_INVALID;
	ret = qcomtee_object_do_invoke_internal(oic, target, u_req.op, u,
						&u_req.result);

	if (target != ROOT_QCOMTEE_OBJECT)
		qcomtee_object_put(target);

	for (i = 0; i < total; i++) {
		if (u[i].type == QCOMTEE_ARG_TYPE_IO && u[i].o) {
			qcomtee_object_put(u[i].o);
			u[i].o = NULL;
		}
	}

	if (dump_buf) {
		pr_err("smci: RESULT#%u comm=%s ret=%d result=0x%x ob_used=%zu\n",
		       seq, current->comm, ret, (u32)u_req.result,
		       ret || u_req.result ? 0 : u[ib].b.size);
		if (!ret && !u_req.result)
			smci_dump_user_buf("OB", u_args[ib].b.addr,
					   u[ib].b.size);
	}

	if (ret)
		goto out_free_oic;

	if (!u_req.result) {
		for (i = 0; i < total; i++) {
			if (i < ib || i >= ib + ob)
				continue;
			u_args[i].b.size = u[i].b.size;
		}

		for (i = 0; i < total; i++) {
			if (u[i].type != QCOMTEE_ARG_TYPE_OO)
				continue;

			if (!u[i].o) {
				u_args[i].o.fd = SMCI_USERSPACE_OBJ_NULL;
				u_args[i].o.cb_server_fd = 0;
				u_args[i].o.reserved = 0;
				continue;
			}

			ret = smci_obj_to_handle(u[i].o, &u_args[i].o.fd,
						 NULL);
			if (ret) {
				u32 j;

				smci_close_oo_fds(u, u_args, i);
				for (j = i; j < total; j++) {
					if (u[j].type ==
					    QCOMTEE_ARG_TYPE_OO &&
					    u[j].o) {
						qcomtee_object_put(u[j].o);
						u[j].o = NULL;
					}
				}
				goto out_free_oic;
			}
			u_args[i].o.cb_server_fd = 0;
			u_args[i].o.reserved = 0;
			u[i].o = NULL;
		}

		if (total &&
		    copy_to_user(u64_to_user_ptr(u_req.args), u_args,
				 total * sizeof(*u_args))) {
			smci_close_oo_fds(u, u_args, total);
			ret = -EFAULT;
			goto out_free_oic;
		}
	}

	if (copy_to_user((void __user *)arg, &u_req, sizeof(u_req))) {
		smci_close_oo_fds(u, u_args, total);
		ret = -EFAULT;
		goto out_free_oic;
	}

	pr_debug_ratelimited("%s: invoke ret=%d result=0x%x\n",
			     current->comm, ret, (u32)u_req.result);

	ret = 0;

out_free_oic:
	kfree(oic);
out_free:
	kfree(u);
	kfree(u_args);
	return ret;

out_cleanup_pre:
	for (i = 0; i < total; i++) {
		if (u[i].type != QCOMTEE_ARG_TYPE_IO || !u[i].o)
			continue;
		if (typeof_qcomtee_object(u[i].o) ==
		    QCOMTEE_OBJECT_TYPE_CB)
			qcomtee_object_put(u[i].o);
		qcomtee_object_put(u[i].o);
		u[i].o = NULL;
	}
	goto out_free;
}

static long smci_qtee_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	struct qcomtee_object *object = filp->private_data;
	long ret;

	switch (cmd) {
	case SMCINVOKE_IOCTL_INVOKE_REQ:
		ret = smci_process_invoke_req(object, cmd, arg);
		break;
	default:
		if (smci_log())
			pr_err("%s: qtee unhandled ioctl cmd=0x%x\n", current->comm, cmd);
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

static int smci_qtee_release(struct inode *inode, struct file *filp)
{
	struct qcomtee_object *object = filp->private_data;

	qcomtee_object_put(object);

	return 0;
}

static const struct file_operations smci_qtee_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = smci_qtee_ioctl,
	.compat_ioctl = smci_qtee_ioctl,
	.release = smci_qtee_release,
};

static long smci_process_server_req(unsigned int cmd, unsigned long arg)
{
	struct smcinvoke_server req;
	struct smci_server *si;
	s64 fd;
	int ret;

	if (_IOC_SIZE(cmd) != sizeof(req))
		return -EINVAL;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	si = kzalloc_obj(*si);
	if (!si)
		return -ENOMEM;

	kref_init(&si->refcount);
	INIT_LIST_HEAD(&si->cb_tx_list);
	init_waitqueue_head(&si->Q);
	get_task_comm(si->comm, current);

	ret = smci_fd_alloc(si->comm, &smci_server_fops, si, &fd);
	if (ret) {
		kfree(si);
		return ret;
	}

	pr_debug_ratelimited("%s: server_req fd=%lld cb_buf_size=%llu\n",
			     current->comm, fd, req.cb_buf_size);

	return fd;
}

static long smci_process_log(unsigned int cmd, unsigned long arg)
{
	char buf[SMCINVOKE_LOG_BUF_SIZE];

	if (_IOC_SIZE(cmd) != SMCINVOKE_LOG_BUF_SIZE)
		return -EINVAL;

	if (copy_from_user(buf, (void __user *)arg, sizeof(buf)))
		return -EFAULT;
	buf[sizeof(buf) - 1] = '\0';

	pr_debug("log: %s\n", buf);

	return 0;
}

#ifdef CONFIG_YLP_W00_DEBUG
/*
 * Debug kernels force SELinux permissive.  Keep the vendor ABI usable for
 * Android TEE userspace clients (root, AID_SYSTEM, CAP_SYS_ADMIN) without
 * exposing it to arbitrary app UIDs while SELinux policy is not enforced.
 * Stable kernels rely on the normal SELinux policy for this device node.
 */
static bool smci_access_allowed(void)
{
	if (uid_eq(current_euid(), GLOBAL_ROOT_UID) ||
	    uid_eq(current_euid(), KUIDT_INIT(1000)) ||
	    in_group_p(KGIDT_INIT(1000)) ||
	    capable(CAP_SYS_ADMIN))
		return true;

	pr_warn_ratelimited("%s: denied /dev/smcinvoke open under permissive SELinux (uid=%u)\n",
			    current->comm,
			    from_kuid_munged(current_user_ns(),
					     current_euid()));
	return false;
}
#else
static inline bool smci_access_allowed(void)
{
	return true;
}
#endif

static int smci_root_open(struct inode *inode, struct file *filp)
{
	if (!smci_access_allowed())
		return -EACCES;

	pr_debug_ratelimited("%s: open /dev/smcinvoke\n", current->comm);
	filp->private_data = ROOT_QCOMTEE_OBJECT;

	return 0;
}

static long smci_root_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	switch (cmd) {
	case SMCINVOKE_IOCTL_INVOKE_REQ:
		return smci_process_invoke_req(ROOT_QCOMTEE_OBJECT, cmd, arg);
	case SMCINVOKE_IOCTL_SERVER_REQ:
		return smci_process_server_req(cmd, arg);
	case SMCINVOKE_IOCTL_LOG:
		return smci_process_log(cmd, arg);
	case SMCINVOKE_IOCTL_ACK_LOCAL_OBJ:
		/*
		 * Callback objects are tracked by the kernel without a separate
		 * userspace acknowledgement; report the missing vendor feature
		 * explicitly instead of treating it as a malformed ioctl.
		 */
		return -EOPNOTSUPP;
	default:
		if (smci_log())
			pr_err("%s: root unhandled ioctl cmd=0x%x\n", current->comm, cmd);
		return -ENOIOCTLCMD;
	}
}

static const struct file_operations smci_root_fops = {
	.owner = THIS_MODULE,
	.open = smci_root_open,
	.unlocked_ioctl = smci_root_ioctl,
	.compat_ioctl = smci_root_ioctl,
};

/*
 * Keep mode 0666 for vendor userspace/SELinux compatibility; debug builds
 * add the explicit open gate above because SELinux is permissive there.
 */
static struct miscdevice smci_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = SMCI_DEVICE_NAME,
	.fops = &smci_root_fops,
	.mode = 0666,
};
static bool smci_registered;

int qcomtee_smcinvoke_register(void)
{
	int ret;

	ret = misc_register(&smci_miscdev);
	if (ret)
		return ret;
	smci_registered = true;

#ifdef CONFIG_YLP_W00_DEBUG
	smci_proc_dir = proc_mkdir("qcomtee", NULL);
	if (smci_proc_dir)
		proc_create("kick", 0200, smci_proc_dir, &smci_kick_pops);
	else
		pr_err("smcinvoke: failed to create /proc/qcomtee\n");

	if (debug_reboot_secs)
		schedule_delayed_work(&smci_reboot_work,
				      msecs_to_jiffies(debug_reboot_secs * 1000));
#endif
	return 0;
}

void qcomtee_smcinvoke_unregister(void)
{
#ifdef CONFIG_YLP_W00_DEBUG
	cancel_delayed_work_sync(&smci_reboot_work);
	if (smci_proc_dir) {
		proc_remove(smci_proc_dir);
		smci_proc_dir = NULL;
	}
#endif
	if (smci_registered) {
		misc_deregister(&smci_miscdev);
		smci_registered = false;
	}
}

MODULE_IMPORT_NS("DMA_BUF");

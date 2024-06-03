// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for TI TPS6598x USB Power Delivery controller family
 *
 * Copyright (C) 2017, Intel Corporation
 * Author: Heikki Krogerus <heikki.krogerus@linux.intel.com>
 */

#include <linux/debugfs.h>
#include <linux/i2c.h>
#include <linux/acpi.h>
#include <linux/extcon.h>
#include <linux/extcon-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/interrupt.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#include "tps6598x.h"
#include "trace.h"

/* Register offsets */
#define TPS_REG_VID			0x00
#define TPS_REG_MODE			0x03
#define TPS_REG_CUSTOMER_USE		0x06
#define TPS_REG_CMD1			0x08
#define TPS_REG_DATA1			0x09
#define TPS_REG_VERSION			0x0F
#define TPS_REG_INT_EVENT1		0x14
#define TPS_REG_INT_EVENT2		0x15
#define TPS_REG_INT_MASK1		0x16
#define TPS_REG_INT_MASK2		0x17
#define TPS_REG_INT_CLEAR1		0x18
#define TPS_REG_INT_CLEAR2		0x19
#define TPS_REG_SYSTEM_POWER_STATE	0x20
#define TPS_REG_STATUS			0x1a
#define TPS_REG_SYSTEM_CONF		0x28
#define TPS_REG_CTRL_CONF		0x29
#define TPS_REG_ACTIVE_CONTRACT		0x34
#define TPS_REG_POWER_STATUS		0x3f
#define TPS_REG_RX_IDENTITY_SOP		0x48
#define TPS_REG_DATA_STATUS		0x5f

#define TPS_USB_500mA	  500000
#define TPS_TYPEC_1500mA 1500000
#define TPS_TYPEC_3000mA 3000000
#define TPS_USB_5V	 5000000

#define CC_INT_MASK			TPS_REG_INT_STATUS_UPDATE

/* TPS_REG_SYSTEM_CONF bits */
#define TPS_SYSCONF_PORTINFO(c)		((c) & 7)

enum {
	TPS_PORTINFO_SINK,
	TPS_PORTINFO_SINK_ACCESSORY,
	TPS_PORTINFO_DRP_UFP,
	TPS_PORTINFO_DRP_UFP_DRD,
	TPS_PORTINFO_DRP_DFP,
	TPS_PORTINFO_DRP_DFP_DRD,
	TPS_PORTINFO_SOURCE,
};

/* TPS_REG_RX_IDENTITY_SOP */
struct tps6598x_rx_identity_reg {
	u8 status;
	struct usb_pd_identity identity;
} __packed;

/* Standard Task return codes */
#define TPS_TASK_TIMEOUT		1
#define TPS_TASK_REJECTED		3

enum {
	TPS_MODE_APP,
	TPS_MODE_BOOT,
	TPS_MODE_BIST,
	TPS_MODE_DISC,
};

static const char *const modes[] = {
	[TPS_MODE_APP]	= "APP ",
	[TPS_MODE_BOOT]	= "BOOT",
	[TPS_MODE_BIST]	= "BIST",
	[TPS_MODE_DISC]	= "DISC",
};

/* Unrecognized commands will be replaced with "!CMD" */
#define INVALID_CMD(_cmd_)		(_cmd_ == 0x444d4321)

struct tps6598x {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* device lock */
	u8 i2c_protocol:1;

	struct typec_port *port;
	struct typec_partner *partner;
	struct usb_pd_identity partner_identity;
	struct usb_role_switch *role_sw;
	struct typec_capability typec_cap;

	struct power_supply *psy;
	struct power_supply_desc psy_desc;
	enum power_supply_usb_type usb_type;

	struct tps6598x_pdo terms;

	int wakeup;
	u32 data_status;
	u16 pwr_status;
	struct delayed_work	wq_poll;
	irq_handler_t irq_handler;
	bool dp;
	struct extcon_dev *extcon;
	struct extcon_dev *edev;
	struct notifier_block edev_notifier;
	struct work_struct edev_work;
#ifdef CONFIG_DEBUG_FS
	struct dentry *dev_dentry;
	struct dentry *customer_use_dentry;
	struct dentry *code_version_dentry;
#endif
};

static enum power_supply_property tps6598x_psy_props[] = {
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static enum power_supply_usb_type tps6598x_psy_usb_types[] = {
	POWER_SUPPLY_USB_TYPE_SDP,
	POWER_SUPPLY_USB_TYPE_DCP,
	POWER_SUPPLY_USB_TYPE_CDP,
	POWER_SUPPLY_USB_TYPE_C,
	POWER_SUPPLY_USB_TYPE_PD,
};

static const char *tps6598x_psy_name_prefix = "tps6598x-source-psy-";

/*
 * Max data bytes for Data1, Data2, and other registers. See ch 1.3.2:
 * https://www.ti.com/lit/ug/slvuan1a/slvuan1a.pdf
 */
#define TPS_MAX_LEN	64

static int
tps6598x_block_read(struct tps6598x *tps, u8 reg, void *val, size_t len)
{
	u8 data[TPS_MAX_LEN + 1];
	int ret;

	if (len + 1 > sizeof(data))
		return -EINVAL;

	if (!tps->i2c_protocol)
		return regmap_raw_read(tps->regmap, reg, val, len);

	ret = regmap_raw_read(tps->regmap, reg, data, len + 1);
	if (ret)
		return ret;

	if (data[0] < len)
		return -EIO;

	memcpy(val, &data[1], len);
	return 0;
}

static int tps6598x_block_write(struct tps6598x *tps, u8 reg,
				const void *val, size_t len)
{
	u8 data[TPS_MAX_LEN + 1];

	if (len + 1 > sizeof(data))
		return -EINVAL;

	if (!tps->i2c_protocol)
		return regmap_raw_write(tps->regmap, reg, val, len);

	data[0] = len;
	memcpy(&data[1], val, len);

	return regmap_raw_write(tps->regmap, reg, data, len + 1);
}

static inline int tps6598x_read8(struct tps6598x *tps, u8 reg, u8 *val)
{
	return tps6598x_block_read(tps, reg, val, sizeof(u8));
}

static inline int tps6598x_read16(struct tps6598x *tps, u8 reg, u16 *val)
{
	return tps6598x_block_read(tps, reg, val, sizeof(u16));
}

static inline int tps6598x_read32(struct tps6598x *tps, u8 reg, u32 *val)
{
	return tps6598x_block_read(tps, reg, val, sizeof(u32));
}

static inline int tps6598x_read64(struct tps6598x *tps, u8 reg, u64 *val)
{
	return tps6598x_block_read(tps, reg, val, sizeof(u64));
}

static inline int tps6598x_write64(struct tps6598x *tps, u8 reg, u64 val)
{
	return tps6598x_block_write(tps, reg, &val, sizeof(u64));
}

static inline int
tps6598x_write_4cc(struct tps6598x *tps, u8 reg, const char *val)
{
	return tps6598x_block_write(tps, reg, val, 4);
}

static int tps6598x_read_partner_identity(struct tps6598x *tps)
{
	struct tps6598x_rx_identity_reg id;
	int ret;

	ret = tps6598x_block_read(tps, TPS_REG_RX_IDENTITY_SOP,
				  &id, sizeof(id));
	if (ret)
		return ret;

	tps->partner_identity = id.identity;

	return 0;
}

static void tps6598x_set_data_role(struct tps6598x *tps,
				   enum typec_data_role role, bool connected)
{
	enum usb_role role_val;

	if (role == TYPEC_HOST)
		role_val = USB_ROLE_HOST;
	else
		role_val = USB_ROLE_DEVICE;

	if (!connected)
		role_val = USB_ROLE_NONE;

	usb_role_switch_set_role(tps->role_sw, role_val);
	typec_set_data_role(tps->port, role);
}

#ifdef CONFIG_DEBUG_FS
static struct dentry *rootdir;

static int tps6598x_debug_customer_use_show(struct seq_file *s, void *v)
{
	struct tps6598x *tps = (struct tps6598x *)s->private;
	u64 mode64;
	int ret;

	mutex_lock(&tps->lock);

	ret =  tps6598x_block_read(tps, TPS_REG_CUSTOMER_USE, &mode64, sizeof(mode64));
	if (!ret)
		seq_printf(s, "0x%016llx\n", mode64);

	mutex_unlock(&tps->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tps6598x_debug_customer_use);

static int tps6598x_debug_code_version_show(struct seq_file *s, void *v)
{
	struct tps6598x *tps = (struct tps6598x *)s->private;
	u8 version[4];
	int ret;

	mutex_lock(&tps->lock);

	ret =  tps6598x_block_read(tps, TPS_REG_VERSION, &version, sizeof(version));
	if (!ret)
		seq_printf(s, "%.2x%.2x.%.2x.%.2x\n",
			   version[3], version[2], version[1], version[0]);

	mutex_unlock(&tps->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tps6598x_debug_code_version);

static void tps6598x_debugfs_init(struct tps6598x *tps)
{
	struct dentry *dentry;

	if (!rootdir)
		rootdir = debugfs_create_dir("tps6598x", NULL);

	dentry = debugfs_create_dir(dev_name(tps->dev), rootdir);
	if (IS_ERR(dentry))
		return;
	tps->dev_dentry = dentry;

	dentry = debugfs_create_file("customer_use",
				     S_IFREG | 0444, tps->dev_dentry,
				     tps, &tps6598x_debug_customer_use_fops);
	if (IS_ERR(dentry))
		return;
	tps->customer_use_dentry = dentry;

	dentry = debugfs_create_file("code_version",
				     S_IFREG | 0444, tps->dev_dentry,
				     tps, &tps6598x_debug_code_version_fops);
	if (IS_ERR(dentry))
		return;
	tps->code_version_dentry = dentry;
}

static void tps6598x_debugfs_exit(struct tps6598x *tps)
{
	debugfs_remove(tps->customer_use_dentry);
	debugfs_remove(tps->code_version_dentry);
	debugfs_remove(tps->dev_dentry);
	debugfs_remove(rootdir);
	rootdir = NULL;
}

#else

static void tps6598x_debugfs_init(const struct tps6598x *tps) { }
static void tps6598x_debugfs_exit(const struct tps6598x *tps) { }

#endif

static int tps6598x_mask_reg(struct tps6598x *tps, int reg, u64 mask, bool set)
{
	u64 val;
	int ret;

	ret = tps6598x_read64(tps, reg, &val);
	if (ret < 0) {
		dev_err(tps->dev, "Reading reg 0x%x mask failed %d", reg, ret);
		return ret;
	}
	if (set)
		val |= mask;
	else
		val &= ~mask;
	ret = tps6598x_write64(tps, reg, val);
	if (ret < 0) {
		dev_err(tps->dev, "Writing reg 0x%x mask failed %d", reg, ret);
		return ret;
	}

	dev_dbg(tps->dev, "register mask updated %llx %llx", val, mask);

	return 0;
}

static int tps6598x_mask_cc_int(struct tps6598x *tps, bool disable)
{
	int ret;

	ret = tps6598x_mask_reg(tps, TPS_REG_INT_MASK1, CC_INT_MASK, !disable);
	ret |= tps6598x_mask_reg(tps, TPS_REG_INT_MASK2, CC_INT_MASK, !disable);

	if (ret < 0) {
		dev_err(tps->dev, "Writing interrupt mask failed %d", ret);
		return ret;
	}

	return 0;
}

static int tps6598x_connect(struct tps6598x *tps, u32 status)
{
	struct typec_partner_desc desc;
	enum typec_pwr_opmode mode;
	int ret;

	if (tps->partner)
		return 0;

	mode = TPS_POWER_STATUS_PWROPMODE(tps->pwr_status);

	desc.usb_pd = mode == TYPEC_PWR_MODE_PD;
	desc.accessory = TYPEC_ACCESSORY_NONE; /* XXX: handle accessories */
	desc.identity = NULL;

	if (desc.usb_pd) {
		ret = tps6598x_read_partner_identity(tps);
		if (ret)
			return ret;
		desc.identity = &tps->partner_identity;
	}

	typec_set_pwr_opmode(tps->port, mode);
	typec_set_pwr_role(tps->port, TPS_STATUS_TO_TYPEC_PORTROLE(status));
	typec_set_vconn_role(tps->port, TPS_STATUS_TO_TYPEC_VCONN(status));
	if (TPS_STATUS_TO_UPSIDE_DOWN(status))
		typec_set_orientation(tps->port, TYPEC_ORIENTATION_REVERSE);
	else
		typec_set_orientation(tps->port, TYPEC_ORIENTATION_NORMAL);
	typec_set_mode(tps->port, TYPEC_STATE_USB);
	extcon_set_state_sync(tps->edev, EXTCON_USB, true);
	tps6598x_set_data_role(tps, TPS_STATUS_TO_TYPEC_DATAROLE(status), true);

	tps->partner = typec_register_partner(tps->port, &desc);
	if (IS_ERR(tps->partner))
		return PTR_ERR(tps->partner);

	if (desc.identity)
		typec_partner_set_identity(tps->partner);

	tps6598x_mask_cc_int(tps, false);

	power_supply_changed(tps->psy);

	return 0;
}

static int
tps6598x_update_data_status(struct tps6598x *tps, u32 status)
{
	bool dp;

	tps6598x_set_data_role(tps, TPS_STATUS_TO_TYPEC_DATAROLE(status),
			       !!(tps->data_status & TPS_DATA_STATUS_DATA_CONNECTION));
	trace_tps6598x_data_status(tps->data_status);

	dp = !!(tps->data_status & TPS_DATA_STATUS_DP_CONNECTION);
	if (tps->dp != dp) {
		tps->dp = dp;
		extcon_set_state_sync(tps->extcon, EXTCON_DISP_DP, tps->dp);
		extcon_sync(tps->extcon, EXTCON_DISP_DP);
	}
	return 0;
}

static void tps6598x_disconnect(struct tps6598x *tps, u32 status)
{
	if (!IS_ERR(tps->partner))
		typec_unregister_partner(tps->partner);
	tps->partner = NULL;
	typec_set_pwr_opmode(tps->port, TYPEC_PWR_MODE_USB);
	typec_set_pwr_role(tps->port, TPS_STATUS_TO_TYPEC_PORTROLE(status));
	typec_set_vconn_role(tps->port, TPS_STATUS_TO_TYPEC_VCONN(status));
	typec_set_orientation(tps->port, TYPEC_ORIENTATION_NONE);
	typec_set_mode(tps->port, TYPEC_STATE_SAFE);
	tps6598x_set_data_role(tps, TPS_STATUS_TO_TYPEC_DATAROLE(status), false);
	extcon_set_state_sync(tps->edev, EXTCON_USB, false);

	memset(&tps->terms, 0, sizeof(struct tps6598x_pdo));

	tps6598x_mask_cc_int(tps, true);
	power_supply_changed(tps->psy);
}

static int tps6598x_exec_cmd(struct tps6598x *tps, const char *cmd,
			     size_t in_len, u8 *in_data,
			     size_t out_len, u8 *out_data)
{
	unsigned long timeout;
	u32 val;
	int ret;

	ret = tps6598x_read32(tps, TPS_REG_CMD1, &val);
	if (ret)
		return ret;
	if (val && !INVALID_CMD(val))
		return -EBUSY;

	if (in_len) {
		ret = tps6598x_block_write(tps, TPS_REG_DATA1,
					   in_data, in_len);
		if (ret)
			return ret;
	}

	ret = tps6598x_write_4cc(tps, TPS_REG_CMD1, cmd);
	if (ret < 0)
		return ret;

	/* XXX: Using 1s for now, but it may not be enough for every command. */
	timeout = jiffies + msecs_to_jiffies(1000);

	do {
		ret = tps6598x_read32(tps, TPS_REG_CMD1, &val);
		if (ret)
			return ret;
		if (INVALID_CMD(val))
			return -EINVAL;

		if (time_is_before_jiffies(timeout))
			return -ETIMEDOUT;
	} while (val);

	if (out_len) {
		ret = tps6598x_block_read(tps, TPS_REG_DATA1,
					  out_data, out_len);
		if (ret)
			return ret;
		val = out_data[0];
	} else {
		ret = tps6598x_block_read(tps, TPS_REG_DATA1, &val, sizeof(u8));
		if (ret)
			return ret;
	}

	switch (val) {
	case TPS_TASK_TIMEOUT:
		return -ETIMEDOUT;
	case TPS_TASK_REJECTED:
		return -EPERM;
	default:
		break;
	}

	return 0;
}

static int tps6598x_dr_set(struct typec_port *port, enum typec_data_role role)
{
	const char *cmd = (role == TYPEC_DEVICE) ? "SWUF" : "SWDF";
	struct tps6598x *tps = typec_get_drvdata(port);
	u32 status;
	int ret;

	mutex_lock(&tps->lock);

	ret = tps6598x_exec_cmd(tps, cmd, 0, NULL, 0, NULL);
	if (ret)
		goto out_unlock;

	ret = tps6598x_read32(tps, TPS_REG_STATUS, &status);
	if (ret)
		goto out_unlock;

	if (role != TPS_STATUS_TO_TYPEC_DATAROLE(status)) {
		ret = -EPROTO;
		goto out_unlock;
	}

out_unlock:
	mutex_unlock(&tps->lock);

	return ret;
}

static int tps6598x_pr_set(struct typec_port *port, enum typec_role role)
{
	const char *cmd = (role == TYPEC_SINK) ? "SWSk" : "SWSr";
	struct tps6598x *tps = typec_get_drvdata(port);
	u32 status;
	int ret;

	mutex_lock(&tps->lock);

	ret = tps6598x_exec_cmd(tps, cmd, 0, NULL, 0, NULL);
	if (ret)
		goto out_unlock;

	ret = tps6598x_read32(tps, TPS_REG_STATUS, &status);
	if (ret)
		goto out_unlock;

	if (role != TPS_STATUS_TO_TYPEC_PORTROLE(status)) {
		ret = -EPROTO;
		goto out_unlock;
	}

	typec_set_pwr_role(tps->port, role);

out_unlock:
	mutex_unlock(&tps->lock);

	return ret;
}

static const struct typec_operations tps6598x_ops = {
	.dr_set = tps6598x_dr_set,
	.pr_set = tps6598x_pr_set,
};

static bool tps6598x_read_status(struct tps6598x *tps, u32 *status)
{
	int ret;

	ret = tps6598x_read32(tps, TPS_REG_STATUS, status);
	if (ret) {
		dev_err(tps->dev, "%s: failed to read status\n", __func__);
		return false;
	}
	trace_tps6598x_status(*status);

	return true;
}

static bool tps6598x_read_data_status(struct tps6598x *tps)
{
	u32 data_status;
	int ret;

	ret = tps6598x_read32(tps, TPS_REG_DATA_STATUS, &data_status);
	if (ret < 0) {
		dev_err(tps->dev, "failed to read data status: %d\n", ret);
		return false;
	}
	tps->data_status = data_status;
	trace_tps6598x_data_status(data_status);

	return true;
}

static bool tps6598x_read_power_status(struct tps6598x *tps)
{
	u16 pwr_status;
	int ret;

	ret = tps6598x_read16(tps, TPS_REG_POWER_STATUS, &pwr_status);
	if (ret < 0) {
		dev_err(tps->dev, "failed to read power status: %d\n", ret);
		return false;
	}
	tps->pwr_status = pwr_status;
	trace_tps6598x_power_status(pwr_status);

	return true;
}

static void tps6598x_handle_plug_event(struct tps6598x *tps, u32 status)
{
	int ret;

	if (status & TPS_STATUS_PLUG_PRESENT) {
		ret = tps6598x_connect(tps, status);
		if (ret)
			dev_err(tps->dev, "failed to register partner\n");
	} else {
		tps6598x_disconnect(tps, status);
	}
}

static irqreturn_t cd321x_interrupt(int irq, void *data)
{
	struct tps6598x *tps = data;
	u64 event = 0;
	u32 status;
	int ret;

	mutex_lock(&tps->lock);

	ret = tps6598x_read64(tps, TPS_REG_INT_EVENT1, &event);
	if (ret) {
		dev_err(tps->dev, "%s: failed to read events\n", __func__);
		goto err_unlock;
	}
	trace_cd321x_irq(event);

	if (!event)
		goto err_unlock;

	if (!tps6598x_read_status(tps, &status))
		goto err_clear_ints;

	if (event & APPLE_CD_REG_INT_POWER_STATUS_UPDATE)
		if (!tps6598x_read_power_status(tps))
			goto err_clear_ints;

	if (event & APPLE_CD_REG_INT_DATA_STATUS_UPDATE)
		if (!tps6598x_read_data_status(tps))
			goto err_clear_ints;

	/* Handle plug insert or removal */
	if (event & APPLE_CD_REG_INT_PLUG_EVENT)
		tps6598x_handle_plug_event(tps, status);

err_clear_ints:
	tps6598x_write64(tps, TPS_REG_INT_CLEAR1, event);

err_unlock:
	mutex_unlock(&tps->lock);

	if (event)
		return IRQ_HANDLED;
	return IRQ_NONE;
}

static int tps6598x_get_active_pd_contract(struct tps6598x *tps)
{
	u64 contract;
	int type;
	int max_power;
	int ret = 0;

	ret = tps6598x_block_read(tps, TPS_REG_ACTIVE_CONTRACT, &contract, 6);
	if (ret)
		return ret;

	contract &= 0xFFFFFFFFFFFF;
	type = TPS_PDO_CONTRACT_TYPE(contract);
	memset(&tps->terms, 0, sizeof(struct tps6598x_pdo));

	/* If there's no PD it decodes to all 0 */
	switch (type) {
	case TPS_PDO_CONTRACT_FIXED:
		tps->terms.max_voltage = TPS_PDO_FIXED_CONTRACT_VOLTAGE(contract);
		tps->terms.max_current = TPS_PDO_FIXED_CONTRACT_MAX_CURRENT(contract);
		break;
	case TPS_PDO_CONTRACT_BATTERY:
		tps->terms.max_voltage = TPS_PDO_BAT_CONTRACT_MAX_VOLTAGE(contract);
		max_power = TPS_PDO_BAT_CONTRACT_MAX_POWER(contract);
		tps->terms.max_current = 1000 * 1000 * max_power / tps->terms.max_voltage;
		break;
	case TPS_PDO_CONTRACT_VARIABLE:
		tps->terms.max_voltage = TPS_PDO_VAR_CONTRACT_MAX_VOLTAGE(contract);
		tps->terms.max_current = TPS_PDO_VAR_CONTRACT_MAX_CURRENT(contract);
		break;
	default:
		dev_warn(tps->dev, "Unknown contract type: %d\n", type);
		return -EINVAL;
	}

	tps->terms.pdo = contract;
	trace_tps6598x_pdo(&tps->terms);

	return 0;
}

static irqreturn_t tps6598x_interrupt(int irq, void *data)
{
	int intev_len = TPS_65981_2_6_INTEVENT_LEN;
	struct tps6598x *tps = data;
	u64 event1[2] = { };
	u64 event2[2] = { };
	u32 version;
	u32 status;
	bool psy_changed = false;
	int ret;
	u64 mask;

	mutex_lock(&tps->lock);

	ret = tps6598x_read32(tps, TPS_REG_VERSION, &version);
	if (ret)
		dev_warn(tps->dev, "%s: failed to read version (%d)\n",
			 __func__, ret);

	if (TPS_VERSION_HW_VERSION(version) == TPS_VERSION_HW_65987_8_DH ||
	    TPS_VERSION_HW_VERSION(version) == TPS_VERSION_HW_65987_8_DK)
		intev_len = TPS_65987_8_INTEVENT_LEN;

	ret = tps6598x_block_read(tps, TPS_REG_INT_EVENT1, event1, intev_len);

	ret = tps6598x_block_read(tps, TPS_REG_INT_EVENT1, event1, intev_len);
	if (ret) {
		dev_err(tps->dev, "%s: failed to read event1\n", __func__);
		goto err_unlock;
	}
	ret = tps6598x_block_read(tps, TPS_REG_INT_EVENT2, event2, intev_len);
	if (ret) {
		dev_err(tps->dev, "%s: failed to read event2\n", __func__);
		goto err_unlock;
	}
	trace_tps6598x_irq(event1[0], event2[0]);

	if (!(event1[0] | event1[1] | event2[0] | event2[1]))
		goto err_unlock;

	if (!tps6598x_read_status(tps, &status))
		goto err_clear_ints;

	/*
	 * In practice it seems like pwr_status can change also if the
	 * TPS_REG_INT_PP_SWITCH_CHANGED bit is set, so we interpret
	 * either of the TPS_REG_INT_POWER_STATUS_UPDATE or
	 * TPS_REG_INT_PP_SWITCH_CHANGED bits being set as a possible
	 * power status change.
	 */
	if ((event1[0] | event2[0]) & (TPS_REG_INT_POWER_STATUS_UPDATE | TPS_REG_INT_PP_SWITCH_CHANGED)) {
		if (!tps6598x_read_power_status(tps))
			goto err_clear_ints;

		psy_changed = true;
	}

	if ((event1[0] | event2[0]) & TPS_REG_INT_DATA_STATUS_UPDATE) {
		if (!tps6598x_read_data_status(tps))
			goto err_clear_ints;

		tps6598x_update_data_status(tps, status);
	}

	if ((event1[0] | event2[0]) & TPS_REG_INT_NEW_CONTRACT_AS_CONSUMER) {
		if (tps6598x_get_active_pd_contract(tps) < 0) {
			dev_err(tps->dev, "failed to read pd contract: %d\n", ret);
			goto err_clear_ints;
		}
		psy_changed = true;
	}

	/* Handle plug insert or removal */
	if ((event1[0] | event2[0]) & TPS_REG_INT_PLUG_EVENT)
		tps6598x_handle_plug_event(tps, status);

	if ((event1[0] | event2[0]) & TPS_REG_INT_HARD_RESET) {
		memset(&tps->terms, 0, sizeof(struct tps6598x_pdo));
		psy_changed = true;
	}

	if ((event1[0] | event2[0]) & TPS_REG_INT_STATUS_UPDATE) {
		ret = tps6598x_read64(tps, TPS_REG_INT_MASK1, &mask);
		if (ret < 0)
			dev_err( tps->dev, "Reading interrupt mask failed");
		dev_dbg(tps->dev, "Status update: %x %llx", status, mask);
		if (!(mask & TPS_REG_INT_STATUS_UPDATE))
			dev_err( tps->dev, "The interrupt is masked , how did it fire ?? %llx", mask);

		if (!(status & TPS_STATUS_PLUG_PRESENT) ||
		    ((TPS_STATUS_CONN_STATE(status) != TPS_STATUS_CONN_STATE_CONN_NO_R_A) &&
		    (TPS_STATUS_CONN_STATE(status) != TPS_STATUS_CONN_STATE_CONN_WITH_R_A))) {
			/* the status update register can fire even when masked so try
			   and mask it again */
			ret = tps6598x_mask_cc_int(tps, true);
			if (ret < 0)
				dev_err( tps->dev, "Writing interrupt mask failed");
			else
				dev_dbg( tps->dev, "interrupt mask updated %llx", mask);
		}
	}

err_clear_ints:
	tps6598x_block_write(tps, TPS_REG_INT_CLEAR1, event1, intev_len);
	tps6598x_block_write(tps, TPS_REG_INT_CLEAR2, event2, intev_len);

err_unlock:
	mutex_unlock(&tps->lock);

	if (psy_changed)
		power_supply_changed(tps->psy);

	if (event1[0] | event1[1] | event2[0] | event2[1])
		return IRQ_HANDLED;

	return IRQ_NONE;
}

/* Time interval for Polling */
#define POLL_INTERVAL	500 /* msecs */
static void tps6598x_poll_work(struct work_struct *work)
{
	struct tps6598x *tps = container_of(to_delayed_work(work),
					    struct tps6598x, wq_poll);

	tps->irq_handler(0, tps);
	queue_delayed_work(system_power_efficient_wq,
			   &tps->wq_poll, msecs_to_jiffies(POLL_INTERVAL));
}

static int tps6598x_check_mode(struct tps6598x *tps)
{
	char mode[5] = { };
	int ret;

	ret = tps6598x_read32(tps, TPS_REG_MODE, (void *)mode);
	if (ret)
		return ret;

	switch (match_string(modes, ARRAY_SIZE(modes), mode)) {
	case TPS_MODE_APP:
		return 0;
	case TPS_MODE_BOOT:
		dev_warn(tps->dev, "dead-battery condition\n");
		return 0;
	case TPS_MODE_BIST:
	case TPS_MODE_DISC:
	default:
		dev_err(tps->dev, "controller in unsupported mode \"%s\"\n",
			mode);
		break;
	}

	return -ENODEV;
}

static const struct regmap_config tps6598x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x7F,
};

static int tps6598x_psy_get_online(struct tps6598x *tps,
				   union power_supply_propval *val)
{
	if (TPS_POWER_STATUS_CONNECTION(tps->pwr_status) &&
	    TPS_POWER_STATUS_SOURCESINK(tps->pwr_status)) {
		val->intval = 1;
	} else {
		val->intval = 0;
	}

	return 0;
}

static int tps6598x_psy_get_max_current(struct tps6598x *tps,
					union power_supply_propval *val)
{
	enum typec_pwr_opmode mode;

	mode = TPS_POWER_STATUS_PWROPMODE(tps->pwr_status);
	switch (mode) {
	case TYPEC_PWR_MODE_1_5A:
		val->intval = TPS_TYPEC_1500mA;
		break;
	case TYPEC_PWR_MODE_3_0A:
		val->intval = TPS_TYPEC_3000mA;
		break;
	case TYPEC_PWR_MODE_PD:
		val->intval = tps->terms.max_current ?: TPS_USB_500mA;
		break;
	default:
	case TYPEC_PWR_MODE_USB:
		if (extcon_get_state(tps->edev, EXTCON_CHG_USB_DCP) > 0)
			val->intval = TPS_TYPEC_1500mA;
		else if (extcon_get_state(tps->edev, EXTCON_CHG_USB_CDP) > 0)
			val->intval = TPS_TYPEC_1500mA;
		else
			val->intval = TPS_USB_500mA;
	}
	return 0;
}

static int tps6598x_psy_get_max_voltage(struct tps6598x *tps,
					union power_supply_propval *val)
{
	enum typec_pwr_opmode mode;

	mode = TPS_POWER_STATUS_PWROPMODE(tps->pwr_status);
	switch (mode) {
	case TYPEC_PWR_MODE_PD:
		val->intval = tps->terms.max_voltage ?: TPS_USB_5V;
		break;
	default:
	case TYPEC_PWR_MODE_1_5A:
	case TYPEC_PWR_MODE_3_0A:
	case TYPEC_PWR_MODE_USB:
		val->intval = TPS_USB_5V;
	}
	return 0;
}

static int tps6598x_psy_get_prop(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct tps6598x *tps = power_supply_get_drvdata(psy);
	enum typec_pwr_opmode mode = TPS_POWER_STATUS_PWROPMODE(tps->pwr_status);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (mode == TYPEC_PWR_MODE_PD)
			val->intval = POWER_SUPPLY_USB_TYPE_PD;
		else if (mode == TYPEC_PWR_MODE_1_5A || mode == TYPEC_PWR_MODE_3_0A)
			val->intval = POWER_SUPPLY_USB_TYPE_C;
		else if (extcon_get_state(tps->edev, EXTCON_CHG_USB_DCP) > 0)
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
		else if (extcon_get_state(tps->edev, EXTCON_CHG_USB_CDP) > 0)
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
		else if (extcon_get_state(tps->edev, EXTCON_CHG_USB_SDP) > 0)
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		else
			return -ENODATA;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = tps6598x_psy_get_online(tps, val);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = !!tps->partner;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = tps6598x_psy_get_max_current(tps, val);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = tps6598x_psy_get_max_voltage(tps, val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int cd321x_switch_power_state(struct tps6598x *tps, u8 target_state)
{
	u8 state;
	int ret;

	ret = tps6598x_read8(tps, TPS_REG_SYSTEM_POWER_STATE, &state);
	if (ret)
		return ret;

	if (state == target_state)
		return 0;

	ret = tps6598x_exec_cmd(tps, "SSPS", sizeof(u8), &target_state, 0, NULL);
	if (ret)
		return ret;

	ret = tps6598x_read8(tps, TPS_REG_SYSTEM_POWER_STATE, &state);
	if (ret)
		return ret;

	if (state != target_state)
		return -EINVAL;

	return 0;
}

static int devm_tps6598_psy_register(struct tps6598x *tps)
{
	struct power_supply_config psy_cfg = {};
	const char *port_dev_name = dev_name(tps->dev);
	char *psy_name;

	psy_cfg.drv_data = tps;
	psy_cfg.fwnode = dev_fwnode(tps->dev);

	psy_name = devm_kasprintf(tps->dev, GFP_KERNEL, "%s%s", tps6598x_psy_name_prefix,
				  port_dev_name);
	if (!psy_name)
		return -ENOMEM;

	tps->psy_desc.name = psy_name;
	tps->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	tps->psy_desc.usb_types = tps6598x_psy_usb_types;
	tps->psy_desc.num_usb_types = ARRAY_SIZE(tps6598x_psy_usb_types);
	tps->psy_desc.properties = tps6598x_psy_props;
	tps->psy_desc.num_properties = ARRAY_SIZE(tps6598x_psy_props);
	tps->psy_desc.get_property = tps6598x_psy_get_prop;

	tps->usb_type = POWER_SUPPLY_USB_TYPE_C;

	tps->psy = devm_power_supply_register(tps->dev, &tps->psy_desc,
					       &psy_cfg);
	return PTR_ERR_OR_ZERO(tps->psy);
}

static const unsigned int tps6598x_extcon_cable[] = {
	EXTCON_DISP_DP,
	EXTCON_NONE,
};

static void tps6598x_extcon_notify_worker(struct work_struct *work)
{
	struct tps6598x *tps =
		container_of(work, struct tps6598x, edev_work);
	power_supply_changed(tps->psy);
}

static int tps6598x_extcon_notify(struct notifier_block *nb,
				  unsigned long event, void *param)
{
	struct tps6598x *tps =
		container_of(nb, struct tps6598x, edev_notifier);
	schedule_work(&tps->edev_work);
	return NOTIFY_OK;
}

static int tps6598x_probe(struct i2c_client *client)
{
	irq_handler_t irq_handler = tps6598x_interrupt;
	struct device_node *np = client->dev.of_node;
	struct typec_capability typec_cap = { };
	struct tps6598x *tps;
	struct fwnode_handle *fwnode;
	u32 status;
	u32 conf;
	u32 vid;
	int ret;
	u64 mask1;

	tps = devm_kzalloc(&client->dev, sizeof(*tps), GFP_KERNEL);
	if (!tps)
		return -ENOMEM;

	mutex_init(&tps->lock);
	tps->dev = &client->dev;

	tps->regmap = devm_regmap_init_i2c(client, &tps6598x_regmap_config);
	if (IS_ERR(tps->regmap))
		return PTR_ERR(tps->regmap);

	ret = tps6598x_read32(tps, TPS_REG_VID, &vid);
	if (ret < 0 || !vid)
		return -ENODEV;

	/*
	 * Checking can the adapter handle SMBus protocol. If it can not, the
	 * driver needs to take care of block reads separately.
	 */
	if (i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		tps->i2c_protocol = true;

	if (np && of_device_is_compatible(np, "apple,cd321x")) {
		/* Switch CD321X chips to the correct system power state */
		ret = cd321x_switch_power_state(tps, TPS_SYSTEM_POWER_STATE_S0);
		if (ret)
			return ret;

		/* CD321X chips have all interrupts masked initially */
		mask1 = APPLE_CD_REG_INT_POWER_STATUS_UPDATE |
			APPLE_CD_REG_INT_DATA_STATUS_UPDATE |
			APPLE_CD_REG_INT_PLUG_EVENT;

		irq_handler = cd321x_interrupt;
	} else {
		/* Enable interrupts used by this driver */
		mask1 = TPS_REG_INT_POWER_STATUS_UPDATE |
			TPS_REG_INT_DATA_STATUS_UPDATE |
			TPS_REG_INT_PLUG_EVENT |
			TPS_REG_INT_PP_SWITCH_CHANGED |
			TPS_REG_INT_NEW_CONTRACT_AS_CONSUMER |
			TPS_REG_INT_HARD_RESET |
			TPS_REG_INT_STATUS_UPDATE;
	}

	tps->irq_handler = irq_handler;
	/* Make sure the controller has application firmware running */
	ret = tps6598x_check_mode(tps);
	if (ret)
		return ret;

	ret = tps6598x_write64(tps, TPS_REG_INT_MASK1, mask1);
	if (ret)
		return ret;

	ret = tps6598x_read32(tps, TPS_REG_STATUS, &status);
	if (ret < 0)
		goto err_clear_mask;
	trace_tps6598x_status(status);

	ret = tps6598x_read32(tps, TPS_REG_SYSTEM_CONF, &conf);
	if (ret < 0)
		goto err_clear_mask;

	/*
	 * This fwnode has a "compatible" property, but is never populated as a
	 * struct device. Instead we simply parse it to read the properties.
	 * This breaks fw_devlink=on. To maintain backward compatibility
	 * with existing DT files, we work around this by deleting any
	 * fwnode_links to/from this fwnode.
	 */
	fwnode = device_get_named_child_node(&client->dev, "connector");
	if (fwnode)
		fw_devlink_purge_absent_suppliers(fwnode);

	tps->role_sw = fwnode_usb_role_switch_get(fwnode);
	if (IS_ERR(tps->role_sw)) {
		ret = PTR_ERR(tps->role_sw);
		goto err_fwnode_put;
	}

	typec_cap.revision = USB_TYPEC_REV_1_2;
	typec_cap.pd_revision = 0x200;
	typec_cap.prefer_role = TYPEC_NO_PREFERRED_ROLE;
	typec_cap.driver_data = tps;
	typec_cap.ops = &tps6598x_ops;
	typec_cap.fwnode = fwnode;

	switch (TPS_SYSCONF_PORTINFO(conf)) {
	case TPS_PORTINFO_SINK_ACCESSORY:
	case TPS_PORTINFO_SINK:
		typec_cap.type = TYPEC_PORT_SNK;
		typec_cap.data = TYPEC_PORT_UFP;
		break;
	case TPS_PORTINFO_DRP_UFP_DRD:
	case TPS_PORTINFO_DRP_DFP_DRD:
		typec_cap.type = TYPEC_PORT_DRP;
		typec_cap.data = TYPEC_PORT_DRD;
		break;
	case TPS_PORTINFO_DRP_UFP:
		typec_cap.type = TYPEC_PORT_DRP;
		typec_cap.data = TYPEC_PORT_UFP;
		break;
	case TPS_PORTINFO_DRP_DFP:
		typec_cap.type = TYPEC_PORT_DRP;
		typec_cap.data = TYPEC_PORT_DFP;
		break;
	case TPS_PORTINFO_SOURCE:
		typec_cap.type = TYPEC_PORT_SRC;
		typec_cap.data = TYPEC_PORT_DFP;
		break;
	default:
		ret = -ENODEV;
		goto err_role_put;
	}

	ret = devm_tps6598_psy_register(tps);
	if (ret)
		goto err_role_put;

	tps->port = typec_register_port(&client->dev, &typec_cap);
	if (IS_ERR(tps->port)) {
		ret = PTR_ERR(tps->port);
		goto err_role_put;
	}

	tps->extcon = devm_extcon_dev_allocate(tps->dev, tps6598x_extcon_cable);
	if (IS_ERR(tps->extcon)) {
		dev_err(tps->dev, "failed to allocate memory for extcon\n");
		ret = PTR_ERR(tps->extcon);
		goto err_role_put;
	}

	/* Register extcon device */
	ret = devm_extcon_dev_register(tps->dev, tps->extcon);
	if (ret) {
		dev_err(tps->dev, "failed to register extcon device: %d\n", ret);
		goto err_role_put;
	}

	/* set initial state */
	extcon_set_state_sync(tps->extcon, EXTCON_DISP_DP, false);

	tps->edev = extcon_get_edev_by_phandle(tps->dev, 0);
	extcon_set_state_sync(tps->edev, EXTCON_USB, false);

	if (!IS_ERR(tps->edev)) {
		INIT_WORK(&tps->edev_work, tps6598x_extcon_notify_worker);
		tps->edev_notifier.notifier_call = tps6598x_extcon_notify;

		ret = devm_extcon_register_notifier_all(tps->dev, tps->edev,
							&tps->edev_notifier);
		if (ret)
			dev_err(tps->dev, "register extcon notifier failed\n");
	}

	if (status & TPS_STATUS_PLUG_PRESENT) {
		ret = tps6598x_read16(tps, TPS_REG_POWER_STATUS, &tps->pwr_status);
		if (ret < 0) {
			dev_err(tps->dev, "failed to read power status: %d\n", ret);
			goto err_unregister_port;
		}
		ret = tps6598x_connect(tps, status);
		if (ret)
			dev_err(&client->dev, "failed to register partner\n");

		if ((TPS_POWER_STATUS_PWROPMODE(tps->pwr_status) == TYPEC_PWR_MODE_PD) &&
		    (!(status & TPS_STATUS_PORTROLE))) {
			ret = tps6598x_get_active_pd_contract(tps);
			if (ret)
				dev_err(tps->dev, "failed to read pd contract: %d\n", ret);
		}
	} else {
		tps6598x_mask_cc_int(tps, true);
	}

	if (client->irq) {
		ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
						irq_handler,
						IRQF_SHARED | IRQF_ONESHOT,
						dev_name(&client->dev), tps);
	} else {
		dev_warn(tps->dev, "Unable to find the interrupt, switching to polling\n");
		INIT_DELAYED_WORK(&tps->wq_poll, tps6598x_poll_work);
		queue_delayed_work(system_power_efficient_wq, &tps->wq_poll,
				   msecs_to_jiffies(POLL_INTERVAL));
	}

	if (ret)
		goto err_disconnect;

	i2c_set_clientdata(client, tps);

	fwnode_handle_put(fwnode);

	tps->wakeup = device_property_read_bool(tps->dev, "wakeup-source");
	if (tps->wakeup && client->irq) {
		device_init_wakeup(&client->dev, true);
		enable_irq_wake(client->irq);
	}

	tps6598x_debugfs_init(tps);

	return 0;

err_disconnect:
	tps6598x_disconnect(tps, 0);
err_unregister_port:
	typec_unregister_port(tps->port);
err_role_put:
	usb_role_switch_put(tps->role_sw);
err_fwnode_put:
	fwnode_handle_put(fwnode);
err_clear_mask:
	tps6598x_write64(tps, TPS_REG_INT_MASK1, 0);
	return ret;
}

static void tps6598x_remove(struct i2c_client *client)
{
	struct tps6598x *tps = i2c_get_clientdata(client);

	if (!client->irq)
		cancel_delayed_work_sync(&tps->wq_poll);

	tps6598x_debugfs_exit(tps);
	tps6598x_disconnect(tps, 0);
	typec_unregister_port(tps->port);
	usb_role_switch_put(tps->role_sw);
}

static int __maybe_unused tps6598x_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct tps6598x *tps = i2c_get_clientdata(client);

	if (tps->wakeup) {
		disable_irq(client->irq);
		enable_irq_wake(client->irq);
	}

	if (!client->irq)
		cancel_delayed_work_sync(&tps->wq_poll);

	return 0;
}

static int __maybe_unused tps6598x_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct tps6598x *tps = i2c_get_clientdata(client);

	if (tps->wakeup) {
		disable_irq_wake(client->irq);
		enable_irq(client->irq);
	}

	if (!client->irq)
		queue_delayed_work(system_power_efficient_wq, &tps->wq_poll,
				   msecs_to_jiffies(POLL_INTERVAL));

	return 0;
}

static const struct dev_pm_ops tps6598x_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(tps6598x_suspend, tps6598x_resume)
};

static const struct of_device_id tps6598x_of_match[] = {
	{ .compatible = "ti,tps6598x", },
	{ .compatible = "apple,cd321x", },
	{}
};
MODULE_DEVICE_TABLE(of, tps6598x_of_match);

static const struct i2c_device_id tps6598x_id[] = {
	{ "tps6598x" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tps6598x_id);

static struct i2c_driver tps6598x_i2c_driver = {
	.driver = {
		.name = "tps6598x",
		.pm = &tps6598x_pm_ops,
		.of_match_table = tps6598x_of_match,
	},
	.probe = tps6598x_probe,
	.remove = tps6598x_remove,
	.id_table = tps6598x_id,
};
module_i2c_driver(tps6598x_i2c_driver);

MODULE_AUTHOR("Heikki Krogerus <heikki.krogerus@linux.intel.com>");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("TI TPS6598x USB Power Delivery Controller Driver");

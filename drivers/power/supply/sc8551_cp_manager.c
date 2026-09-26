// SPDX-License-Identifier: GPL-2.0-only
/*
 * sc8551 charge-pump manager (mainline)
 *
 * Bridges the mainline TCPM PPS/APDO power-supply interface to the
 * SC8551 charge pumps, in place of the downstream MediaTek
 * adapter_class / pd_cp_manager stack.
 *
 * The charge pumps are always kept off until a negotiated PPS contract
 * exists (or "force" is set for a controlled fixed-PDO test).  When a
 * pump is switched on the SMB5 buck is stopped first so the two
 * chargers never fight over the same VBUS.
 */

#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/seq_file.h>

#include "charger_class.h"

/* cp_set_mode() value for the 2:1 charge-pump path */
#define SC8551_CP_MODE_2_1	1
/* SMB5 ICL to restore for the direct-charge path (uA) */
#define QCOM_SMB5_ICL	3000000

/* closed-loop regulation */
#define SC8551_CPM_RES		2	/* 2:1 charge pump */
#define SC8551_CPM_STEP_MV	20
#define SC8551_CPM_REG_MS		1000
#define SC8551_CPM_RAMP_UA	300000
#define SC8551_CPM_IBUS_GAP_MA	400
#define SC8551_CPM_MIN_HEADROOM_MV 200
#define SC8551_CPM_FCC_START_UA	1500000
/* only parallel the second pump when the target really needs it */
#define SC8551_CPM_SLAVE_MIN_UA	3000000
/* CP-output-to-cell path resistance for the CV cap */
#define SC8551_CPM_PATH_R_MOHM	60
/* hand CV/top-off back to the SMB5 before the cell is full */
#define SC8551_CPM_TOPOFF_SOC	85
#define SC8551_CPM_RECHARGE_SOC	75
/* fast-charge power-collapse cutoff */
#define SC8551_CPM_LOWP_MW	8000
#define SC8551_CPM_LOWP_SOC	70
#define SC8551_CPM_LOWP_MS	12000
#define SC8551_CPM_TOPOFF_DWELL_MS 120000

/* Power Supply access to expose source power information */
enum tcpm_psy_online_states {
	TCPM_PSY_OFFLINE = 0,
	TCPM_PSY_FIXED_ONLINE,
	TCPM_PSY_PPS_ONLINE,
	TCPM_PSY_SPR_AVS_ONLINE,
};

struct sc8551_cpm {
	struct device *dev;
	struct power_supply *tcpm;
	struct power_supply *smb5_psy;
	struct charger_device *cp_master;
	struct charger_device *cp_slave;

	u32 max_vbus_uv;
	u32 max_ibus_ua;
	u32 max_fcc_ua;
	u32 min_pdo_uv;
	u32 max_pdo_uv;

	/* closed-loop targets */
	u32 fv_uv;		/* CV target */
	u32 fv_ffc_uv;		/* fast-charge CV target */
	u32 charge_fcc_ua;	/* target battery current */
	u32 target_fcc_ua;	/* ramped toward charge_fcc_ua */
	u32 cable_r_mohm;
	int max_temp;		/* deci-degC throttle threshold */
	u32 topoff_soc;		/* hand off to SMB5 at this SOC */
	struct power_supply *gauge;
	bool auto_mode;

	/* requested PPS operating point */
	u32 req_volt_mv;
	u32 req_curr_ma;

	bool pps_on;
	bool pps_tried;
	bool cp_on;
	bool cp_auto;
	bool master_on;
	bool slave_on;
	bool smb5_stopped;
	bool topoff;
	unsigned long topoff_jiffies;
	bool lowp;
	unsigned long lowp_jiffies;
	s64 power_mw_smooth;
	bool force;
	u32 fault_count;
	unsigned long last_req;

	struct mutex lock;
	struct dentry *dbgfs;

	/* periodically re-asserts the PPS operating point */
	struct delayed_work keepalive_work;
	/* closed-loop regulation tick */
	struct delayed_work reg_work;
};

/* ------------------------------------------------------------------ */
/* TCPM helpers                                                       */
/* ------------------------------------------------------------------ */

static int sc8551_cpm_tcpm_get(struct sc8551_cpm *cpm, enum power_supply_property psp,
			     int *val)
{
	union power_supply_propval p = {};
	int ret;

	ret = power_supply_get_property(cpm->tcpm, psp, &p);
	if (!ret)
		*val = p.intval;
	return ret;
}

static int sc8551_cpm_tcpm_set(struct sc8551_cpm *cpm, enum power_supply_property psp,
			     int val)
{
	union power_supply_propval p = { .intval = val };

	return power_supply_set_property(cpm->tcpm, psp, &p);
}

static int sc8551_cpm_tcpm_online(struct sc8551_cpm *cpm, int *val)
{
	return sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_ONLINE, val);
}

/* battery charge current as a function of reported capacity */
static u32 sc8551_cpm_fcc_for_soc(struct sc8551_cpm *cpm, int soc)
{
	u32 full = cpm->charge_fcc_ua;
	u32 top = cpm->topoff_soc;

	if (soc >= (int)top)
		return 0;
	if (soc <= 80)
		return full;

	return full * (top - soc) / (top - 80);
}

static bool sc8551_cpm_has_pps(int usb_type)
{
	return usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

static int sc8551_cpm_gauge_get(struct sc8551_cpm *cpm,
			      enum power_supply_property psp, int *val)
{
	union power_supply_propval p = {};
	int ret;

	if (!cpm->gauge)
		return -ENODEV;
	ret = power_supply_get_property(cpm->gauge, psp, &p);
	if (!ret)
		*val = p.intval;
	return ret;
}

/* ------------------------------------------------------------------ */
/* charge-pump / SMB5 control                                       */
/* ------------------------------------------------------------------ */

static int sc8551_cpm_cp_apply_one(struct sc8551_cpm *cpm,
				 struct charger_device *cp, bool on)
{
	int ret;

	if (on) {
		ret = charger_dev_cp_set_mode(cp, SC8551_CP_MODE_2_1);
		if (ret)
			return ret;
	}

	return charger_dev_enable(cp, on);
}

static int sc8551_cpm_cp_apply(struct sc8551_cpm *cpm, bool on)
{
	int ret, ret2;

	ret = sc8551_cpm_cp_apply_one(cpm, cpm->cp_master, on);
	ret2 = sc8551_cpm_cp_apply_one(cpm, cpm->cp_slave, on);
	if (!ret)
		ret = ret2;

	cpm->cp_on = on && !ret;
	return ret;
}

/*
 * A pump may only be switched on once the TCPM reports an active PPS
 * contract, or when the tester explicitly sets "force" for a controlled
 * fixed-PDO experiment.
 */
static bool sc8551_cpm_cp_allowed(struct sc8551_cpm *cpm)
{
	int online = TCPM_PSY_OFFLINE;

	sc8551_cpm_tcpm_online(cpm, &online);
	return cpm->force || online == TCPM_PSY_PPS_ONLINE;
}

static int sc8551_cpm_smb5_sync(struct sc8551_cpm *cpm, bool on)
{
	union power_supply_propval p = {};
	int ret;

	if (on) {
		p.intval = QCOM_SMB5_ICL;
		power_supply_set_property(cpm->smb5_psy,
					  POWER_SUPPLY_PROP_CURRENT_MAX,
					  &p);
		p.intval = 1;
		ret = power_supply_set_property(cpm->smb5_psy,
						POWER_SUPPLY_PROP_STATUS, &p);
	} else {
		p.intval = 0;
		ret = power_supply_set_property(cpm->smb5_psy,
						POWER_SUPPLY_PROP_STATUS, &p);
	}

	return ret;
}

/* ------------------------------------------------------------------ */
/* PPS keep-alive                                                     */
/* ------------------------------------------------------------------ */

/*
 * Several PD sources (notably the 100 W-class laptop adapters) hard-reset
 * a PPS contract if the sink does not issue a new PPS Request within a
 * short window.  Re-assert the requested operating point periodically.
 * This heartbeat also becomes the regulation tick once the loop closes.
 */
#define SC8551_CPM_KEEPALIVE_MS	4000

static void sc8551_cpm_keepalive_work(struct work_struct *work)
{
	struct sc8551_cpm *cpm = container_of(to_delayed_work(work),
					    struct sc8551_cpm, keepalive_work);
	int online = TCPM_PSY_OFFLINE;
	u32 volt;

	mutex_lock(&cpm->lock);
	sc8551_cpm_tcpm_online(cpm, &online);
	volt = cpm->req_volt_mv;
	mutex_unlock(&cpm->lock);

	if (online != TCPM_PSY_PPS_ONLINE)
		return;

	if (volt)
		sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				  volt * 1000);

	schedule_delayed_work(&cpm->keepalive_work,
			      msecs_to_jiffies(SC8551_CPM_KEEPALIVE_MS));
}

static void sc8551_cpm_keepalive_start(struct sc8551_cpm *cpm)
{
	schedule_delayed_work(&cpm->keepalive_work,
			      msecs_to_jiffies(SC8551_CPM_KEEPALIVE_MS));
}

static void sc8551_cpm_keepalive_stop(struct sc8551_cpm *cpm)
{
	cancel_delayed_work_sync(&cpm->keepalive_work);
}

/* ------------------------------------------------------------------ */
/* closed-loop regulation                                             */
/* ------------------------------------------------------------------ */

static void sc8551_cpm_reg_work(struct work_struct *work)
{
	struct sc8551_cpm *cpm = container_of(to_delayed_work(work),
					    struct sc8551_cpm, reg_work);
	int online = TCPM_PSY_OFFLINE;
	int usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int vbat_uv = 0, ibat_ua = 0, temp = 0, soc = 0;
	int cmax_ua = 0, vmax_uv = 0;
	u32 vbus_uv = 0, ibus_m_ua = 0, ibus_s_ua = 0;
	u32 ibus_total_ma, ibus_limit_ma, target_fcc_ma;
	int vbat_mv, fv_mv, ibat_ma;
	int step, s;
	u32 new_volt_mv, new_curr_ma;

	if (!READ_ONCE(cpm->auto_mode))
		return;

	mutex_lock(&cpm->lock);

	if (sc8551_cpm_tcpm_online(cpm, &online))
		goto resched;
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);

	/* ---- automatic attach / detach state machine ---- */
	if (online == TCPM_PSY_OFFLINE) {
		if (cpm->cp_on) {
			sc8551_cpm_cp_apply(cpm, false);
			cpm->master_on = false;
			cpm->slave_on = false;
		}
		if (cpm->smb5_stopped) {
			sc8551_cpm_smb5_sync(cpm, true);
			cpm->smb5_stopped = false;
		}
		cpm->pps_on = false;
		cpm->pps_tried = false;
		cpm->topoff = false;
		cpm->lowp = false;
		cpm->target_fcc_ua = SC8551_CPM_FCC_START_UA;
		goto resched;
	}

	if (online == TCPM_PSY_FIXED_ONLINE) {
		/*
		 * A PPS-capable partner is reported as PD_PPS even while the
		 * fixed contract is active: switch to a PPS contract.  A
		 * non-PPS source simply keeps the SMB5 direct path.
		 */
		if (!cpm->topoff && !cpm->pps_tried &&
		    sc8551_cpm_has_pps(usb_type)) {
			if (!sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_ONLINE,
					       TCPM_PSY_PPS_ONLINE)) {
				cpm->pps_on = true;
				cpm->pps_tried = true;
			}
		}
		goto resched;
	}

	if (online != TCPM_PSY_PPS_ONLINE)
		goto resched;

	/* PPS is live: hand the load from the buck to the pumps */
	cpm->pps_on = true;
	cpm->pps_tried = false;

	if (!cpm->smb5_stopped) {
		sc8551_cpm_smb5_sync(cpm, false);
		cpm->smb5_stopped = true;
	}
	if (cpm->cp_auto) {
		bool want_slave = cpm->target_fcc_ua >= SC8551_CPM_SLAVE_MIN_UA;
		bool recover = cpm->power_mw_smooth > SC8551_CPM_LOWP_MW;
		bool m = false, s = false;

		charger_dev_is_enabled(cpm->cp_master, &m);
		charger_dev_is_enabled(cpm->cp_slave, &s);

		/*
		 * Run the slave only while the target needs it; two paralleled
		 * pumps fight at light load and alternately latch off.  Once
		 * the power has collapsed, stop fighting dropouts and let the
		 * top-off detector hand over to the SMB5.
		 */
		if (!m && (recover || !cpm->master_on))
			sc8551_cpm_cp_apply_one(cpm, cpm->cp_master, true);
		if (want_slave && !s && recover)
			sc8551_cpm_cp_apply_one(cpm, cpm->cp_slave, true);
		if (!want_slave && s)
			sc8551_cpm_cp_apply_one(cpm, cpm->cp_slave, false);

		/* keep the reported state equal to the hardware state */
		charger_dev_is_enabled(cpm->cp_master, &m);
		charger_dev_is_enabled(cpm->cp_slave, &s);
		cpm->master_on = m;
		cpm->slave_on = s;
		cpm->cp_on = m || s;
	}

	/* ---- closed-loop regulation ---- */
	if (sc8551_cpm_gauge_get(cpm, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat_uv) ||
	    sc8551_cpm_gauge_get(cpm, POWER_SUPPLY_PROP_CURRENT_NOW, &ibat_ua) ||
	    sc8551_cpm_gauge_get(cpm, POWER_SUPPLY_PROP_TEMP, &temp) ||
	    sc8551_cpm_gauge_get(cpm, POWER_SUPPLY_PROP_CAPACITY, &soc))
		goto resched;

	charger_dev_get_vbus(cpm->cp_master, &vbus_uv);
	charger_dev_get_ibus(cpm->cp_master, &ibus_m_ua);
	charger_dev_get_ibus(cpm->cp_slave, &ibus_s_ua);

	/*
	 * The source's real PPS envelope.  Requests above max_curr are
	 * rejected with -EINVAL and silently leave the old contract.
	 */
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_CURRENT_MAX, &cmax_ua);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax_uv);

	vbat_mv = vbat_uv / 1000;
	fv_mv = cpm->fv_ffc_uv / 1000;
	ibat_ma = ibat_ua / 1000;
	if (ibat_ma < 0)
		ibat_ma = 0;

	/*
	 * Top-off handoff: before the cell reaches FV, stop the pumps and
	 * give CV/EOC back to the SMB5 (proper CV loop + termination).
	 * This is also the hard over-voltage backstop.
	 */
	/*
	 * If the pumps are up but delivering < 8 W while the pack is above
	 * 70%, they are no longer buying anything; hand CV/EOC to the
	 * SMB5 after it has persisted for a minute.
	 */
	{
		/* uV * uA = pW; /1e9 -> mW */
		s64 power_mw = (s64)vbat_uv * ibat_ua / 1000000000;

		/* smooth over ~8 ticks so the pump's on/off bounce cannot
		 * restart the cutoff timer */
		cpm->power_mw_smooth = cpm->power_mw_smooth ?
			(cpm->power_mw_smooth * 7 + power_mw) / 8 : power_mw;

		if (soc > SC8551_CPM_LOWP_SOC &&
		    cpm->power_mw_smooth < SC8551_CPM_LOWP_MW) {
			if (!cpm->lowp)
				cpm->lowp_jiffies = jiffies;
			cpm->lowp = true;
		} else if (soc <= SC8551_CPM_LOWP_SOC ||
			   cpm->power_mw_smooth > SC8551_CPM_LOWP_MW + 1000) {
			cpm->lowp = false;
		}
	}

	if (!cpm->topoff &&
	    (soc >= (int)cpm->topoff_soc || vbat_mv >= fv_mv + 20 ||
	     (cpm->lowp && time_after(jiffies, cpm->lowp_jiffies +
				      msecs_to_jiffies(SC8551_CPM_LOWP_MS))))) {
		cpm->topoff = true;
		cpm->topoff_jiffies = jiffies;
		cpm->pps_tried = true;
		dev_info(cpm->dev,
			 "SOC %d%% (VBAT %dmV): handing CV/top-off back to SMB5\n",
			 soc, vbat_mv);
	}
	if (cpm->topoff && soc <= SC8551_CPM_RECHARGE_SOC &&
	    time_after(jiffies, cpm->topoff_jiffies +
		       msecs_to_jiffies(SC8551_CPM_TOPOFF_DWELL_MS))) {
		cpm->topoff = false;
		cpm->pps_tried = false;
		cpm->target_fcc_ua = SC8551_CPM_FCC_START_UA;
	}

	if (cpm->topoff) {
		if (cpm->cp_on) {
			sc8551_cpm_cp_apply(cpm, false);
			cpm->master_on = false;
			cpm->slave_on = false;
		}
		if (cpm->smb5_stopped) {
			sc8551_cpm_smb5_sync(cpm, true);
			cpm->smb5_stopped = false;
		}
		if (cpm->pps_on) {
			sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_ONLINE,
					  TCPM_PSY_FIXED_ONLINE);
			cpm->pps_on = false;
		}
		goto resched;
	}

	/* capacity -> current profile; ramp up, taper down immediately */
	{
		u32 soc_fcc = sc8551_cpm_fcc_for_soc(cpm, soc);

		if (temp >= cpm->max_temp && soc_fcc > 2000000)
			soc_fcc = 2000000;
		if (cpm->target_fcc_ua < soc_fcc)
			cpm->target_fcc_ua = min(cpm->target_fcc_ua +
						 SC8551_CPM_RAMP_UA, soc_fcc);
		else
			cpm->target_fcc_ua = soc_fcc;
	}
	target_fcc_ma = cpm->target_fcc_ua / 1000;

	ibus_total_ma = (ibus_m_ua + ibus_s_ua) / 1000;
	ibus_limit_ma = min(target_fcc_ma / SC8551_CPM_RES +
			    SC8551_CPM_IBUS_GAP_MA,
			    cpm->max_ibus_ua / 1000);
	if (cmax_ua > 0)
		ibus_limit_ma = min(ibus_limit_ma, (u32)cmax_ua / 1000);

	/* vbat loop: drive VBAT to FV */
	if (fv_mv - vbat_mv > 400)
		step = 5;
	else if (fv_mv - vbat_mv > 200)
		step = 2;
	else if (fv_mv - vbat_mv > 5)
		step = 1;
	else if (fv_mv - vbat_mv < -2)
		step = -2;
	else if (fv_mv - vbat_mv < 0)
		step = -1;
	else
		step = 0;

	/* ibat loop: drive IBAT to the (ramped) target */
	if ((int)target_fcc_ma - ibat_ma > 400)
		s = 5;
	else if ((int)target_fcc_ma - ibat_ma > 200)
		s = 2;
	else if ((int)target_fcc_ma - ibat_ma > 50)
		s = 1;
	else if (ibat_ma > (int)target_fcc_ma + 100)
		s = -5;
	else if (ibat_ma > (int)target_fcc_ma + 50)
		s = -2;
	else
		s = 0;
	if (s < step)
		step = s;

	/* ibus loop: keep the input current under the contract target */
	if ((int)ibus_limit_ma - (int)ibus_total_ma > 400)
		s = 5;
	else if ((int)ibus_limit_ma - (int)ibus_total_ma > 200)
		s = 2;
	else if ((int)ibus_limit_ma - (int)ibus_total_ma > 0)
		s = 1;
	else if ((int)ibus_total_ma > (int)ibus_limit_ma + 100)
		s = -5;
	else
		s = 0;
	if (s < step)
		step = s;

	/* never go above the configured maximum VBUS */
	if (cpm->req_volt_mv >= cpm->max_vbus_uv / 1000)
		step = min(step, 0);

	new_volt_mv = cpm->req_volt_mv + step * SC8551_CPM_STEP_MV;

	{
		/*
		 * Output path drop: Vcp_out = VBAT + I*Rpath.
		 */
		u32 drop_mv = (u32)ibat_ma * SC8551_CPM_PATH_R_MOHM / 1000;
		/*
		 * Only keep the pump above its minimum headroom while we
		 * are raising the voltage.  When the loops want to reduce
		 * (CV), they must be allowed to bring Vcp_out down to FV,
		 * otherwise the clamp keeps pushing current into a full
		 * cell.
		 */
		u32 min_oper_mv = SC8551_CPM_RES *
				  (u32)(vbat_mv + SC8551_CPM_MIN_HEADROOM_MV);
		/*
		 * CV cap: Vcp_out <= FV + I*Rpath, i.e. the cell terminal
		 * reaches FV at the present current and tapers to FV as I
		 * falls.
		 */
		u32 cap_mv = SC8551_CPM_RES * (u32)fv_mv + 2 * drop_mv;

		if (step >= 0 && new_volt_mv < min_oper_mv)
			new_volt_mv = min_oper_mv;
		if (new_volt_mv > cap_mv)
			new_volt_mv = cap_mv;
		if (vmax_uv > 0 && new_volt_mv > (u32)vmax_uv / 1000)
			new_volt_mv = (u32)vmax_uv / 1000;
		new_volt_mv = clamp_t(u32, new_volt_mv,
				      cpm->min_pdo_uv / 1000,
				      cpm->max_pdo_uv / 1000);
	}

	new_curr_ma = ibus_limit_ma;

	if (new_volt_mv != cpm->req_volt_mv ||
	    time_after(jiffies, cpm->last_req +
		       msecs_to_jiffies(SC8551_CPM_KEEPALIVE_MS))) {
		if (!sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				       new_volt_mv * 1000)) {
			cpm->req_volt_mv = new_volt_mv;
			cpm->last_req = jiffies;
		}
	}
	if (new_curr_ma != cpm->req_curr_ma) {
		if (!sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_CURRENT_NOW,
				       new_curr_ma * 1000))
			cpm->req_curr_ma = new_curr_ma;
	}

resched:
	mutex_unlock(&cpm->lock);
	if (READ_ONCE(cpm->auto_mode))
		schedule_delayed_work(&cpm->reg_work,
				      msecs_to_jiffies(SC8551_CPM_REG_MS));
}

/* ------------------------------------------------------------------ */
/* debugfs                                                            */
/* ------------------------------------------------------------------ */

static int sc8551_cpm_caps_show(struct seq_file *s, void *unused)
{
	struct sc8551_cpm *cpm = s->private;
	int usb_type = 0, online = 0, vmin = 0, vmax = 0, vnow = 0;
	int cmax = 0, cnow = 0;
	bool cp_m = false, cp_s = false;

	mutex_lock(&cpm->lock);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	sc8551_cpm_tcpm_online(cpm, &online);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_VOLTAGE_MIN, &vmin);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vnow);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_CURRENT_MAX, &cmax);
	sc8551_cpm_tcpm_get(cpm, POWER_SUPPLY_PROP_CURRENT_NOW, &cnow);
	charger_dev_is_enabled(cpm->cp_master, &cp_m);
	charger_dev_is_enabled(cpm->cp_slave, &cp_s);
	mutex_unlock(&cpm->lock);

	seq_printf(s, "usb_type=%d online=%d pps_on=%d force=%d\n",
		   usb_type, online, cpm->pps_on, cpm->force);
	seq_printf(s, "cp_on=%d cp_master=%d cp_slave=%d\n",
		   cpm->cp_on, cp_m, cp_s);
	seq_printf(s, "tcpm Vmin=%d Vmax=%d Vnow=%d Cmax=%d Cnow=%d (uV/uA)\n",
		   vmin, vmax, vnow, cmax, cnow);
	seq_printf(s, "limits Vbus_max=%u Ibus_max=%u Fcc_max=%u PDO=%u..%u\n",
		   cpm->max_vbus_uv, cpm->max_ibus_ua, cpm->max_fcc_ua,
		   cpm->min_pdo_uv, cpm->max_pdo_uv);
	seq_printf(s, "requested %u mV / %u mA, faults=%u\n",
		   cpm->req_volt_mv, cpm->req_curr_ma, cpm->fault_count);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sc8551_cpm_caps);

static int sc8551_cpm_pps_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;
	int online = TCPM_PSY_OFFLINE;

	sc8551_cpm_tcpm_online(cpm, &online);
	*val = online == TCPM_PSY_PPS_ONLINE;
	return 0;
}

static int sc8551_cpm_pps_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;
	int mode = val ? TCPM_PSY_PPS_ONLINE : TCPM_PSY_FIXED_ONLINE;
	int ret;

	mutex_lock(&cpm->lock);
	if (val) {
		int vnow = 0;

		/*
		 * tcpm_pps_activate() requests the voltage of the existing
		 * fixed contract.  Seed the keep-alive from it so we re-assert
		 * a usable (SMB5 MIVR-compatible) PPS voltage.
		 */
		if (!sc8551_cpm_tcpm_get(cpm,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &vnow) &&
		    vnow > 0)
			cpm->req_volt_mv = vnow / 1000;
	}
	ret = sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_ONLINE, mode);
	if (!ret)
		cpm->pps_on = !!val;
	mutex_unlock(&cpm->lock);

	if (!ret) {
		if (val)
			sc8551_cpm_keepalive_start(cpm);
		else
			sc8551_cpm_keepalive_stop(cpm);
	}

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_pps_fops, sc8551_cpm_pps_get,
			 sc8551_cpm_pps_set, "%llu\n");

static int sc8551_cpm_req_volt_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->req_volt_mv;
	return 0;
}

static int sc8551_cpm_req_volt_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;
	int ret;

	if (val < cpm->min_pdo_uv / 1000 || val > cpm->max_pdo_uv / 1000)
		return -EINVAL;

	mutex_lock(&cpm->lock);
	ret = sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				val * 1000);
	if (!ret)
		cpm->req_volt_mv = val;
	mutex_unlock(&cpm->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_req_volt_fops, sc8551_cpm_req_volt_get,
			 sc8551_cpm_req_volt_set, "%llu\n");

static int sc8551_cpm_req_curr_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->req_curr_ma;
	return 0;
}

static int sc8551_cpm_req_curr_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;
	int ret;

	if (val > cpm->max_ibus_ua / 1000)
		return -EINVAL;

	mutex_lock(&cpm->lock);
	ret = sc8551_cpm_tcpm_set(cpm, POWER_SUPPLY_PROP_CURRENT_NOW,
				val * 1000);
	if (!ret)
		cpm->req_curr_ma = val;
	mutex_unlock(&cpm->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_req_curr_fops, sc8551_cpm_req_curr_get,
			 sc8551_cpm_req_curr_set, "%llu\n");

static int sc8551_cpm_force_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->force;
	return 0;
}

static int sc8551_cpm_force_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;

	cpm->force = !!val;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_force_fops, sc8551_cpm_force_get,
			 sc8551_cpm_force_set, "%llu\n");

static int sc8551_cpm_auto_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->auto_mode;
	return 0;
}

static int sc8551_cpm_auto_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;

	if (val) {
		cpm->target_fcc_ua = SC8551_CPM_FCC_START_UA;
		cpm->auto_mode = true;
		schedule_delayed_work(&cpm->reg_work, 0);
	} else {
		cpm->auto_mode = false;
		cancel_delayed_work_sync(&cpm->reg_work);
	}

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_auto_fops, sc8551_cpm_auto_get,
			 sc8551_cpm_auto_set, "%llu\n");

static int sc8551_cpm_fcc_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->charge_fcc_ua;
	return 0;
}

static int sc8551_cpm_fcc_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;

	if (val > cpm->max_fcc_ua)
		return -EINVAL;
	cpm->charge_fcc_ua = val;
	if (cpm->target_fcc_ua > val)
		cpm->target_fcc_ua = val;

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_fcc_fops, sc8551_cpm_fcc_get,
			 sc8551_cpm_fcc_set, "%llu\n");

static int sc8551_cpm_topoff_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->topoff_soc;
	return 0;
}

static int sc8551_cpm_topoff_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;

	if (val > 100)
		return -EINVAL;
	cpm->topoff_soc = val;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_topoff_fops, sc8551_cpm_topoff_get,
			 sc8551_cpm_topoff_set, "%llu\n");

static int sc8551_cpm_smb5_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;
	union power_supply_propval p = {};
	int ret;

	ret = power_supply_get_property(cpm->smb5_psy,
					POWER_SUPPLY_PROP_STATUS, &p);
	if (!ret)
		*val = p.intval;
	return ret;
}

static int sc8551_cpm_smb5_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;
	int ret;

	mutex_lock(&cpm->lock);
	ret = sc8551_cpm_smb5_sync(cpm, !!val);
	mutex_unlock(&cpm->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_smb5_fops, sc8551_cpm_smb5_get,
			 sc8551_cpm_smb5_set, "%llu\n");

static int sc8551_cpm_cp_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = cpm->cp_on;
	return 0;
}

static int sc8551_cpm_cp_set(void *data, u64 val)
{
	struct sc8551_cpm *cpm = data;
	int ret;

	mutex_lock(&cpm->lock);
	if (val && !sc8551_cpm_cp_allowed(cpm)) {
		ret = -EAGAIN;
	} else {
		ret = sc8551_cpm_cp_apply(cpm, !!val);
		if (!ret) {
			cpm->master_on = !!val;
			cpm->slave_on = !!val;
		}
	}
	mutex_unlock(&cpm->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_cp_fops, sc8551_cpm_cp_get,
			 sc8551_cpm_cp_set, "%llu\n");

#define SC8551_CPM_CP_FOPS(_name, _cp, _flag)			\
	static int sc8551_cpm_##_name##_get(void *data, u64 *val)		\
	{								\
		struct sc8551_cpm *cpm = data;				\
		bool en;						\
		int ret;						\
									\
		ret = charger_dev_is_enabled(cpm->_cp, &en);		\
		if (!ret)						\
			*val = en;					\
		return ret;						\
	}								\
	static int sc8551_cpm_##_name##_set(void *data, u64 val)		\
	{								\
		struct sc8551_cpm *cpm = data;				\
		int ret;						\
									\
		mutex_lock(&cpm->lock);					\
		if (val && !sc8551_cpm_cp_allowed(cpm)) {			\
			ret = -EAGAIN;					\
		} else {						\
			ret = sc8551_cpm_cp_apply_one(cpm, cpm->_cp, !!val); \
			if (!ret)					\
				cpm->_flag = !!val;			\
		}							\
		mutex_unlock(&cpm->lock);				\
		return ret;						\
	}								\
	DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_##_name##_fops,		\
				 sc8551_cpm_##_name##_get,		\
				 sc8551_cpm_##_name##_set, "%llu\n")

SC8551_CPM_CP_FOPS(cp_master, cp_master, master_on);
SC8551_CPM_CP_FOPS(cp_slave, cp_slave, slave_on);

static int sc8551_cpm_faults_get(void *data, u64 *val)
{
	struct sc8551_cpm *cpm = data;

	*val = READ_ONCE(cpm->fault_count);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(sc8551_cpm_faults_fops, sc8551_cpm_faults_get,
			 NULL, "%llu\n");

static void sc8551_cpm_debugfs_init(struct sc8551_cpm *cpm)
{
	cpm->dbgfs = debugfs_create_dir("sc8551_cp_manager", NULL);
	debugfs_create_file("caps", 0400, cpm->dbgfs, cpm,
			    &sc8551_cpm_caps_fops);
	debugfs_create_file("pps", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_pps_fops);
	debugfs_create_file("req_volt", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_req_volt_fops);
	debugfs_create_file("req_curr", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_req_curr_fops);
	debugfs_create_file("force", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_force_fops);
	debugfs_create_file("auto", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_auto_fops);
	debugfs_create_file("target_fcc", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_fcc_fops);
	debugfs_create_file("topoff_soc", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_topoff_fops);
	debugfs_create_file("smb5", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_smb5_fops);
	debugfs_create_file("cp", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_cp_fops);
	debugfs_create_file("cp_master", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_cp_master_fops);
	debugfs_create_file("cp_slave", 0600, cpm->dbgfs, cpm,
			    &sc8551_cpm_cp_slave_fops);
	debugfs_create_file("faults", 0400, cpm->dbgfs, cpm,
			    &sc8551_cpm_faults_fops);
}

/* ------------------------------------------------------------------ */
/* probe / remove                                                     */
/* ------------------------------------------------------------------ */

static int sc8551_cpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc8551_cpm *cpm;

	cpm = devm_kzalloc(dev, sizeof(*cpm), GFP_KERNEL);
	if (!cpm)
		return -ENOMEM;

	cpm->dev = dev;
	mutex_init(&cpm->lock);
	INIT_DELAYED_WORK(&cpm->keepalive_work, sc8551_cpm_keepalive_work);
	INIT_DELAYED_WORK(&cpm->reg_work, sc8551_cpm_reg_work);

	/* defaults mirror the downstream sc8551 pd_cp_manager node */
	cpm->max_vbus_uv = 12000000;
	cpm->max_ibus_ua = 6200000;
	cpm->max_fcc_ua = 12400000;
	cpm->min_pdo_uv = 8000000;
	cpm->max_pdo_uv = 11000000;

	device_property_read_u32(dev, "max-vbus-microvolt", &cpm->max_vbus_uv);
	device_property_read_u32(dev, "max-ibus-microamp", &cpm->max_ibus_ua);
	device_property_read_u32(dev, "max-fcc-microamp", &cpm->max_fcc_ua);
	device_property_read_u32(dev, "min-pdo-microvolt", &cpm->min_pdo_uv);
	device_property_read_u32(dev, "max-pdo-microvolt", &cpm->max_pdo_uv);

	/* closed-loop defaults (sc8551 pd_cp_manager values) */
	cpm->fv_uv = 4450000;
	cpm->fv_ffc_uv = 4480000;
	cpm->charge_fcc_ua = min(cpm->max_fcc_ua, 6000000U);
	cpm->cable_r_mohm = 350;
	cpm->max_temp = 450;
	cpm->topoff_soc = SC8551_CPM_TOPOFF_SOC;
	device_property_read_u32(dev, "topoff-soc-percent", &cpm->topoff_soc);
	device_property_read_u32(dev, "constant-charge-voltage-microvolt",
				 &cpm->fv_uv);
	device_property_read_u32(dev, "charge-fcc-microamp",
				 &cpm->charge_fcc_ua);
	device_property_read_u32(dev, "constant-charge-voltage-ffc-microvolt",
				 &cpm->fv_ffc_uv);
	device_property_read_u32(dev, "cable-resistance-milliohm",
				 &cpm->cable_r_mohm);
	{
		u32 max_temp = (u32)cpm->max_temp;

		device_property_read_u32(dev, "max-temp-decidegrees",
					 &max_temp);
		cpm->max_temp = max_temp;
	}

	cpm->tcpm = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (!cpm->tcpm)
		return -EPROBE_DEFER;
	if (IS_ERR(cpm->tcpm))
		return dev_err_probe(dev, PTR_ERR(cpm->tcpm),
				     "failed to get tcpm supply\n");

	cpm->smb5_psy = devm_power_supply_get_by_reference(dev,
							     "charger-supply");
	if (!cpm->smb5_psy)
		return -EPROBE_DEFER;
	if (IS_ERR(cpm->smb5_psy))
		return dev_err_probe(dev, PTR_ERR(cpm->smb5_psy),
				     "failed to get charger supply\n");

	cpm->gauge = devm_power_supply_get_by_reference(dev, "gauge-supply");
	if (!cpm->gauge)
		return -EPROBE_DEFER;
	if (IS_ERR(cpm->gauge))
		return dev_err_probe(dev, PTR_ERR(cpm->gauge),
				     "failed to get gauge supply\n");

	cpm->cp_master = get_charger_by_name("cp_master");
	if (!cpm->cp_master)
		return -EPROBE_DEFER;
	cpm->cp_slave = get_charger_by_name("cp_slave");
	if (!cpm->cp_slave)
		return -EPROBE_DEFER;

	cpm->req_volt_mv = cpm->min_pdo_uv / 1000;
	cpm->req_curr_ma = 0;
	cpm->target_fcc_ua = SC8551_CPM_FCC_START_UA;
	cpm->last_req = jiffies;
	/* automatic fast charge is on by default; debugfs "auto" can stop it */
	cpm->auto_mode = true;
	cpm->cp_auto = true;

	platform_set_drvdata(pdev, cpm);
	mutex_lock(&cpm->lock);
	sc8551_cpm_cp_apply(cpm, false);
	mutex_unlock(&cpm->lock);

	sc8551_cpm_debugfs_init(cpm);
	schedule_delayed_work(&cpm->reg_work, 0);

	dev_info(dev, "sc8551 CP manager ready (limits Vbus=%u Ibus=%u Fcc=%u, PDO=%u..%u uV)\n",
		 cpm->max_vbus_uv, cpm->max_ibus_ua, cpm->max_fcc_ua,
		 cpm->min_pdo_uv, cpm->max_pdo_uv);

	return 0;
}

static void sc8551_cpm_remove(struct platform_device *pdev)
{
	struct sc8551_cpm *cpm = platform_get_drvdata(pdev);

	cpm->auto_mode = false;
	cancel_delayed_work_sync(&cpm->reg_work);
	sc8551_cpm_keepalive_stop(cpm);
	mutex_lock(&cpm->lock);
	sc8551_cpm_cp_apply(cpm, false);
	mutex_unlock(&cpm->lock);
	debugfs_remove_recursive(cpm->dbgfs);
}

static const struct of_device_id sc8551_cpm_of_match[] = {
	{ .compatible = "xiaomi,sc8551-cp-manager" },
	{}
};
MODULE_DEVICE_TABLE(of, sc8551_cpm_of_match);

static struct platform_driver sc8551_cpm_driver = {
	.driver = {
		.name = "sc8551-cp-manager",
		.of_match_table = sc8551_cpm_of_match,
	},
	.probe = sc8551_cpm_probe,
	.remove = sc8551_cpm_remove,
};
module_platform_driver(sc8551_cpm_driver);

MODULE_AUTHOR("sc8551 mainline port");
MODULE_DESCRIPTION("sc8551 charge-pump manager");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only

#include <airoha-pon-frontend.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/workqueue.h>

#include "airoha-xpon-private.h"
#include "airoha-xpon-omci.h"
#include "airoha-xpon-xgpon.h"

static int xgpon_stock_bwmap = -1;
module_param(xgpon_stock_bwmap, int, 0644);
MODULE_PARM_DESC(xgpon_stock_bwmap,
                 "Restore stock XG-PON BWmap check baseline at MAC activation (-1=auto [AN7583=on, AN7581=off], 0=off, 1=on)");

static bool xgpon_rx_overrun_recovery = true;
module_param(xgpon_rx_overrun_recovery, bool, 0644);
MODULE_PARM_DESC(
	xgpon_rx_overrun_recovery,
	"Reset the XG-PON MAC epoch when O5 RX MBI FIFO overrun storms persist");

static void airoha_xpon_xgpon_reset_rx_overrun_window(struct airoha_xpon *xpon)
{
	u32 total = READ_ONCE(xpon->stats.rx_mbi_header_overrun_irq_count) +
	            READ_ONCE(xpon->stats.rx_mbi_payload_overrun_irq_count);

	xpon->stats.rx_mbi_overrun_last = total;
	xpon->stats.rx_mbi_overrun_window_events = 0;
	xpon->stats.rx_mbi_overrun_since = 0;
	xpon->stats.rx_mbi_overrun_last_event = 0;
	xpon->stats.rx_mbi_overrun_active = false;
}

static void airoha_xpon_xgpon_release_mac_interfaces(struct airoha_xpon *xpon)
{
	/* Clear MBI/MPI stop bits after SW_RST is released. */
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_MBI_MPI_STOP,
	                         AIROHA_XGPON_MBI_MPI_STOP_MASK, 0);
}

static void airoha_xpon_xgpon_stop_mac_interfaces(struct airoha_xpon *xpon,
                                                  const char *reason)
{
	u32 value;
	int ret;

	/* All four done bits mark a quiescent MAC before reset. */
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_MBI_MPI_STOP,
	                         AIROHA_XGPON_MBI_MPI_STOP_MASK,
	                         AIROHA_XGPON_MBI_MPI_STOP_MASK);
	ret = readl_poll_timeout_atomic(
		xpon->xgpon_base + AIROHA_XGPON_MBI_MPI_STOP, value,
		(value & AIROHA_XGPON_MBI_MPI_STOP_DONE_MASK) ==
			AIROHA_XGPON_MBI_MPI_STOP_DONE_MASK,
		1, 3000);
	if (ret)
		dev_warn_ratelimited(
			xpon->dev,
			"timed out stopping XG-PON MBI/MPI (%s), raw=0x%08x\n",
			reason, value);
}

void airoha_xpon_clear_mac_errors(struct airoha_xpon *xpon,
                                  bool clear_software_latch)
{
	/* Clear detailed W1C errors before their summary bits. */
	airoha_xgpon_write(xpon, AIROHA_XGPON_FIFO_ERR_STS, U32_MAX);
	airoha_xgpon_write(xpon, AIROHA_XGPON_TX_ERR_STS, U32_MAX);
	airoha_xgpon_write(xpon, AIROHA_XGPON_RX_ERR_STS, U32_MAX);
	airoha_xgpon_write(xpon, AIROHA_XGPON_DBG_BWM_CHK_STS, U32_MAX);
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_STATUS,
	                   AIROHA_XGPON_INT_ERROR_MASK);

	if (clear_software_latch) {
		WRITE_ONCE(xpon->stats.latched_fifo_error, 0);
		WRITE_ONCE(xpon->stats.latched_tx_error, 0);
		WRITE_ONCE(xpon->stats.latched_rx_error, 0);
		WRITE_ONCE(xpon->stats.latched_bwm_check, 0);
	}
}

static int airoha_xpon_xgpon_set_tx_interface_stop(struct airoha_xpon *xpon,
                                                   u32 stop_bit, u32 done_bit,
                                                   bool stop)
{
	u32 value;

	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_MBI_MPI_STOP, stop_bit,
	                         stop ? stop_bit : 0);
	if (!stop)
		return 0;

	/* stop_done signals that the corresponding interface is quiescent. */
	return readl_poll_timeout_atomic(xpon->xgpon_base +
	                                         AIROHA_XGPON_MBI_MPI_STOP,
	                                 value, value & done_bit, 1, 3000);
}

static int airoha_xpon_xgpon_resync_tx_locked(struct airoha_xpon *xpon)
{
	u32 profile_valid, value;
	bool mbi_stopped = false;
	bool mpi_stopped = false;
	int ret;

	lockdep_assert_held(&xpon->state_lock);
	mutex_lock(&xpon->ploam_lock);

	profile_valid = airoha_xgpon_read(xpon, AIROHA_XGPON_US_PROF_VLD);
	airoha_xgpon_write(xpon, AIROHA_XGPON_US_PROF_VLD,
	                   profile_valid & ~AIROHA_XGPON_US_PROFILE_VALID_MASK);

	mbi_stopped = true;
	ret = airoha_xpon_xgpon_set_tx_interface_stop(
		xpon, AIROHA_XGPON_MBI_TX_STOP, AIROHA_XGPON_MBI_TX_STOP_DONE,
		true);
	if (ret)
		goto out_restore;

	mpi_stopped = true;
	ret = airoha_xpon_xgpon_set_tx_interface_stop(
		xpon, AIROHA_XGPON_MPI_TX_STOP, AIROHA_XGPON_MPI_TX_STOP_DONE,
		true);
	if (ret)
		goto out_restore;

	/* Replay the cached hardware EqD without applying the mode scale again. */
	airoha_xgpon_write(xpon, AIROHA_XGPON_EQD, xpon->eqd);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_DBG_RESYNC,
	                         AIROHA_XGPON_SW_RESYNC_MASK,
	                         AIROHA_XGPON_SW_RESYNC_MASK);
	readl_poll_timeout_atomic(xpon->xgpon_base + AIROHA_XGPON_DBG_RESYNC,
	                          value, value & AIROHA_XGPON_TX_SYNC_READY, 1,
	                          3000);

	/* Restore MPI first; TX sync ready gates MBI and profile restoration. */
	airoha_xpon_xgpon_set_tx_interface_stop(xpon, AIROHA_XGPON_MPI_TX_STOP,
	                                        AIROHA_XGPON_MPI_TX_STOP_DONE,
	                                        false);
	mpi_stopped = false;
	ret = readl_poll_timeout_atomic(
		xpon->xgpon_base + AIROHA_XGPON_DBG_RESYNC, value,
		value & AIROHA_XGPON_TX_SYNC_READY, 1, 200);

out_restore:
	if (mpi_stopped)
		airoha_xpon_xgpon_set_tx_interface_stop(
			xpon, AIROHA_XGPON_MPI_TX_STOP,
			AIROHA_XGPON_MPI_TX_STOP_DONE, false);
	if (mbi_stopped)
		airoha_xpon_xgpon_set_tx_interface_stop(
			xpon, AIROHA_XGPON_MBI_TX_STOP,
			AIROHA_XGPON_MBI_TX_STOP_DONE, false);
	airoha_xgpon_write(xpon, AIROHA_XGPON_US_PROF_VLD, profile_valid);
	mutex_unlock(&xpon->ploam_lock);

	return ret;
}

void airoha_xpon_set_onu_state(struct airoha_xpon *xpon,
                               enum airoha_xgpon_onu_state state)
{
	/* ACTIVATION_ST commits the ONU-ID, EqD, and T-CONT settings together. */
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_ACTIVATION_ST,
	                         AIROHA_XGPON_ACTIVATION_STATE_MASK,
	                         FIELD_PREP(AIROHA_XGPON_ACTIVATION_STATE_MASK,
	                                    state));
	xpon->onu_state = state;
	airoha_xpon_leds_update(xpon);
}

void airoha_xpon_update_omci_link(struct airoha_xpon *xpon)
{
	const struct airoha_xpon_mode_info *mode;
	u32 key_index;
	bool ready;

	mode = airoha_xpon_mode_info(xpon->active_mode);
	if (!xpon->active_mode_valid || !mode ||
	    mode->control_protocol != AIROHA_XPON_CONTROL_OMCI || !xpon->omci)
		return;

	ready = xpon->onu_state == AIROHA_XGPON_O5 &&
	        xpon->onu_id != AIROHA_XGPON_BROADCAST_ID &&
	        xpon->crypto.default_ploam_ik_programmed &&
	        xpon->crypto.activation_keys_programmed &&
	        READ_ONCE(xpon->tx_armed);
	key_index = airoha_xgpon_read(xpon, AIROHA_XGPON_CUR_KIDX);
	airoha_xpon_omci_set_link(xpon->omci, ready,
	                          ready ? xpon->onu_id :
	                                  AIROHA_XGPON_BROADCAST_ID,
	                          !!(key_index & AIROHA_XGPON_CUR_OIK_INDEX));
}

static void airoha_xpon_xgpon_program_identity(struct airoha_xpon *xpon)
{
	const struct airoha_xpon_identity *identity =
		&xpon->identity.active_identity;
	unsigned int i;

	if (identity->serial_configured) {
		airoha_xgpon_write(
			xpon, AIROHA_XGPON_VENDOR_ID,
			airoha_xpon_bytes_to_u32(identity->serial_number));
		airoha_xgpon_write(
			xpon, AIROHA_XGPON_VS_SN,
			airoha_xpon_bytes_to_u32(identity->serial_number + 4));
	}

	/* Registration-ID words map to RGS_ID registers in reverse order. */
	for (i = 0; i < 9; i++)
		airoha_xgpon_write(
			xpon, AIROHA_XGPON_RGS_ID3_0 + i * 4,
			airoha_xpon_bytes_to_u32(identity->registration_id +
		                                 (8 - i) * 4));
}

irqreturn_t airoha_xpon_xgpon_phy_irq(struct airoha_xpon *xpon)
{
	u32 events, status, sync;

	status = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_INT_STATUS);
	events = status & AIROHA_XGPON_PHY_INT_RX_MASK;
	if (!events)
		return IRQ_NONE;

	/* SPI 43 status is W1C; link_work serializes PMA calibration. */
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_STATUS, events);
	if (READ_ONCE(xpon->stopping))
		return IRQ_HANDLED;

	/* SYNC_OK and LOF may coexist; the current XGTC state resolves the signal. */
	if ((events &
	     (AIROHA_XGPON_PHY_INT_RX_SYNC_OK | AIROHA_XGPON_PHY_INT_RX_LOF)) ==
	    (AIROHA_XGPON_PHY_INT_RX_SYNC_OK | AIROHA_XGPON_PHY_INT_RX_LOF)) {
		sync = airoha_pon_phy_read(xpon,
		                           AIROHA_XGPON_PHY_DBG_RX_SYNC_ST);
		if (FIELD_GET(AIROHA_XGPON_PHY_RX_SYNC_MASK, sync) ==
		    AIROHA_XGPON_PHY_RX_SYNC_IN)
			events &= ~AIROHA_XGPON_PHY_INT_RX_LOF;
		else
			events &= ~AIROHA_XGPON_PHY_INT_RX_SYNC_OK;
	}

	atomic_or(events, &xpon->phy_events);
	xpon->stats.phy_irq_count++;
	if (events & AIROHA_XGPON_PHY_INT_RX_RDY)
		xpon->stats.phy_rx_ready_count++;
	if (events & AIROHA_XGPON_PHY_INT_RX_SYNC_OK)
		xpon->stats.phy_sync_count++;
	if (events & AIROHA_XGPON_PHY_INT_RX_LOS)
		xpon->stats.phy_los_count++;
	if (events & AIROHA_XGPON_PHY_INT_RX_LOF)
		xpon->stats.phy_lof_count++;

	if (events &
	    (AIROHA_XGPON_PHY_INT_RX_LOS | AIROHA_XGPON_PHY_INT_RX_RDY))
		mod_delayed_work(system_wq, &xpon->link_work, 0);
	else
		queue_delayed_work(system_wq, &xpon->link_work, 0);
	return IRQ_HANDLED;
}

irqreturn_t airoha_xpon_xgpon_irq(struct airoha_xpon *xpon)
{
	u32 enabled, events, status;
	u32 fifo_error = 0, tx_error = 0, rx_error = 0, bwm_check = 0;

	status = airoha_xgpon_read(xpon, AIROHA_XGPON_INT_STATUS);
	enabled = airoha_xgpon_read(xpon, AIROHA_XGPON_INT_ENABLE);
	events = status & enabled;
	if (!events)
		return IRQ_NONE;

	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_STATUS, events);
	if (READ_ONCE(xpon->stopping))
		return IRQ_HANDLED;

	if (events & AIROHA_XGPON_INT_SN_REQUEST)
		xpon->stats.sn_request_count++;
	if (events & AIROHA_XGPON_INT_SN_SENT)
		xpon->stats.sn_sent_count++;
	if (events & AIROHA_XGPON_INT_RANGING_REQUEST) {
		u32 key_index;

		xpon->stats.ranging_request_count++;
		key_index = airoha_xgpon_read(xpon, AIROHA_XGPON_CUR_KIDX);
		if (!(key_index & AIROHA_XGPON_CUR_PIK_INDEX) &&
		    !(key_index & AIROHA_XGPON_CUR_OIK_INDEX))
			WRITE_ONCE(xpon->crypto.o4_key_switch_observed, true);
	}
	if (events & AIROHA_XGPON_INT_REGISTRATION_SENT)
		xpon->stats.registration_sent_count++;

	if (events & AIROHA_XGPON_INT_ERROR_MASK) {
		fifo_error = airoha_xgpon_read(xpon, AIROHA_XGPON_FIFO_ERR_STS);
		tx_error = airoha_xgpon_read(xpon, AIROHA_XGPON_TX_ERR_STS);
		rx_error = airoha_xgpon_read(xpon, AIROHA_XGPON_RX_ERR_STS);
		bwm_check =
			airoha_xgpon_read(xpon, AIROHA_XGPON_DBG_BWM_CHK_STS);
		WRITE_ONCE(xpon->stats.latched_fifo_error,
		           READ_ONCE(xpon->stats.latched_fifo_error) |
		                   fifo_error);
		WRITE_ONCE(xpon->stats.latched_tx_error,
		           READ_ONCE(xpon->stats.latched_tx_error) | tx_error);
		WRITE_ONCE(xpon->stats.latched_rx_error,
		           READ_ONCE(xpon->stats.latched_rx_error) | rx_error);
		WRITE_ONCE(xpon->stats.latched_bwm_check,
		           READ_ONCE(xpon->stats.latched_bwm_check) |
		                   bwm_check);
		xpon->stats.mac_error_irq_count++;
		if (fifo_error & AIROHA_XGPON_FIFO_ERR_RX_MBI_HEADER_OVERRUN)
			WRITE_ONCE(
				xpon->stats.rx_mbi_header_overrun_irq_count,
				READ_ONCE(xpon->stats
						  .rx_mbi_header_overrun_irq_count) +
					1);
		if (fifo_error & AIROHA_XGPON_FIFO_ERR_RX_MBI_PAYLOAD_OVERRUN)
			WRITE_ONCE(
				xpon->stats.rx_mbi_payload_overrun_irq_count,
				READ_ONCE(xpon->stats
						  .rx_mbi_payload_overrun_irq_count) +
					1);

		airoha_xgpon_write(xpon, AIROHA_XGPON_FIFO_ERR_STS, U32_MAX);
		airoha_xgpon_write(xpon, AIROHA_XGPON_TX_ERR_STS, U32_MAX);
		airoha_xgpon_write(xpon, AIROHA_XGPON_RX_ERR_STS, U32_MAX);
		airoha_xgpon_write(xpon, AIROHA_XGPON_DBG_BWM_CHK_STS, U32_MAX);
		dev_warn_ratelimited(
			xpon->dev,
			"XG-PON MAC error: int=0x%08x fifo=0x%08x tx=0x%08x rx=0x%08x bwm=0x%08x\n",
			(u32)(events & AIROHA_XGPON_INT_ERROR_MASK), fifo_error,
			tx_error, rx_error, bwm_check);

		if ((events & AIROHA_XGPON_INT_TX_ERROR) &&
		    (tx_error & AIROHA_XGPON_TX_ERR_LATE_START)) {
			xpon->stats.tx_late_error_count++;
			atomic_set(&xpon->tx_resync_pending, 1);
			mod_delayed_work(system_wq, &xpon->link_work, 0);
		}
	}

	if ((events & AIROHA_XGPON_INT_PLOAMD_RECV) &&
	    airoha_xpon_drain_ploamd(xpon) == AIROHA_XGPON_PLOAMD_MAX_DRAIN)
		dev_warn_ratelimited(
			xpon->dev,
			"PLOAMd FIFO drain reached the per-IRQ safety limit\n");
	if (atomic_read(&xpon->mac_restart_pending) ||
	    atomic_read(&xpon->data_path_retry_pending))
		mod_delayed_work(system_wq, &xpon->link_work, 0);

	return IRQ_HANDLED;
}

void airoha_xpon_xgpon_mask_irqs(struct airoha_xpon *xpon)
{
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE, 0);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_ENABLE, 0);
}

bool airoha_xpon_xgpon_los(struct airoha_xpon *xpon)
{
	return !!(airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_SFP_STA) &
	          AIROHA_XGPON_PHY_SFP_RX_LOS);
}

static void airoha_xpon_xgpon_hold_digital_rx_reset(struct airoha_xpon *xpon)
{
	u32 rx_ctrl;

	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RESET_CTRL);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_RESET_CTRL,
	                     rx_ctrl & ~AIROHA_XGPON_PHY_RESET_MASK);
}

static int airoha_xpon_xgpon_release_digital_rx_reset(struct airoha_xpon *xpon)
{
	u32 rx_ctrl;

	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RESET_CTRL);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_RESET_CTRL,
	                     rx_ctrl | AIROHA_XGPON_PHY_RESET_RELEASED);
	usleep_range(1000, 1200);
	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RESET_CTRL);
	if ((rx_ctrl & AIROHA_XGPON_PHY_RESET_MASK) !=
	    AIROHA_XGPON_PHY_RESET_RELEASED)
		return -EIO;

	return 0;
}

static int airoha_xpon_xgpon_enable_digital_rx(struct airoha_xpon *xpon)
{
	u32 rx_ctrl;

	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_SFP_VLD_LEVEL,
	                     xpon->frontend_link.xgpon_sfp_valid_level);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_ENABLE, 0);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_STATUS,
	                     AIROHA_XGPON_PHY_INT_RX_MASK);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_ENABLE,
	                     AIROHA_XGPON_PHY_INT_RX_MASK);

	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL,
	                     (rx_ctrl & ~AIROHA_XGPON_PHY_RX_MODE_MASK) |
	                             AIROHA_XGPON_PHY_RX_MODE_XGPON |
	                             AIROHA_XGPON_PHY_RX_ENABLE);
	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL);

	return (rx_ctrl &
	        (AIROHA_XGPON_PHY_RX_MODE_MASK | AIROHA_XGPON_PHY_RX_ENABLE)) ==
	                       (AIROHA_XGPON_PHY_RX_MODE_XGPON |
	                        AIROHA_XGPON_PHY_RX_ENABLE) ?
	               0 :
	               -EIO;
}

static int
airoha_xpon_xgpon_reset_and_enable_digital_rx(struct airoha_xpon *xpon)
{
	int ret;

	/* FIRST_PLUG_IN requires a 1 ms hold/release digital reset handoff. */
	airoha_xpon_xgpon_hold_digital_rx_reset(xpon);
	usleep_range(1000, 1200);
	ret = airoha_xpon_xgpon_release_digital_rx_reset(xpon);
	if (ret)
		return ret;

	return airoha_xpon_xgpon_enable_digital_rx(xpon);
}

static int airoha_xpon_xgpon_start_control(struct airoha_xpon *xpon)
{
	if (READ_ONCE(xpon->stopping))
		return -ESHUTDOWN;

	/* Release MAC reset after XGTC synchronization, before O2_3. */
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE, 0);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_SW_RST,
	                         AIROHA_XGPON_MAC_RESET_RELEASED,
	                         AIROHA_XGPON_MAC_RESET_RELEASED);
	airoha_xpon_xgpon_counters_start(xpon);
	airoha_xpon_xgpon_release_mac_interfaces(xpon);
	airoha_xgpon_write(xpon, AIROHA_XGPON_US_PROF_VLD, 0);
	/*
	 * Optional BWmap filters survive MAC reset. On AN7583 an inherited
	 * 0x00821f1f setting blocks the registration ACK, so the OLT dequeues
	 * the ONU right after O5 (PLOAM Deactivate_ONU-ID). Restore the stock
	 * baseline automatically on AN7583, or when explicitly forced.
	 */
	if (xgpon_stock_bwmap > 0 ||
	    (xgpon_stock_bwmap < 0 &&
	     of_device_is_compatible(xpon->dev->of_node,
				     "airoha,an7583-xpon-mac")))
		airoha_xgpon_write(xpon, AIROHA_XGPON_DBG_BWM_CHK_CTRL,
		                   AIROHA_XGPON_BWM_CHK_CTRL_STOCK);
	/* Match the AN7581 vendor response time for the selected upstream rate. */
	airoha_xgpon_update_bits(
		xpon, AIROHA_XGPON_RSP_TIME, AIROHA_XGPON_RESPONSE_TIME_MASK,
		xpon->active_mode == AIROHA_XPON_MODE_XGSPON ?
			AIROHA_XGPON_RESPONSE_TIME_XGSPON :
			AIROHA_XGPON_RESPONSE_TIME_XGPON);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_O23_O4_PLOAMU_CTRL,
	                         AIROHA_XGPON_O23_O4_SOFTWARE_REPLY, 0);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_DBG_CAP_SETTING,
	                         AIROHA_XGPON_DBG_O52_IDLE_ONLY |
	                                 AIROHA_XGPON_DBG_HW_US_OMCI_MIC |
	                                 AIROHA_XGPON_DBG_HW_DS_OMCI_MIC,
	                         AIROHA_XGPON_DBG_O52_IDLE_ONLY |
	                                 AIROHA_XGPON_DBG_HW_US_OMCI_MIC |
	                                 AIROHA_XGPON_DBG_HW_DS_OMCI_MIC);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_DBG_RESYNC,
	                         AIROHA_XGPON_TX_LATE_AUTO_RESYNC, 0);
	airoha_pon_phy_update_bits(xpon, AIROHA_XGPON_PHY_XG_CONTINUE_CTRL,
	                           AIROHA_XGPON_PHY_CONTINUE_MASK, 0);
	airoha_xpon_xgpon_program_identity(xpon);

	xpon->crypto.default_ploam_ik_programmed = false;
	xpon->crypto.activation_keys_programmed = false;
	xpon->crypto.o4_key_switch_observed = false;
	xpon->crypto.generation_runs = 0;
	xpon->crypto.generation_failed_type = 0;
	xpon->crypto.key_control_rx_count = 0;
	xpon->crypto.key_report_tx_count = 0;
	xpon->crypto.key_exchange_completed_count = 0;
	xpon->crypto.key_exchange_error_count = 0;
	airoha_xpon_clear_assignment(xpon);
	airoha_xpon_clear_tconts(xpon);
	airoha_xpon_set_onu_state(xpon, AIROHA_XGPON_O2_3);

	/* Clear bootloader state before enabling activation interrupts. */
	airoha_xpon_drain_ploamd(xpon);
	airoha_xpon_clear_mac_errors(xpon, true);
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_STATUS,
	                   AIROHA_XGPON_INT_ACTIVATION_MASK |
	                           AIROHA_XGPON_INT_ERROR_MASK);
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE,
	                   AIROHA_XGPON_INT_ACTIVATION_MASK |
	                           AIROHA_XGPON_INT_FIFO_ERROR);
	xpon->xgpon_irq_enabled = true;
	xpon->mac_initialized = true;
	airoha_xpon_xgpon_reset_rx_overrun_window(xpon);
	xpon->lifecycle = AIROHA_XPON_PROTOCOL_ACTIVATING;

	dev_info(
		xpon->dev,
		"XGTC in sync; MAC entered O2_3, SN=%s, BEN/upstream TX remains disabled\n",
		xpon->identity.active_identity.serial_configured ?
			"configured" :
			"missing");

	return 0;
}

int airoha_xpon_xgpon_prepare(struct airoha_xpon *xpon)
{
	/* Hold the XG-PON MAC in reset during PMA initialization. */
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE, 0);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_MBI_MPI_STOP,
	                         AIROHA_XGPON_MBI_MPI_STOP_MASK,
	                         AIROHA_XGPON_MBI_MPI_STOP_MASK);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_SW_RST,
	                         AIROHA_XGPON_MAC_RESET_RELEASED, 0);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_SFP_VLD_LEVEL,
	                     xpon->frontend_link.xgpon_sfp_valid_level);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_ENABLE, 0);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_INT_STATUS,
	                     AIROHA_XGPON_PHY_INT_RX_MASK);
	xpon->lifecycle = AIROHA_XPON_WAIT_OPTICAL_SIGNAL;

	return 0;
}

/* VSOL V2902A-S / AN7583 stock 5.4 SerDes-PMA calibration bringup (v3_msleep).
 * Exact call-graph order of fiber_plug_reset(): 231 MMIO bitfield writes
 * across 55 pcs_pma/pcs_ana registers plus 16 calibration pauses.
 * Executed BEFORE PCS reset release (5.4 order). 7.4 omits this
 * sequence, leaving pon-phy TX_PLL_STATUS[16] and RX_FREQ[0] unset
 * and EN7572 TX bias at 0 (O2_3 dark TX).
 */
struct an7583_prearm_op {
	u8 delay;
	u16 pad;
	u32 off;
	u32 clear;
	u32 set;
};

static const struct an7583_prearm_op an7583_prearm_54_v3_msleep[] = {
	{ 0, 0, 0x1114, 0x00000300, 0x00000200 }, /* 5.4 pc=0004fbac */
	{ 0, 0, 0x1114, 0x001f0000, 0x00020000 }, /* 5.4 pc=0004fbd0 */
	{ 0, 0, 0x1110, 0x03000000, 0x03000000 }, /* 5.4 pc=0004fbf0 */
	{ 0, 0, 0x110c, 0x00080000, 0x00000000 }, /* 5.4 pc=0004fc18 */
	{ 0, 0, 0x110c, 0x00070000, 0x00070000 }, /* 5.4 pc=0004fc38 */
	{ 0, 0, 0x0114, 0x00000100, 0x00000000 }, /* 5.4 pc=0004fc58 */
	{ 0, 0, 0x010c, 0x00000100, 0x00000000 }, /* 5.4 pc=0004fc78 */
	{ 0, 0, 0x0818, 0x00000001, 0x00000000 }, /* 5.4 pc=0004fc98 */
	{ 0, 0, 0x0818, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fcb8 */
	{ 0, 0, 0x0768, 0x01000000, 0x01000000 }, /* 5.4 pc=0004fcd8 */
	{ 0, 0, 0x0768, 0x000f0000, 0x00000000 }, /* 5.4 pc=0004fcf8 */
	{ 0, 0, 0x088c, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fd18 */
	{ 0, 0, 0x088c, 0x00000003, 0x00000001 }, /* 5.4 pc=0004fd3c */
	{ 0, 0, 0x0330, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fd58 */
	{ 0, 0, 0x033c, 0x00000100, 0x00000000 }, /* 5.4 pc=0004fd78 */
	{ 0, 0, 0x0330, 0x00010000, 0x00000000 }, /* 5.4 pc=0004fd98 */
	{ 0, 0, 0x033c, 0x00010000, 0x00000000 }, /* 5.4 pc=0004fdb8 */
	{ 0, 0, 0x0338, 0x00000001, 0x00000000 }, /* 5.4 pc=0004fdd8 */
	{ 0, 0, 0x032c, 0x00000001, 0x00000000 }, /* 5.4 pc=0004fdf8 */
	{ 0, 0, 0x010c, 0x00010000, 0x00010000 }, /* 5.4 pc=0004fe18 */
	{ 0, 0, 0x0114, 0x00010000, 0x00010000 }, /* 5.4 pc=0004fe38 */
	{ 0, 0, 0x0794, 0x01000000, 0x01000000 }, /* 5.4 pc=0004feac */
	{ 0, 0, 0x0034, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fec8 */
	{ 0, 0, 0x0864, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fee0 */
	{ 0, 0, 0x0864, 0x00000001, 0x00000000 }, /* 5.4 pc=0004fef8 */
	{ 0, 0, 0x0864, 0x00000001, 0x00000001 }, /* 5.4 pc=0004ff10 */
	{ 0, 0, 0x002c, 0x00000001, 0x00000000 }, /* 5.4 pc=0004ff24 */
	{ 0, 0, 0x0010, 0x00000001, 0x00000000 }, /* 5.4 pc=0004ff38 */
	{ 1, 0, 0, 0, 4295000 }, /* delay 4295000 us, 5.4 pc=0004ff44 */
	{ 0, 0, 0x0824, 0x01000000, 0x01000000 }, /* 5.4 pc=0004ffc8 */
	{ 0, 0, 0x0824, 0x00010000, 0x00010000 }, /* 5.4 pc=0004ffe0 */
	{ 0, 0, 0x0824, 0x00000100, 0x00000100 }, /* 5.4 pc=0004fff8 */
	{ 0, 0, 0x0824, 0x00000001, 0x00000001 }, /* 5.4 pc=00050010 */
	{ 0, 0, 0x081c, 0x01000000, 0x00000000 }, /* 5.4 pc=00050028 */
	{ 0, 0, 0x081c, 0x00010000, 0x00000000 }, /* 5.4 pc=00050040 */
	{ 0, 0, 0x081c, 0x00000100, 0x00000100 }, /* 5.4 pc=00050058 */
	{ 0, 0, 0x081c, 0x00000001, 0x00000001 }, /* 5.4 pc=00050070 */
	{ 0, 0, 0x0894, 0x00000100, 0x00000100 }, /* 5.4 pc=00050088 */
	{ 0, 0, 0x0894, 0x00000001, 0x00000001 }, /* 5.4 pc=000500a0 */
	{ 0, 0, 0x084c, 0x01000000, 0x01000000 }, /* 5.4 pc=000500b8 */
	{ 0, 0, 0x084c, 0x00010000, 0x00010000 }, /* 5.4 pc=000500d0 */
	{ 0, 0, 0x084c, 0x00000100, 0x00000000 }, /* 5.4 pc=000500e8 */
	{ 0, 0, 0x084c, 0x00000001, 0x00000000 }, /* 5.4 pc=00050100 */
	{ 0, 0, 0x0818, 0x01000000, 0x01000000 }, /* 5.4 pc=00050118 */
	{ 0, 0, 0x0818, 0x00010000, 0x00010000 }, /* 5.4 pc=0005012c */
	{ 0, 0, 0x034c, 0x01000000, 0x01000000 }, /* 5.4 pc=00050140 */
	{ 0, 0, 0x034c, 0x00010000, 0x00010000 }, /* 5.4 pc=00050154 */
	{ 0, 0, 0x034c, 0x00000100, 0x00000100 }, /* 5.4 pc=00050168 */
	{ 0, 0, 0x034c, 0x00000001, 0x00000001 }, /* 5.4 pc=0005017c */
	{ 0, 0, 0x0350, 0x00000001, 0x00000001 }, /* 5.4 pc=000501a0 */
	{ 0, 0, 0x038c, 0x00000003, 0x00000001 }, /* 5.4 pc=000501c8 */
	{ 0, 0, 0x10fc, 0x03000000, 0x00000000 }, /* 5.4 pc=000501dc */
	{ 0, 0, 0x10fc, 0x001f0000, 0x00080000 }, /* 5.4 pc=000501f4 */
	{ 0, 0, 0x10fc, 0x00000700, 0x00000500 }, /* 5.4 pc=00050210 */
	{ 0, 0, 0x10fc, 0x00000007, 0x00000005 }, /* 5.4 pc=0005022c */
	{ 0, 0, 0x0108, 0x00000100, 0x00000000 }, /* 5.4 pc=00050240 */
	{ 0, 0, 0x0108, 0x00010000, 0x00000000 }, /* 5.4 pc=00050254 */
	{ 0, 0, 0x0108, 0x01000000, 0x00000000 }, /* 5.4 pc=00050268 */
	{ 0, 0, 0x010c, 0x00000001, 0x00000000 }, /* 5.4 pc=0005027c */
	{ 0, 0, 0x0108, 0x00000001, 0x00000000 }, /* 5.4 pc=00050290 */
	{ 0, 0, 0x010c, 0x00010000, 0x00000000 }, /* 5.4 pc=000502a4 */
	{ 0, 0, 0x1100, 0x00000003, 0x00000000 }, /* 5.4 pc=000502c8 */
	{ 0, 0, 0x1108, 0x03000000, 0x00000000 }, /* 5.4 pc=000502dc */
	{ 0, 0, 0x0460, 0x00000002, 0x00000002 }, /* 5.4 pc=000502f0 */
	{ 0, 0, 0x0460, 0x00000020, 0x00000020 }, /* 5.4 pc=00050304 */
	{ 0, 0, 0x0818, 0x00010000, 0x00000000 }, /* 5.4 pc=00050318 */
	{ 1, 0, 0, 0, 429500 }, /* delay 429500 us, 5.4 pc=00050324 */
	{ 0, 0, 0x0818, 0x00010000, 0x00010000 }, /* 5.4 pc=0005033c */
	{ 0, 0, 0x0818, 0x00000001, 0x00000000 }, /* 5.4 pc=00050384 */
	{ 0, 0, 0x0818, 0x00000100, 0x00000100 }, /* 5.4 pc=00050398 */
	{ 1, 0, 0, 0, 429500 }, /* delay 429500 us, 5.4 pc=000503a4 */
	{ 0, 0, 0x0818, 0x01000000, 0x01000000 }, /* 5.4 pc=000503bc */
	{ 0, 0, 0x0818, 0x00010000, 0x00000000 }, /* 5.4 pc=000503d0 */
	{ 0, 0, 0x0818, 0x00010000, 0x00010000 }, /* 5.4 pc=000503e4 */
	{ 0, 0, 0x033c, 0x00000001, 0x00000000 }, /* 5.4 pc=00050428 */
	{ 0, 0, 0x0330, 0x00000001, 0x00000001 }, /* 5.4 pc=00050440 */
	{ 0, 0, 0x083c, 0x01000000, 0x01000000 }, /* 5.4 pc=00050458 */
	{ 0, 0, 0x083c, 0x00010000, 0x00010000 }, /* 5.4 pc=00050470 */
	{ 0, 0, 0x0840, 0x01000000, 0x01000000 }, /* 5.4 pc=00050488 */
	{ 0, 0, 0x0840, 0x00010000, 0x00010000 }, /* 5.4 pc=000504a0 */
	{ 0, 0, 0x0840, 0x00000100, 0x00000100 }, /* 5.4 pc=000504b8 */
	{ 0, 0, 0x0840, 0x00000001, 0x00000001 }, /* 5.4 pc=000504d0 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=000504e0 */
	{ 0, 0, 0x0108, 0x00000001, 0x00000000 }, /* 5.4 pc=000504f8 */
	{ 0, 0, 0x010c, 0x00000100, 0x00000000 }, /* 5.4 pc=00050510 */
	{ 0, 0, 0x0110, 0x00000001, 0x00000000 }, /* 5.4 pc=00050524 */
	{ 0, 0, 0x0114, 0x00000100, 0x00000000 }, /* 5.4 pc=00050538 */
	{ 0, 0, 0x0110, 0x00000001, 0x00000001 }, /* 5.4 pc=0005054c */
	{ 0, 0, 0x0308, 0x01000000, 0x01000000 }, /* 5.4 pc=000505b0 */
	{ 0, 0, 0x015c, 0x00000700, 0x00000400 }, /* 5.4 pc=000505cc */
	{ 0, 0, 0x0118, 0x000000ff, 0x00000008 }, /* 5.4 pc=000505ec */
	{ 0, 0, 0x0204, 0x00010000, 0x00000000 }, /* 5.4 pc=00050608 */
	{ 0, 0, 0x0328, 0x00000100, 0x00000000 }, /* 5.4 pc=00050620 */
	{ 0, 0, 0x0334, 0x00000100, 0x00000000 }, /* 5.4 pc=00050638 */
	{ 0, 0, 0x0328, 0x00000001, 0x00000000 }, /* 5.4 pc=00050650 */
	{ 0, 0, 0x0334, 0x00000001, 0x00000000 }, /* 5.4 pc=00050668 */
	{ 0, 0, 0x031c, 0x00000001, 0x00000000 }, /* 5.4 pc=00050680 */
	{ 0, 0, 0x0318, 0x00000100, 0x00000000 }, /* 5.4 pc=00050698 */
	{ 0, 0, 0x0324, 0x01000000, 0x00000000 }, /* 5.4 pc=000506b0 */
	{ 0, 0, 0x0110, 0x00000100, 0x00000000 }, /* 5.4 pc=000506c8 */
	{ 0, 0, 0x0108, 0x00000100, 0x00000000 }, /* 5.4 pc=000506dc */
	{ 0, 0, 0x030c, 0x00000001, 0x00000000 }, /* 5.4 pc=000506f0 */
	{ 0, 0, 0x0204, 0x00010000, 0x00010000 }, /* 5.4 pc=00050704 */
	{ 0, 0, 0x0328, 0x00000100, 0x00000100 }, /* 5.4 pc=00050718 */
	{ 0, 0, 0x0328, 0x00000001, 0x00000001 }, /* 5.4 pc=0005072c */
	{ 0, 0, 0x0318, 0x00000100, 0x00000100 }, /* 5.4 pc=00050740 */
	{ 0, 0, 0x0110, 0x00000100, 0x00000100 }, /* 5.4 pc=00050754 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=00050760 */
	{ 0, 0, 0x0110, 0x00000100, 0x00000000 }, /* 5.4 pc=00050778 */
	{ 0, 0, 0x0318, 0x00000100, 0x00000000 }, /* 5.4 pc=0005078c */
	{ 0, 0, 0x030c, 0x00000001, 0x00000001 }, /* 5.4 pc=000507a0 */
	{ 0, 0, 0x0894, 0x01000000, 0x01000000 }, /* 5.4 pc=00050808 */
	{ 0, 0, 0x0894, 0x00010000, 0x00010000 }, /* 5.4 pc=00050820 */
	{ 0, 0, 0x0114, 0x00000100, 0x00000000 }, /* 5.4 pc=00050838 */
	{ 0, 0, 0x010c, 0x00000100, 0x00000000 }, /* 5.4 pc=00050850 */
	{ 0, 0, 0x0304, 0x00000100, 0x00000100 }, /* 5.4 pc=00050868 */
	{ 0, 0, 0x0304, 0x00010000, 0x00010000 }, /* 5.4 pc=00050880 */
	{ 0, 0, 0x0304, 0x01000000, 0x01000000 }, /* 5.4 pc=00050898 */
	{ 0, 0, 0x0308, 0x00000001, 0x00000001 }, /* 5.4 pc=000508b0 */
	{ 0, 0, 0x0308, 0x00000100, 0x00000100 }, /* 5.4 pc=000508c8 */
	{ 0, 0, 0x032c, 0x00000001, 0x00000000 }, /* 5.4 pc=000508e0 */
	{ 0, 0, 0x0338, 0x00000001, 0x00000000 }, /* 5.4 pc=000508f8 */
	{ 0, 0, 0x0084, 0x01000000, 0x00000000 }, /* 5.4 pc=00050910 */
	{ 0, 0, 0x0084, 0x00000100, 0x00000000 }, /* 5.4 pc=00050928 */
	{ 0, 0, 0x032c, 0x01000000, 0x00000000 }, /* 5.4 pc=00050940 */
	{ 0, 0, 0x0338, 0x01000000, 0x00000000 }, /* 5.4 pc=00050958 */
	{ 0, 0, 0x0084, 0x00010000, 0x00000000 }, /* 5.4 pc=00050970 */
	{ 0, 0, 0x0084, 0x00000001, 0x00000000 }, /* 5.4 pc=00050988 */
	{ 0, 0, 0x0200, 0x00070000, 0x00020000 }, /* 5.4 pc=000509b0 */
	{ 0, 0, 0x0328, 0x00010000, 0x00000000 }, /* 5.4 pc=000509c4 */
	{ 0, 0, 0x0334, 0x00010000, 0x00000000 }, /* 5.4 pc=000509d8 */
	{ 0, 0, 0x0208, 0x00000001, 0x00000000 }, /* 5.4 pc=000509ec */
	{ 0, 0, 0x0110, 0x00010000, 0x00000000 }, /* 5.4 pc=00050a00 */
	{ 0, 0, 0x0108, 0x00010000, 0x00000000 }, /* 5.4 pc=00050a14 */
	{ 0, 0, 0x0110, 0x00000001, 0x00000000 }, /* 5.4 pc=00050a28 */
	{ 0, 0, 0x0108, 0x00000001, 0x00000000 }, /* 5.4 pc=00050a3c */
	{ 0, 0, 0x0328, 0x00010000, 0x00010000 }, /* 5.4 pc=00050a50 */
	{ 0, 0, 0x0208, 0x00000001, 0x00000001 }, /* 5.4 pc=00050a64 */
	{ 0, 0, 0x0110, 0x00010000, 0x00010000 }, /* 5.4 pc=00050a78 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=00050a84 */
	{ 0, 0, 0x0110, 0x00010000, 0x00000000 }, /* 5.4 pc=00050a9c */
	{ 0, 0, 0x0110, 0x00000001, 0x00000000 }, /* 5.4 pc=00050ab0 */
	{ 0, 0, 0x0084, 0x01000000, 0x00000000 }, /* 5.4 pc=00050ac4 */
	{ 0, 0, 0x0084, 0x00000100, 0x00000100 }, /* 5.4 pc=00050ad8 */
	{ 0, 0, 0x032c, 0x01000000, 0x00000000 }, /* 5.4 pc=00050aec */
	{ 0, 0, 0x0338, 0x01000000, 0x01000000 }, /* 5.4 pc=00050b00 */
	{ 0, 0, 0x0084, 0x00010000, 0x00000000 }, /* 5.4 pc=00050b14 */
	{ 0, 0, 0x0084, 0x00000001, 0x00000001 }, /* 5.4 pc=00050b28 */
	{ 0, 0, 0x0894, 0x01000000, 0x01000000 }, /* 5.4 pc=00050b3c */
	{ 0, 0, 0x0894, 0x00010000, 0x00000000 }, /* 5.4 pc=00050b50 */
	{ 0, 0, 0x0114, 0x00000100, 0x00000000 }, /* 5.4 pc=00050ba0 */
	{ 0, 0, 0x010c, 0x00000100, 0x00000000 }, /* 5.4 pc=00050bbc */
	{ 0, 0, 0x0308, 0x00010000, 0x00010000 }, /* 5.4 pc=00050bd4 */
	{ 0, 0, 0x032c, 0x00000001, 0x00000000 }, /* 5.4 pc=00050bf0 */
	{ 0, 0, 0x0338, 0x00000001, 0x00000000 }, /* 5.4 pc=00050c08 */
	{ 0, 0, 0x0144, 0x000000ff, 0x00000030 }, /* 5.4 pc=00050c24 */
	{ 0, 0, 0x032c, 0x00010000, 0x00000000 }, /* 5.4 pc=00050c40 */
	{ 0, 0, 0x0338, 0x00010000, 0x00000000 }, /* 5.4 pc=00050c58 */
	{ 0, 0, 0x0204, 0x00000100, 0x00000000 }, /* 5.4 pc=00050c70 */
	{ 0, 0, 0x0110, 0x01000000, 0x00000000 }, /* 5.4 pc=00050c88 */
	{ 0, 0, 0x0108, 0x01000000, 0x00000000 }, /* 5.4 pc=00050c9c */
	{ 0, 0, 0x0110, 0x00000001, 0x00000001 }, /* 5.4 pc=00050cb0 */
	{ 0, 0, 0x0108, 0x00000001, 0x00000000 }, /* 5.4 pc=00050cc4 */
	{ 0, 0, 0x032c, 0x00010000, 0x00010000 }, /* 5.4 pc=00050cd8 */
	{ 0, 0, 0x0204, 0x00000100, 0x00000100 }, /* 5.4 pc=00050cec */
	{ 0, 0, 0x0110, 0x01000000, 0x01000000 }, /* 5.4 pc=00050d00 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=00050d0c */
	{ 0, 0, 0x0110, 0x01000000, 0x00000000 }, /* 5.4 pc=00050d24 */
	{ 0, 0, 0x0110, 0x00000001, 0x00000000 }, /* 5.4 pc=00050d38 */
	{ 0, 0, 0x0898, 0x00000100, 0x00000100 }, /* 5.4 pc=00050d8c */
	{ 0, 0, 0x0898, 0x00000001, 0x00000001 }, /* 5.4 pc=00050da4 */
	{ 0, 0, 0x0840, 0x00000100, 0x00000100 }, /* 5.4 pc=00050dbc */
	{ 0, 0, 0x0840, 0x00000001, 0x00000001 }, /* 5.4 pc=00050dd4 */
	{ 0, 0, 0x0204, 0x01000000, 0x00000000 }, /* 5.4 pc=00050dec */
	{ 0, 0, 0x032c, 0x00000100, 0x00000000 }, /* 5.4 pc=00050e04 */
	{ 0, 0, 0x010c, 0x00000001, 0x00000000 }, /* 5.4 pc=00050e1c */
	{ 0, 0, 0x0338, 0x00000100, 0x00000000 }, /* 5.4 pc=00050e38 */
	{ 0, 0, 0x0114, 0x00000001, 0x00000000 }, /* 5.4 pc=00050e50 */
	{ 0, 0, 0x0204, 0x01000000, 0x01000000 }, /* 5.4 pc=00050e6c */
	{ 0, 0, 0x032c, 0x00000100, 0x00000100 }, /* 5.4 pc=00050e80 */
	{ 0, 0, 0x0114, 0x00000001, 0x00000001 }, /* 5.4 pc=00050e94 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=00050ea0 */
	{ 0, 0, 0x0114, 0x00000001, 0x00000000 }, /* 5.4 pc=00050eb8 */
	{ 0, 0, 0x0898, 0x00000100, 0x00000100 }, /* 5.4 pc=00050ecc */
	{ 0, 0, 0x0898, 0x00000001, 0x00000000 }, /* 5.4 pc=00050ee0 */
	{ 0, 0, 0x083c, 0x01000000, 0x01000000 }, /* 5.4 pc=00050ef4 */
	{ 0, 0, 0x083c, 0x00010000, 0x00000000 }, /* 5.4 pc=00050f08 */
	{ 0, 0, 0x0840, 0x01000000, 0x01000000 }, /* 5.4 pc=00050f1c */
	{ 0, 0, 0x0840, 0x00010000, 0x00000000 }, /* 5.4 pc=00050f30 */
	{ 0, 0, 0x0840, 0x00000100, 0x00000100 }, /* 5.4 pc=00050f44 */
	{ 0, 0, 0x0840, 0x00000001, 0x00000000 }, /* 5.4 pc=00050f58 */
	{ 0, 0, 0x0114, 0x00000100, 0x00000100 }, /* 5.4 pc=00050f9c */
	{ 0, 0, 0x010c, 0x00000100, 0x00000000 }, /* 5.4 pc=00050fb0 */
	{ 1, 0, 0, 0, 4295 }, /* delay 4295 us, 5.4 pc=00050fb8 */
	{ 0, 0, 0x0460, 0x00000001, 0x00000000 }, /* 5.4 pc=00051334 */
	{ 0, 0, 0x0460, 0x00000040, 0x00000000 }, /* 5.4 pc=00051348 */
	{ 0, 0, 0x0460, 0x00000020, 0x00000000 }, /* 5.4 pc=0005135c */
	{ 0, 0, 0x0460, 0x00000010, 0x00000000 }, /* 5.4 pc=00051370 */
	{ 0, 0, 0x0460, 0x00000004, 0x00000000 }, /* 5.4 pc=00051384 */
	{ 0, 0, 0x0460, 0x00000002, 0x00000000 }, /* 5.4 pc=00051398 */
	{ 0, 0, 0x0460, 0x00000008, 0x00000000 }, /* 5.4 pc=000513ac */
	{ 1, 0, 0, 0, 42950 }, /* delay 42950 us, 5.4 pc=000513b4 */
	{ 0, 0, 0x0460, 0x00000020, 0x00000020 }, /* 5.4 pc=000513c8 */
	{ 0, 0, 0x0460, 0x00000010, 0x00000010 }, /* 5.4 pc=000513dc */
	{ 0, 0, 0x0460, 0x00000008, 0x00000008 }, /* 5.4 pc=000513f0 */
	{ 0, 0, 0x0460, 0x00000001, 0x00000001 }, /* 5.4 pc=00051404 */
	{ 0, 0, 0x0460, 0x00000040, 0x00000040 }, /* 5.4 pc=00051418 */
	{ 0, 0, 0x0460, 0x00000004, 0x00000004 }, /* 5.4 pc=0005142c */
	{ 0, 0, 0x0460, 0x00000002, 0x00000002 }, /* 5.4 pc=00051440 */
	{ 0, 0, 0x0818, 0x01000000, 0x01000000 }, /* 5.4 pc=00051654 */
	{ 0, 0, 0x0818, 0x00010000, 0x00000000 }, /* 5.4 pc=00051668 */
	{ 0, 0, 0x0818, 0x00010000, 0x00010000 }, /* 5.4 pc=0005167c */
	{ 0, 0, 0x0818, 0x00000001, 0x00000001 }, /* 5.4 pc=00051690 */
	{ 0, 0, 0x0818, 0x00000100, 0x00000100 }, /* 5.4 pc=000516a4 */
	{ 1, 0, 0, 0, 859000 }, /* delay 859000 us, 5.4 pc=000516b0 */
	{ 0, 0, 0x0114, 0x01000000, 0x01000000 }, /* 5.4 pc=000511e4 */
	{ 0, 0, 0x010c, 0x01000000, 0x00000000 }, /* 5.4 pc=00051204 */
	{ 1, 0, 0, 0, 42950 }, /* delay 42950 us, 5.4 pc=0005120c */
	{ 0, 0, 0x0460, 0x00000001, 0x00000000 }, /* 5.4 pc=0005122c */
	{ 0, 0, 0x0460, 0x00000001, 0x00000001 }, /* 5.4 pc=0005124c */
	{ 1, 0, 0, 0, 429500 }, /* delay 429500 us, 5.4 pc=00051258 */
	{ 0, 0, 0x1114, 0x03000000, 0x01000000 }, /* 5.4 pc=0005129c */
	{ 0, 0, 0x0214, 0xffffffff, 0x8ff1fd53 }, /* 5.4 pc=00051480 */
	{ 0, 0, 0x0224, 0xffffffff, 0x0ff1fd53 }, /* 5.4 pc=000514a0 */
	{ 0, 0, 0x0230, 0x0000ffff, 0x00000001 }, /* 5.4 pc=000514c0 */
	{ 0, 0, 0x0210, 0x0000001f, 0x00000005 }, /* 5.4 pc=000514e0 */
	{ 0, 0, 0x0220, 0x00010000, 0x00010000 }, /* 5.4 pc=000514f8 */
	{ 0, 0, 0x0344, 0x00000001, 0x00000000 }, /* 5.4 pc=0005150c */
	{ 0, 0, 0x0344, 0x01000000, 0x00000000 }, /* 5.4 pc=00051520 */
	{ 0, 0, 0x0460, 0x00000020, 0x00000020 }, /* 5.4 pc=00051124 */
	{ 0, 0, 0x0460, 0x00000004, 0x00000004 }, /* 5.4 pc=00051138 */
	{ 0, 0, 0x0460, 0x00000002, 0x00000002 }, /* 5.4 pc=0005114c */
	{ 0, 0, 0x0460, 0x00000008, 0x00000008 }, /* 5.4 pc=00051160 */
	{ 0, 0, 0x0460, 0x00000001, 0x00000001 }, /* 5.4 pc=00051174 */
	{ 0, 0, 0x0460, 0x00000040, 0x00000040 }, /* 5.4 pc=00051188 */
	{ 0, 0, 0x0460, 0x00000010, 0x00000010 }, /* 5.4 pc=0005119c */
	{ 1, 0, 0, 0, 429500 }, /* delay 429500 us, 5.4 pc=000511a8 */
	{ 0, 0, 0x017c, 0x00000001, 0x00000000 }, /* 5.4 pc=000516e8 */
	{ 1, 0, 0, 0, 2147500 }, /* delay 2147500 us, 5.4 pc=000516f4 */
	{ 0, 0, 0x0460, 0x00000001, 0x00000000 }, /* 5.4 pc=00050ff4 */
	{ 0, 0, 0x0460, 0x00000040, 0x00000000 }, /* 5.4 pc=00051008 */
	{ 0, 0, 0x0460, 0x00000020, 0x00000000 }, /* 5.4 pc=0005101c */
	{ 0, 0, 0x0460, 0x00000010, 0x00000000 }, /* 5.4 pc=00051030 */
	{ 0, 0, 0x0460, 0x00000004, 0x00000000 }, /* 5.4 pc=00051044 */
	{ 0, 0, 0x0460, 0x00000002, 0x00000000 }, /* 5.4 pc=00051058 */
	{ 0, 0, 0x0460, 0x00000008, 0x00000000 }, /* 5.4 pc=0005106c */
	{ 1, 0, 0, 0, 214750 }, /* delay 214750 us, 5.4 pc=00051078 */
};

static void airoha_xpon_an7583_prearm_serdes(struct airoha_xpon *xpon)
{
	void __iomem *pcs;
	int i;

	/* 0x1fa8e000..0x1fa8ffff = pcs_pma (4 KiB) + pcs_ana (4 KiB). */
	pcs = ioremap(0x1fa8e000, 0x2000);
	if (!pcs) {
		dev_err(xpon->dev, "AN7583 PMA prearm: ioremap failed\n");
		return;
	}
	for (i = 0; i < ARRAY_SIZE(an7583_prearm_54_v3_msleep); i++) {
		const struct an7583_prearm_op *op = &an7583_prearm_54_v3_msleep[i];
		if (op->delay) {
			if (op->set >= 1000)
				msleep(op->set / 1000);
			else
				udelay(op->set);
			continue;
		}
		u32 v = readl(pcs + op->off);
		v &= ~op->clear;
		v |= op->set;
		writel(v, pcs + op->off);
	}
	/* pcs_pma+0x264 bits[31:24] carry eFuse lane (get_phy_efuse(0x7d,2));
	 * 0x01000000 is the 5.4 default used when no lane override is present.
	 */
	writel((readl(pcs + 0x0264) & 0xfcffffff) | 0x01000000, pcs + 0x0264);
	/* 5.4 post-fiber_plug_reset writes (0x53210 / 0x53228):
	 * BF_SET(0x1fa8e210,16,0,0) clears the calibration bits,
	 * BF_SET(0x1fa8e344,31,0,0x01000000) sets lane config. */
	u32 post = readl(pcs + 0x0210);
	post &= ~0x0001ffff;
	writel(post, pcs + 0x0210);
	writel(0x01000000, pcs + 0x0344);
	iounmap(pcs);
	dev_info(xpon->dev, "AN7583 5.4 SerDes/PMA prearm v7 applied (%zu ops)\n",
		 ARRAY_SIZE(an7583_prearm_54_v3_msleep));
}

/* Bounded diagnostic watchdog for the AN7583 TX-PLL dark state.
 * If the 231-write 5.4 calibration is later overwritten by MAC/PLOAM
 * activity, replay it up to 3 times while the PLL remains unlocked.
 * Inert on healthy hardware (bit16 set on the first check).
 */
static void airoha_xpon_an7583_dark_rearm(struct work_struct *work);
static DECLARE_DELAYED_WORK(an7583_dark_rearm_work,
	                            airoha_xpon_an7583_dark_rearm);
static struct airoha_xpon *an7583_dark_rearm_xpon;
static unsigned int an7583_dark_rearm_tries;

static void airoha_xpon_an7583_dark_rearm(struct work_struct *work)
{
	struct airoha_xpon *xpon = an7583_dark_rearm_xpon;
	u32 pll;

	if (!xpon || !READ_ONCE(xpon->rx_active))
		return;
	pll = airoha_pon_phy_read(xpon, 0x0420);
	if (pll & 0x00010000) {
		dev_info(xpon->dev,
			 "AN7583 TX PLL locked (0x%08x), dark rearm idle\n", pll);
		return;
	}
	if (an7583_dark_rearm_tries >= 3) {
		dev_warn(xpon->dev,
			 "AN7583 TX PLL still dark (0x%08x) after 3 replays\n", pll);
		return;
	}
	an7583_dark_rearm_tries++;
	dev_info(xpon->dev,
		 "AN7583 dark rearm %u/3: TX_PLL=0x%08x, replaying prearm\n",
		 an7583_dark_rearm_tries, pll);
	airoha_xpon_an7583_prearm_serdes(xpon);
	msleep(350);
	dev_info(xpon->dev, "AN7583 dark rearm %u: TX_PLL after=0x%08x\n",
		 an7583_dark_rearm_tries, airoha_pon_phy_read(xpon, 0x0420));
	mod_delayed_work(system_wq, &an7583_dark_rearm_work,
	                 msecs_to_jiffies(5000));
}

int airoha_xpon_xgpon_start_rx(struct airoha_xpon *xpon)
{
	enum airoha_pcs_pon_mode pcs_mode;
	bool retrain;
	u32 onu_id;
	int ret;

	pcs_mode = xpon->active_mode == AIROHA_XPON_MODE_XGSPON ?
	                   AIROHA_PCS_PON_MODE_XGSPON :
	                   AIROHA_PCS_PON_MODE_XGPON;
	retrain = xpon->pcs_profile_valid && xpon->pcs_profile == pcs_mode;
	if (!retrain) {
		ret = airoha_pcs_pon_config_rx(
			xpon->pcs, pcs_mode,
			xpon->frontend_link.pma_xpon_setting0,
			xpon->frontend_link.pma_xpon_setting1);
		if (!ret) {
			xpon->pcs_profile = pcs_mode;
			xpon->pcs_profile_valid = true;
		}
	} else {
		usleep_range(2000, 2500);
		airoha_xpon_xgpon_hold_digital_rx_reset(xpon);
		usleep_range(1000, 1200);
		ret = airoha_pcs_pon_retrain_rx(xpon->pcs);
		if (ret) {
			airoha_xpon_xgpon_release_digital_rx_reset(xpon);
			return ret;
		}
		usleep_range(1000, 1200);
	}
	if (ret)
		return ret;
	/* Must run AFTER config_rx()/retrain_rx(): their SerDes init
	 * otherwise overwrites the 5.4 calibration (V3/V4 hardware).
	 * Recovery calls start_rx() with retrain=true; skipping prearm
	 * there wiped 9/11 regs back to the dark state (V4/V5 probe). */
	airoha_xpon_an7583_prearm_serdes(xpon);
	msleep(350);
	xpon->lifecycle = AIROHA_XPON_PMA_CONFIGURED;

	if (retrain) {
		ret = airoha_xpon_xgpon_release_digital_rx_reset(xpon);
		if (!ret)
			ret = airoha_xpon_xgpon_enable_digital_rx(xpon);
		if (!ret)
			usleep_range(8000, 9000);
	} else {
		ret = airoha_xpon_xgpon_reset_and_enable_digital_rx(xpon);
	}
	if (ret)
		return ret;

	xpon->lifecycle = AIROHA_XPON_WAIT_LINE_SYNC;
	xpon->rx_active = true;
	xpon->stats.rx_start_count++;
	xpon->no_sync_since = jiffies;
	/* Stock 5.4 pre-TX-arm pon-phy side: RX_SD_CTRL=1, RX_SYNC_CTRL mode 4
	 * (0x30202) and 0x0a84|=0x32. 7.4 enable_digital_rx() selects mode 1
	 * (0x00030102); re-apply the 5.4 golden field after digital RX enable. */
	{
		u32 rx_sd = airoha_pon_phy_read(xpon, 0x093c);
		u32 rx_sync = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL);
		u32 rx_amp = airoha_pon_phy_read(xpon, 0x0a84);
		airoha_pon_phy_write(xpon, 0x093c, rx_sd | 0x00000001);
		airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL,
		                     (rx_sync & ~0x00000700) |
		                             AIROHA_XGPON_PHY_RX_ENABLE | 0x00000200);
		airoha_pon_phy_write(xpon, 0x0a84, rx_amp | 0x32);
	}

	an7583_dark_rearm_xpon = xpon;
	an7583_dark_rearm_tries = 0;
	mod_delayed_work(system_wq, &an7583_dark_rearm_work,
	                 msecs_to_jiffies(6000));
	onu_id = airoha_xgpon_read(xpon, AIROHA_XGPON_ONU_ID);
	dev_info(
		xpon->dev,
		"XG-PON RX started, irq=%d, ONU-ID=%lu (%s), burst TX remains disabled\n",
		xpon->mac_irq, FIELD_GET(AIROHA_XGPON_ONU_ID_MASK, onu_id),
		onu_id & AIROHA_XGPON_ONU_ID_VALID ? "valid" : "invalid");

	return 0;
}

static const u32 airoha_xpon_xgpon_counter_registers[AIROHA_XPON_MIB_COUNT] = {
	[AIROHA_XPON_MIB_XGTC_RX] = AIROHA_XGPON_RX_XGTC_CNT,
	[AIROHA_XPON_MIB_BURSTS_TX] = AIROHA_XGPON_TX_BURST_CNT,
	[AIROHA_XPON_MIB_PLOAMD_RX] = AIROHA_XGPON_RX_PLOAMD_CNT,
	[AIROHA_XPON_MIB_PLOAMU_TX] = AIROHA_XGPON_TX_PLOAMU_CNT,
	[AIROHA_XPON_MIB_XGEM_RX] = AIROHA_XGPON_RX_XGEM_CNT,
	[AIROHA_XPON_MIB_XGEM_TX] = AIROHA_XGPON_TX_XGEM_CNT,
};

void airoha_xpon_xgpon_counters_start(struct airoha_xpon *xpon)
{
	unsigned int i;

	lockdep_assert_held(&xpon->state_lock);
	for (i = 0; i < ARRAY_SIZE(airoha_xpon_xgpon_counter_registers); i++)
		xpon->stats.mib_last[i] = airoha_xgpon_read(
			xpon, airoha_xpon_xgpon_counter_registers[i]);
}

void airoha_xpon_xgpon_counters_update(struct airoha_xpon *xpon)
{
	unsigned int i;

	lockdep_assert_held(&xpon->state_lock);
	if (!xpon->rx_active || !xpon->mac_initialized)
		return;

	/* u32 subtraction accounts for hardware counter wrap across MAC activations. */
	for (i = 0; i < ARRAY_SIZE(airoha_xpon_xgpon_counter_registers); i++) {
		u32 value = airoha_xgpon_read(
			xpon, airoha_xpon_xgpon_counter_registers[i]);

		xpon->stats.mib_total[i] +=
			(u32)(value - xpon->stats.mib_last[i]);
		xpon->stats.mib_last[i] = value;
	}
}

void airoha_xpon_xgpon_stop_rx(struct airoha_xpon *xpon)
{
	u32 rx_ctrl;
	int ret;

	atomic_set(&xpon->tx_resync_pending, 0);
	if (xpon->xgpon_irq_enabled) {
		airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE, 0);
		xpon->xgpon_irq_enabled = false;
		synchronize_irq(xpon->mac_irq);
	}

	airoha_xpon_xgpon_counters_update(xpon);
	ret = airoha_pcs_pon_stop_rx(xpon->pcs);
	if (ret)
		dev_warn_ratelimited(xpon->dev, "PON PMA PLUG_OUT failed: %d\n",
		                     ret);
	rx_ctrl = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL);
	airoha_pon_phy_write(xpon, AIROHA_XGPON_PHY_RX_SYNC_CTRL,
	                     rx_ctrl & ~AIROHA_XGPON_PHY_RX_ENABLE);
	if (xpon->mac_initialized)
		airoha_xpon_xgpon_stop_mac_interfaces(xpon, "rx-deactivate");
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_SW_RST,
	                         AIROHA_XGPON_MAC_RESET_RELEASED, 0);
	airoha_xpon_clear_assignment(xpon);
	xpon->onu_state = AIROHA_XGPON_O1;
	xpon->mac_initialized = false;
	xpon->crypto.default_ploam_ik_programmed = false;
	xpon->crypto.activation_keys_programmed = false;
	xpon->crypto.o4_key_switch_observed = false;
	xpon->burst_profile_programmed = false;
	xpon->rx_active = false;
	airoha_xpon_xgpon_reset_rx_overrun_window(xpon);
	xpon->lifecycle = AIROHA_XPON_WAIT_OPTICAL_SIGNAL;
}

void airoha_xpon_xgpon_restart_mac(struct airoha_xpon *xpon, const char *reason)
{
	airoha_xpon_xgpon_counters_update(xpon);
	atomic_set(&xpon->tx_resync_pending, 0);
	airoha_xgpon_write(xpon, AIROHA_XGPON_INT_ENABLE, 0);
	xpon->xgpon_irq_enabled = false;
	synchronize_irq(xpon->mac_irq);
	if (xpon->mac_initialized)
		airoha_xpon_xgpon_stop_mac_interfaces(xpon, reason);
	airoha_xgpon_update_bits(xpon, AIROHA_XGPON_SW_RST,
	                         AIROHA_XGPON_MAC_RESET_RELEASED, 0);
	airoha_xpon_clear_assignment(xpon);
	airoha_xpon_set_onu_state(xpon, AIROHA_XGPON_O1);
	xpon->mac_initialized = false;
	xpon->crypto.default_ploam_ik_programmed = false;
	xpon->crypto.activation_keys_programmed = false;
	xpon->crypto.o4_key_switch_observed = false;
	xpon->burst_profile_programmed = false;
	airoha_xpon_xgpon_reset_rx_overrun_window(xpon);
	xpon->lifecycle = AIROHA_XPON_WAIT_LINE_SYNC;

	dev_info(xpon->dev, "XG-PON MAC epoch reset (%s); PHY RX retained\n",
	         reason);
}

static void airoha_xpon_xgpon_recover_no_sync(struct airoha_xpon *xpon,
                                              unsigned long *delay)
{
	unsigned long deadline;
	bool full_reinit;
	int ret;

	if (!xpon->no_sync_since)
		xpon->no_sync_since = jiffies;
	deadline = xpon->no_sync_since +
	           msecs_to_jiffies(AIROHA_XPON_NO_SYNC_RECOVERY_MS);
	if (time_before(jiffies, deadline)) {
		if (time_before(deadline, jiffies + *delay))
			*delay = deadline - jiffies;
		return;
	}

	xpon->stats.no_ready_recovery_count++;
	full_reinit = (xpon->stats.no_ready_recovery_count + 3) %
	                      AIROHA_XPON_FULL_REINIT_PERIOD ==
	              0;
	airoha_xpon_xgpon_stop_rx(xpon);
	if (full_reinit) {
		airoha_xpon_xgpon_hold_digital_rx_reset(xpon);
		xpon->pcs_profile_valid = false;
		xpon->stats.full_reinit_count++;
		dev_warn_ratelimited(
			xpon->dev,
			"optical signal present without XGTC sync; running full PON PHY reinitialization (recovery %u)\n",
			xpon->stats.no_ready_recovery_count);
	} else {
		dev_warn_ratelimited(
			xpon->dev,
			"optical signal present without XGTC sync; running short PMA recovery (recovery %u)\n",
			xpon->stats.no_ready_recovery_count);
	}

	ret = airoha_xpon_xgpon_start_rx(xpon);
	if (ret) {
		xpon->last_start_error = ret;
		xpon->lifecycle = AIROHA_XPON_ERROR;
		*delay = msecs_to_jiffies(AIROHA_XPON_RETRAIN_RETRY_MS);
	} else {
		xpon->last_start_error = 0;
	}
}

static void airoha_xpon_xgpon_advance_xgtc(struct airoha_xpon *xpon,
                                           unsigned long *delay)
{
	u32 sync = airoha_pon_phy_read(xpon, AIROHA_XGPON_PHY_DBG_RX_SYNC_ST);
	u32 sync_state = FIELD_GET(AIROHA_XGPON_PHY_RX_SYNC_MASK, sync);
	int ret;

	if (sync_state == AIROHA_XGPON_PHY_RX_SYNC_IN) {
		xpon->no_sync_since = 0;
		xpon->stats.no_ready_recovery_count = 0;
		if (!xpon->mac_initialized) {
			ret = airoha_xpon_xgpon_start_control(xpon);
			if (ret) {
				xpon->last_start_error = ret;
				xpon->lifecycle = AIROHA_XPON_ERROR;
				*delay = msecs_to_jiffies(
					AIROHA_XPON_RETRAIN_RETRY_MS);
				return;
			}
		}
		ret = airoha_xpon_try_arm_upstream(xpon);
		if (ret) {
			xpon->last_start_error = ret;
			dev_warn_ratelimited(
				xpon->dev,
				"failed to arm upstream BEN: %d; remaining receive-only and retrying\n",
				ret);
		}
		return;
	}

	if (xpon->mac_initialized) {
		unsigned long deadline;

		if (!xpon->no_sync_since)
			xpon->no_sync_since = jiffies;
		deadline = xpon->no_sync_since +
		           msecs_to_jiffies(AIROHA_XPON_SYNC_LOSS_CONFIRM_MS);
		if (time_before(jiffies, deadline)) {
			if (time_before(deadline, jiffies + *delay))
				*delay = deadline - jiffies;
			return;
		}
		dev_warn_ratelimited(
			xpon->dev,
			"XGTC sync lost; resetting MAC epoch while retaining PHY RX\n");
		airoha_xpon_xgpon_restart_mac(xpon, "PHY LOF");
		*delay = msecs_to_jiffies(AIROHA_XPON_LINK_POLL_MS);
		return;
	}

	airoha_xpon_xgpon_recover_no_sync(xpon, delay);
}

static bool
airoha_xpon_xgpon_check_rx_mbi_overrun_locked(struct airoha_xpon *xpon)
{
	unsigned long now = jiffies;
	u32 total, delta;

	lockdep_assert_held(&xpon->state_lock);

	total = READ_ONCE(xpon->stats.rx_mbi_header_overrun_irq_count) +
	        READ_ONCE(xpon->stats.rx_mbi_payload_overrun_irq_count);
	delta = total - xpon->stats.rx_mbi_overrun_last;
	xpon->stats.rx_mbi_overrun_last = total;

	if (!READ_ONCE(xgpon_rx_overrun_recovery) || !xpon->mac_initialized ||
	    xpon->onu_state != AIROHA_XGPON_O5) {
		airoha_xpon_xgpon_reset_rx_overrun_window(xpon);
		return false;
	}

	if (xpon->stats.rx_mbi_overrun_cooldown_active &&
	    time_after_eq(now, xpon->stats.rx_mbi_overrun_cooldown_until))
		xpon->stats.rx_mbi_overrun_cooldown_active = false;

	if (delta) {
		if (!xpon->stats.rx_mbi_overrun_active) {
			xpon->stats.rx_mbi_overrun_active = true;
			xpon->stats.rx_mbi_overrun_since = now;
			xpon->stats.rx_mbi_overrun_window_events = 0;
		}
		xpon->stats.rx_mbi_overrun_last_event = now;
		xpon->stats.rx_mbi_overrun_window_events += delta;
	} else if (xpon->stats.rx_mbi_overrun_active &&
	           time_after(now,
	                      xpon->stats.rx_mbi_overrun_last_event +
	                              msecs_to_jiffies(
	                                      AIROHA_XGPON_RX_MBI_OVERRUN_QUIET_MS))) {
		airoha_xpon_xgpon_reset_rx_overrun_window(xpon);
		return false;
	}

	if (!xpon->stats.rx_mbi_overrun_active ||
	    xpon->stats.rx_mbi_overrun_cooldown_active ||
	    xpon->stats.rx_mbi_overrun_window_events <
	            AIROHA_XGPON_RX_MBI_OVERRUN_MIN_EVENTS ||
	    time_before(now,
	                xpon->stats.rx_mbi_overrun_since +
	                        msecs_to_jiffies(
	                                AIROHA_XGPON_RX_MBI_OVERRUN_WINDOW_MS)))
		return false;

	xpon->stats.rx_mbi_overrun_recovery_count++;
	xpon->stats.rx_mbi_overrun_cooldown_active = true;
	xpon->stats.rx_mbi_overrun_cooldown_until =
		now + msecs_to_jiffies(AIROHA_XGPON_RX_MBI_OVERRUN_COOLDOWN_MS);
	dev_warn(
		xpon->dev,
		"sustained O5 RX MBI FIFO overrun storm (%u events over %u ms); resetting XG-PON MAC epoch (recovery %u)\n",
		xpon->stats.rx_mbi_overrun_window_events,
		jiffies_to_msecs(now - xpon->stats.rx_mbi_overrun_since),
		xpon->stats.rx_mbi_overrun_recovery_count);
	airoha_xpon_xgpon_restart_mac(xpon, "RX MBI FIFO overrun");

	return true;
}

void airoha_xpon_xgpon_advance(struct airoha_xpon *xpon, u32 phy_events,
                               unsigned long *delay)
{
	int ret;

	if (atomic_xchg(&xpon->tx_resync_pending, 0) && xpon->mac_initialized &&
	    xpon->tx_armed) {
		xpon->stats.tx_resync_count++;
		ret = airoha_xpon_xgpon_resync_tx_locked(xpon);
		if (ret) {
			xpon->stats.tx_resync_failure_count++;
			dev_warn_ratelimited(
				xpon->dev, "XG-PON TX late resync failed: %d\n",
				ret);
		} else {
			dev_info_ratelimited(
				xpon->dev, "XG-PON TX late resync completed\n");
		}
	}

	if ((phy_events & AIROHA_XGPON_PHY_INT_RX_RDY) && xpon->rx_active &&
	    !xpon->mac_initialized)
		airoha_xpon_xgpon_stop_rx(xpon);

	if (!xpon->rx_active) {
		ret = airoha_xpon_xgpon_start_rx(xpon);
		if (ret) {
			xpon->last_start_error = ret;
			xpon->lifecycle = AIROHA_XPON_ERROR;
			*delay = msecs_to_jiffies(AIROHA_XPON_RETRAIN_RETRY_MS);
			dev_err_ratelimited(
				xpon->dev,
				"failed to start PON RX with optical signal present: %d; BEN remains disabled, retrying\n",
				ret);
		} else {
			xpon->last_start_error = 0;
		}
		return;
	}

	if (airoha_xpon_xgpon_check_rx_mbi_overrun_locked(xpon)) {
		*delay = msecs_to_jiffies(AIROHA_XPON_LINK_POLL_MS);
		return;
	}

	airoha_xpon_xgpon_advance_xgtc(xpon, delay);
}

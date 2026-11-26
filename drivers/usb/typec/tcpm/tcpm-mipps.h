/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by tcpm.c: all state is serialized by port->lock. */
#if IS_ENABLED(CONFIG_TYPEC_TCPM_XIAOMI_MIPPS)

static bool tcpm_mipps_partner(struct tcpm_port *port)
{
	int i;

	for (i = 0; i < port->mode_data.nsvids; i++)
		if (port->mode_data.svids[i] == USB_PD_MI_SVID)
			return true;
	return false;
}

static void tcpm_mipps_verify(struct tcpm_port *port)
{
	/* Seed/key pair 0 from xiaomi-mipps-auth; the challenge is never reused. */
	static const u8 key[32] = {
		0x5c, 0x4d, 0x41, 0x79, 0xda, 0x15, 0x01, 0xed,
		0x11, 0x74, 0x74, 0x92, 0xe2, 0x60, 0x83, 0xd9,
		0x6b, 0x8f, 0xbc, 0x73, 0xc8, 0x2e, 0x7b, 0xdf,
		0x5d, 0x32, 0x55, 0xc2, 0xa0, 0x36, 0xa1, 0xdc,
	};
	u8 message[20], digest[SHA256_DIGEST_SIZE], reply[16];
	int i;

	memcpy(message, port->mipps_challenge, 16);
	put_unaligned_be32(port->adapter_id, message + 16);
	hmac_sha256_usingrawkey(key, sizeof(key), message, sizeof(message), digest);
	for (i = 0; i < USBPD_UVDM_SS_LEN; i++)
		put_unaligned_be32(port->vdm_data.digest[i], reply + i * 4);
	port->mipps_verified = !memcmp(digest, reply, sizeof(reply));
	memzero_explicit(message, sizeof(message));
	memzero_explicit(digest, sizeof(digest));
	memzero_explicit(reply, sizeof(reply));
}

static void tcpm_mipps_work(struct work_struct *work)
{
	static const u8 seed[16] = {
		0xd6, 0xe9, 0x77, 0x05, 0x06, 0xc7, 0xf5, 0xf4,
		0xdf, 0x7a, 0x40, 0x00, 0x8c, 0x74, 0x67, 0xb8,
	};
	struct tcpm_port *port = container_of(to_delayed_work(work),
					     struct tcpm_port, mipps_work);
	u32 payload[USBPD_UVDM_SS_LEN] = { };
	unsigned int delay = 20;
	int i, count = 0, ret;

	mutex_lock(&port->lock);
	if (!port->registered || !port->attached || !port->mipps_started ||
	    port->pwr_role != TYPEC_SINK || !port->explicit_contract)
		goto out;
	if (time_after_eq(jiffies, port->mipps_deadline)) {
		dev_info(port->dev, "MiPPS authentication timed out (command %u)\n",
			 port->mipps_cmd);
		goto stop;
	}

	if (port->data_role != TYPEC_HOST && !port->mipps_role_swap) {
		port->upcoming_state = DR_SWAP_SEND;
		ret = tcpm_ams_start(port, DATA_ROLE_SWAP);
		if (ret == -EAGAIN)
			port->upcoming_state = INVALID_STATE;
		else
			port->mipps_role_swap = true;
		goto retry;
	}

	if (!tcpm_mipps_partner(port)) {
		if (port->vdm_discovery_state != VDM_DISCOVERY_COMPLETE)
                       goto retry;
		goto stop;
	}

	if (!port->adapter_id || port->nr_source_caps < 2)
		goto stop;

	if (port->mipps_waiting) {
		if (port->mipps_cmd <= USBPD_UVDM_AUTHENTICATION &&
		    port->uvdm_state != port->mipps_cmd)
			goto retry;
		if (port->mipps_cmd == USBPD_UVDM_AUTHENTICATION)
			tcpm_mipps_verify(port);
		if (port->mipps_cmd == USBPD_UVDM_REMOVE_COMPENSATION) {
			dev_info(port->dev, "MiPPS authentication %s\n",
				 port->mipps_verified ? "passed" : "failed");
			power_supply_changed(port->psy);
			goto stop;
		}
		port->mipps_cmd++;
		port->mipps_waiting = false;
	}

	switch (port->mipps_cmd) {
	case USBPD_UVDM_SESSION_SEED:
		for (i = 0; i < USBPD_UVDM_SS_LEN; i++)
			payload[i] = get_unaligned_be32(seed + i * 4);
		count = USBPD_UVDM_SS_LEN;
		delay = 500;
		break;
	case USBPD_UVDM_AUTHENTICATION:
		get_random_bytes(port->mipps_challenge, sizeof(port->mipps_challenge));
		for (i = 0; i < USBPD_UVDM_SS_LEN; i++)
			payload[i] = get_unaligned_be32(port->mipps_challenge + i * 4);
		count = USBPD_UVDM_SS_LEN;
		delay = 500;
		break;
	case USBPD_UVDM_VERIFIED:
	case USBPD_UVDM_REMOVE_COMPENSATION:
		payload[0] = port->mipps_verified;
		count = 1;
		delay = 100;
		break;
	}
	port->uvdm_state = USBPD_UVDM_NAN_ACK;
	tcpm_queue_vdm(port, UVDM_HDR(USB_PD_MI_SVID, USBPD_VDM_REQUEST,
				     port->mipps_cmd), payload, count, TCPC_TX_SOP);
	port->mipps_waiting = true;
	port->mipps_deadline = jiffies + msecs_to_jiffies(2000);
retry:
	mod_delayed_work(system_wq, &port->mipps_work, msecs_to_jiffies(delay));
	goto out;
stop:
	port->mipps_waiting = false;
	memzero_explicit(port->mipps_challenge, sizeof(port->mipps_challenge));
out:
	mutex_unlock(&port->lock);
}
#endif

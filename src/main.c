/*
 * Copyright (c) 2025 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/**
 * @file main.c
 * @brief HMI-Actuator BLE Demo with Shell Control
 *
 * Production-quality BLE demo for low-latency HMI-to-actuator communication.
 * Uses shell commands for runtime configuration and control.
 *
 * Shell Commands:
 *   demo start <central|peripheral>  - Start as central (HMI) or peripheral (actuator)
 *   demo stop                        - Stop advertising/scanning and disconnect
 *   demo phy <1m|2m|coded>          - Change PHY (default: 1M)
 *   demo interval <min> [max]       - Set connection interval in us (125us units)
 *   demo status                      - Show current status
 *   demo disconnect                  - Disconnect current connection
 */

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <stdlib.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_vs.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/net_buf.h>

#include <bluetooth/services/latency.h>
#include <bluetooth/services/latency_client.h>
#include <bluetooth/scan.h>
#include <bluetooth/gatt_dm.h>

#include <dk_buttons_and_leds.h>

LOG_MODULE_REGISTER(hmi_actuator, LOG_LEVEL_INF);

/* Device naming */
#define DEVICE_NAME     CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

/* LED definitions */
#define CON_STATUS_LED  DK_LED1
#define LED_BLINK_INTERVAL_MS 500

/* GPIO for latency test trigger */
#define LATENCY_TEST_NODE DT_ALIAS(latencytest)
#if DT_NODE_EXISTS(LATENCY_TEST_NODE)
static const struct gpio_dt_spec latency_gpio = GPIO_DT_SPEC_GET(LATENCY_TEST_NODE, gpios);
#define HAS_LATENCY_GPIO 1
#else
#define HAS_LATENCY_GPIO 0
#endif

/* Connection interval settings */
#define INTERVAL_INITIAL_UNITS   8      /* 10ms in 1.25ms units */
#define INTERVAL_INITIAL_US      10000  /* 10ms */
#define INTERVAL_MIN_US          750    /* 0.75ms */
#define RSSI_POLL_INTERVAL_MS    1000
#define LATENCY_POLL_INTERVAL_MS 200

/* State machine */
enum demo_state {
	STATE_IDLE,
	STATE_ADVERTISING,
	STATE_SCANNING,
	STATE_CONNECTED,
};

enum demo_role {
	ROLE_NONE,
	ROLE_PERIPHERAL,
	ROLE_CENTRAL,
};

/* Global state */
static enum demo_state current_state = STATE_IDLE;
static enum demo_role current_role = ROLE_NONE;
static struct bt_conn *default_conn;
static bool bt_initialized;

/* PHY configuration - default to 1M */
static uint8_t preferred_phy = BT_GAP_LE_PHY_1M;

/* Connection interval configuration */
static uint32_t target_interval_min_us = INTERVAL_MIN_US;
static uint32_t target_interval_max_us = INTERVAL_INITIAL_US;

/* SCI state */
static uint16_t local_min_interval_us;
static uint16_t remote_min_interval_us;
static uint16_t remote_min_interval_handle;
static bool sci_discovery_done;

/* Latency service */
static struct bt_latency latency;
static struct bt_latency_client latency_client;
static uint32_t last_latency_us;
static uint32_t latency_send_time;  /* Timestamp when latency request was sent */

/* Work items */
static struct k_work_delayable led_work;
static struct k_work_delayable rssi_work;
static struct k_work_delayable latency_work;
static struct k_work reconnect_work;
static bool led_state;

/* Synchronization */
static K_SEM_DEFINE(phy_updated_sem, 0, 1);
static K_SEM_DEFINE(min_interval_read_sem, 0, 1);
static K_SEM_DEFINE(frame_space_updated_sem, 0, 1);
static K_SEM_DEFINE(discovery_complete_sem, 0, 1);

/* Connection parameters */
static struct bt_le_conn_param conn_param = {
	.interval_min = INTERVAL_INITIAL_UNITS,
	.interval_max = INTERVAL_INITIAL_UNITS,
	.latency = 0,
	.timeout = 400,
};

/** @brief UUID of the SCI Min Interval Service. **/
#define BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE_VAL \
	BT_UUID_128_ENCODE(0x1c840001, 0x49ac, 0x4905, 0x9702, 0x6e836da4cadd)

#define BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE \
	BT_UUID_DECLARE_128(BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE_VAL)

/** @brief UUID of the SCI Min Interval Characteristic. **/
#define BT_UUID_VS_SCI_MIN_INTERVAL_CHAR_VAL \
	BT_UUID_128_ENCODE(0x1c840002, 0x49ac, 0x4905, 0x9702, 0x6e836da4cadd)

#define BT_UUID_VS_SCI_MIN_INTERVAL_CHAR \
	BT_UUID_DECLARE_128(BT_UUID_VS_SCI_MIN_INTERVAL_CHAR_VAL)

/** @brief UUID of the Command Service for actuator control. **/
#define BT_UUID_VS_CMD_SERVICE_VAL \
	BT_UUID_128_ENCODE(0x2c840001, 0x49ac, 0x4905, 0x9702, 0x6e836da4cadd)

#define BT_UUID_VS_CMD_SERVICE \
	BT_UUID_DECLARE_128(BT_UUID_VS_CMD_SERVICE_VAL)

/** @brief UUID of the Command Characteristic. **/
#define BT_UUID_VS_CMD_CHAR_VAL \
	BT_UUID_128_ENCODE(0x2c840002, 0x49ac, 0x4905, 0x9702, 0x6e836da4cadd)

#define BT_UUID_VS_CMD_CHAR BT_UUID_DECLARE_128(BT_UUID_VS_CMD_CHAR_VAL)

/* Forward declarations */
static int start_advertising(void);
static int stop_advertising(void);
static int start_scanning(void);
static int stop_scanning(void);
static void reconnect_work_handler(struct k_work *work);
static void apply_tx_power_to_conn(void);

/*
 * Helper functions
 */
static const char *state_to_str(enum demo_state state)
{
	switch (state) {
	case STATE_IDLE: return "idle";
	case STATE_ADVERTISING: return "advertising";
	case STATE_SCANNING: return "scanning";
	case STATE_CONNECTED: return "connected";
	default: return "unknown";
	}
}

static const char *role_to_str(enum demo_role role)
{
	switch (role) {
	case ROLE_NONE: return "none";
	case ROLE_PERIPHERAL: return "peripheral";
	case ROLE_CENTRAL: return "central";
	default: return "unknown";
	}
}

static const char *phy_to_str(uint8_t phy)
{
	switch (phy) {
	case BT_GAP_LE_PHY_1M: return "1M";
	case BT_GAP_LE_PHY_2M: return "2M";
	case BT_GAP_LE_PHY_CODED: return "Coded";
	default: return "Unknown";
	}
}

/*
 * LED Control
 */
static void led_work_handler(struct k_work *work)
{
	if (current_state != STATE_CONNECTED) {
		led_state = !led_state;
		dk_set_led(CON_STATUS_LED, led_state);
		k_work_reschedule(&led_work, K_MSEC(LED_BLINK_INTERVAL_MS));
	}
}

static void led_update(void)
{
	if (current_state == STATE_CONNECTED) {
		k_work_cancel_delayable(&led_work);
		dk_set_led_on(CON_STATUS_LED);
	} else if (current_state != STATE_IDLE) {
		k_work_reschedule(&led_work, K_NO_WAIT);
	} else {
		k_work_cancel_delayable(&led_work);
		dk_set_led_off(CON_STATUS_LED);
	}
}

/*
 * RSSI Reading using standard HCI command
 */
static int read_conn_rssi(uint16_t handle, int8_t *rssi)
{
	struct net_buf *buf, *rsp = NULL;
	struct bt_hci_cp_read_rssi *cp;
	struct bt_hci_rp_read_rssi *rp;
	int err;

	buf = bt_hci_cmd_alloc(K_MSEC(100));
	if (!buf) {
		return -ENOMEM;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	cp->handle = sys_cpu_to_le16(handle);

	err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, buf, &rsp);
	if (err) {
		return err;
	}

	rp = (void *)rsp->data;
	*rssi = rp->rssi;

	net_buf_unref(rsp);
	return 0;
}

static void rssi_work_handler(struct k_work *work)
{
	uint16_t conn_handle;
	int8_t rssi = 0;
	int err;

	if (!default_conn || current_state != STATE_CONNECTED) {
		return;
	}

	err = bt_hci_get_conn_handle(default_conn, &conn_handle);
	if (err) {
		LOG_DBG("Failed to get connection handle");
		goto reschedule;
	}

	err = read_conn_rssi(conn_handle, &rssi);
	if (err) {
		LOG_WRN("RSSI read failed: %d", err);
	} else {
		LOG_INF("RSSI: %d dBm", rssi);
	}

reschedule:
	if (current_state == STATE_CONNECTED) {
		k_work_reschedule(&rssi_work, K_MSEC(RSSI_POLL_INTERVAL_MS));
	}
}

/*
 * Latency measurement work
 */
static void latency_work_handler(struct k_work *work)
{
	int err;

	if (!default_conn || current_state != STATE_CONNECTED) {
		return;
	}

	if (current_role == ROLE_CENTRAL && sci_discovery_done) {
		uint32_t time = k_cycle_get_32();
		latency_send_time = time;  /* Store locally for callback */
		err = bt_latency_request(&latency_client, &time, sizeof(time));
		if (err && err != -EALREADY) {
			LOG_DBG("Latency request failed: %d", err);
		}
	}

	if (current_state == STATE_CONNECTED) {
		k_work_reschedule(&latency_work, K_MSEC(LATENCY_POLL_INTERVAL_MS));
	}
}

/*
 * SCI Min Interval Service (GATT)
 */
static ssize_t read_min_interval(struct bt_conn *conn,
				 const struct bt_gatt_attr *attr,
				 void *buf, uint16_t len, uint16_t offset)
{
	uint16_t value = sys_cpu_to_le16(local_min_interval_us);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

BT_GATT_SERVICE_DEFINE(sci_min_interval_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE),
	BT_GATT_CHARACTERISTIC(BT_UUID_VS_SCI_MIN_INTERVAL_CHAR,
			       BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ,
			       read_min_interval, NULL, NULL));

/*
 * Command Service (for actuator control)
 */
static ssize_t write_cmd(struct bt_conn *conn,
			 const struct bt_gatt_attr *attr,
			 const void *buf, uint16_t len,
			 uint16_t offset, uint8_t flags)
{
	LOG_INF("Command received, len=%u", len);

#if HAS_LATENCY_GPIO
	gpio_pin_set_dt(&latency_gpio, 1);
	k_busy_wait(10);
	gpio_pin_set_dt(&latency_gpio, 0);
#endif

	return len;
}

BT_GATT_SERVICE_DEFINE(cmd_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_VS_CMD_SERVICE),
	BT_GATT_CHARACTERISTIC(BT_UUID_VS_CMD_CHAR,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE,
			       NULL, write_cmd, NULL));

/*
 * Advertising
 */
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE_VAL),
};

static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

#if defined(CONFIG_BT_CTLR_PHY_CODED)
static struct bt_le_ext_adv *ext_adv;
#endif

static int start_advertising(void)
{
	int err;

	if (current_state == STATE_ADVERTISING) {
		LOG_WRN("Already advertising");
		return 0;
	}

	if (current_state == STATE_CONNECTED) {
		LOG_WRN("Cannot advertise while connected");
		return -EBUSY;
	}

	if (current_state == STATE_SCANNING) {
		stop_scanning();
	}

#if defined(CONFIG_BT_CTLR_PHY_CODED)
	if (preferred_phy == BT_GAP_LE_PHY_CODED) {
		/* Use extended advertising API for Coded PHY */
		struct bt_le_adv_param param =
			BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_CONN |
					     BT_LE_ADV_OPT_EXT_ADV |
					     BT_LE_ADV_OPT_CODED,
					     BT_GAP_ADV_FAST_INT_MIN_2,
					     BT_GAP_ADV_FAST_INT_MAX_2,
					     NULL);

		err = bt_le_ext_adv_create(&param, NULL, &ext_adv);
		if (err) {
			LOG_ERR("Failed to create ext adv set: %d", err);
			return err;
		}

		/* Note: Coded PHY extended advertising doesn't support scan response data */
		err = bt_le_ext_adv_set_data(ext_adv, ad, ARRAY_SIZE(ad), NULL, 0);
		if (err) {
			LOG_ERR("Failed to set ext adv data: %d", err);
			bt_le_ext_adv_delete(ext_adv);
			ext_adv = NULL;
			return err;
		}

		err = bt_le_ext_adv_start(ext_adv, BT_LE_EXT_ADV_START_DEFAULT);
		if (err) {
			LOG_ERR("Failed to start ext adv: %d", err);
			bt_le_ext_adv_delete(ext_adv);
			ext_adv = NULL;
			return err;
		}
	} else
#endif
	{
		err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad),
				      sd, ARRAY_SIZE(sd));
		if (err) {
			LOG_ERR("Advertising failed to start: %d", err);
			return err;
		}
	}

	current_state = STATE_ADVERTISING;
	current_role = ROLE_PERIPHERAL;
	led_update();
	LOG_INF("Advertising started (PHY: %s)", phy_to_str(preferred_phy));
	return 0;
}

static int stop_advertising(void)
{
	int err;

	if (current_state != STATE_ADVERTISING) {
		return 0;
	}

#if defined(CONFIG_BT_CTLR_PHY_CODED)
	if (ext_adv) {
		err = bt_le_ext_adv_stop(ext_adv);
		if (err) {
			LOG_ERR("Failed to stop ext adv: %d", err);
		}
		err = bt_le_ext_adv_delete(ext_adv);
		if (err) {
			LOG_ERR("Failed to delete ext adv: %d", err);
		}
		ext_adv = NULL;
	} else
#endif
	{
		err = bt_le_adv_stop();
		if (err) {
			LOG_ERR("Failed to stop advertising: %d", err);
			return err;
		}
	}

	current_state = STATE_IDLE;
	led_update();
	LOG_INF("Advertising stopped");
	return 0;
}

/*
 * Scanning
 */
static void scan_filter_match(struct bt_scan_device_info *device_info,
			      struct bt_scan_filter_match *filter_match,
			      bool connectable)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));
	LOG_INF("Device found: %s (RSSI %d, PHY: %s)",
		addr, device_info->recv_info->rssi,
		phy_to_str(device_info->recv_info->primary_phy));

#if defined(CONFIG_BT_CTLR_PHY_CODED)
	/* For Coded PHY, manually connect with proper connection options */
	if (preferred_phy == BT_GAP_LE_PHY_CODED && connectable) {
		int err;
		struct bt_conn_le_create_param *create_param;
		struct bt_conn *conn;

		/* Stop scanning before connecting */
		err = bt_scan_stop();
		if (err) {
			LOG_ERR("Failed to stop scan: %d", err);
		}

		/* Create connection with Coded PHY options (matching central_hr_coded sample) */
		create_param = BT_CONN_LE_CREATE_PARAM(
			BT_CONN_LE_OPT_CODED | BT_CONN_LE_OPT_NO_1M,
			BT_GAP_SCAN_FAST_INTERVAL,
			BT_GAP_SCAN_FAST_INTERVAL);

		err = bt_conn_le_create(device_info->recv_info->addr, create_param,
					&conn_param, &conn);
		if (err) {
			LOG_ERR("Failed to create Coded PHY connection: %d", err);
			/* Restart scanning on failure - call bt_scan_start directly, not start_scanning */
			err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
			if (err) {
				LOG_ERR("Scanning failed to restart: %d", err);
			}
		} else {
			LOG_INF("Connecting with Coded PHY...");
			/* Release the reference - connected callback will take its own ref */
			bt_conn_unref(conn);
		}
	}
#endif
}

static void scan_filter_no_match(struct bt_scan_device_info *device_info,
				 bool connectable)
{
	/* Silently ignore non-matching devices */
	ARG_UNUSED(device_info);
	ARG_UNUSED(connectable);
}

static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
	LOG_WRN("Connection attempt failed, retrying...");
}

static void scan_connecting(struct bt_scan_device_info *device_info,
			    struct bt_conn *conn)
{
	LOG_INF("Connecting...");
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, scan_filter_no_match, scan_connecting_error, scan_connecting);

static bool scan_initialized;

static void scan_init(void)
{
	uint32_t scan_options = BT_LE_SCAN_OPT_FILTER_DUPLICATE;
	bool coded_phy_mode = false;
	uint8_t scan_type = BT_LE_SCAN_TYPE_PASSIVE;
	uint16_t scan_interval = 0x0010;
	uint16_t scan_window = 0x0010;

#if defined(CONFIG_BT_CTLR_PHY_CODED)
	if (preferred_phy == BT_GAP_LE_PHY_CODED) {
		/* For Coded PHY: scan only on Coded PHY, not 1M (matching central_hr_coded) */
		scan_options = BT_LE_SCAN_OPT_CODED | BT_LE_SCAN_OPT_NO_1M;
		scan_type = BT_LE_SCAN_TYPE_ACTIVE;
		scan_interval = BT_GAP_SCAN_FAST_INTERVAL;
		scan_window = BT_GAP_SCAN_FAST_WINDOW;
		coded_phy_mode = true;
	}
#endif

	struct bt_le_scan_param scan_param = {
		.type = scan_type,
		.options = scan_options,
		.interval = scan_interval,
		.window = scan_window,
	};

	struct bt_scan_init_param scan_init_param = {
		/* Disable auto-connect for Coded PHY - we need manual connection with proper params */
		.connect_if_match = !coded_phy_mode,
		.scan_param = &scan_param,
		.conn_param = &conn_param,
	};

	bt_scan_init(&scan_init_param);

	/* Register callbacks only once */
	if (!scan_initialized) {
		bt_scan_cb_register(&scan_cb);
		scan_initialized = true;
	}

	/* Always re-add filter after bt_scan_init (it clears internal state) */
	bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE);
	bt_scan_filter_enable(BT_SCAN_UUID_FILTER, false);
}

static int start_scanning(void)
{
	int err;
	uint8_t scan_type = BT_SCAN_TYPE_SCAN_PASSIVE;

	if (current_state == STATE_SCANNING) {
		LOG_WRN("Already scanning");
		return 0;
	}

	if (current_state == STATE_CONNECTED) {
		LOG_WRN("Cannot scan while connected");
		return -EBUSY;
	}

	if (current_state == STATE_ADVERTISING) {
		stop_advertising();
	}

	/* Reinitialize scan with current PHY settings */
	scan_init();

#if defined(CONFIG_BT_CTLR_PHY_CODED)
	/* Coded PHY requires active scanning */
	if (preferred_phy == BT_GAP_LE_PHY_CODED) {
		scan_type = BT_SCAN_TYPE_SCAN_ACTIVE;
	}
#endif

	err = bt_scan_start(scan_type);
	if (err) {
		LOG_ERR("Scanning failed to start: %d", err);
		return err;
	}

	current_state = STATE_SCANNING;
	current_role = ROLE_CENTRAL;
	led_update();
	LOG_INF("Scanning started (PHY: %s)", phy_to_str(preferred_phy));
	return 0;
}

static int stop_scanning(void)
{
	int err;

	if (current_state != STATE_SCANNING) {
		return 0;
	}

	err = bt_scan_stop();
	if (err) {
		LOG_ERR("Failed to stop scanning: %d", err);
		return err;
	}

	current_state = STATE_IDLE;
	led_update();
	LOG_INF("Scanning stopped");
	return 0;
}

/*
 * GATT Discovery
 */
static uint8_t read_min_interval_cb(struct bt_conn *conn, uint8_t err,
				    struct bt_gatt_read_params *params,
				    const void *data, uint16_t length)
{
	if (!err && data && length == sizeof(uint16_t)) {
		remote_min_interval_us = sys_get_le16(data);
	}
	k_sem_give(&min_interval_read_sem);
	return BT_GATT_ITER_STOP;
}

static int read_remote_min_interval(void)
{
	static struct bt_gatt_read_params read_params;

	if (remote_min_interval_handle == 0) {
		return -EINVAL;
	}

	read_params.func = read_min_interval_cb;
	read_params.handle_count = 1;
	read_params.single.handle = remote_min_interval_handle;
	read_params.single.offset = 0;

	return bt_gatt_read(default_conn, &read_params);
}

static void sci_discovery_complete(struct bt_gatt_dm *dm, void *context)
{
	const struct bt_gatt_dm_attr *gatt_chrc;
	const struct bt_gatt_dm_attr *gatt_value;

	LOG_INF("SCI service discovery completed");

	gatt_chrc = bt_gatt_dm_char_by_uuid(dm, BT_UUID_VS_SCI_MIN_INTERVAL_CHAR);
	if (gatt_chrc) {
		gatt_value = bt_gatt_dm_attr_next(dm, gatt_chrc);
		if (gatt_value) {
			remote_min_interval_handle = gatt_value->handle;
		}
	}

	bt_gatt_dm_data_release(dm);
	sci_discovery_done = true;
	k_sem_give(&discovery_complete_sem);
}

static void sci_discovery_not_found(struct bt_conn *conn, void *context)
{
	LOG_WRN("SCI service not found");
	sci_discovery_done = true;
	k_sem_give(&discovery_complete_sem);
}

static void sci_discovery_error(struct bt_conn *conn, int err, void *context)
{
	LOG_ERR("SCI discovery error: %d", err);
	sci_discovery_done = true;
	k_sem_give(&discovery_complete_sem);
}

static struct bt_gatt_dm_cb sci_discovery_cb = {
	.completed = sci_discovery_complete,
	.service_not_found = sci_discovery_not_found,
	.error_found = sci_discovery_error,
};

static void latency_discovery_complete(struct bt_gatt_dm *dm, void *context)
{
	struct bt_latency_client *client = context;

	LOG_INF("Latency service discovery completed");
	bt_gatt_dm_data_print(dm);
	bt_latency_handles_assign(dm, client);
	bt_gatt_dm_data_release(dm);

	bt_gatt_dm_start(default_conn, BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE,
			 &sci_discovery_cb, NULL);
}

static void latency_discovery_not_found(struct bt_conn *conn, void *context)
{
	LOG_WRN("Latency service not found");
	bt_gatt_dm_start(default_conn, BT_UUID_VS_SCI_MIN_INTERVAL_SERVICE,
			 &sci_discovery_cb, NULL);
}

static void latency_discovery_error(struct bt_conn *conn, int err, void *context)
{
	LOG_ERR("Latency discovery error: %d", err);
	sci_discovery_done = true;
	k_sem_give(&discovery_complete_sem);
}

static struct bt_gatt_dm_cb latency_discovery_cb = {
	.completed = latency_discovery_complete,
	.service_not_found = latency_discovery_not_found,
	.error_found = latency_discovery_error,
};

/*
 * PHY and Connection Parameter Updates
 */
static int update_phy(uint8_t phy)
{
	struct bt_conn_le_phy_param phy_param = {
		.options = BT_CONN_LE_PHY_OPT_NONE,
		.pref_rx_phy = phy,
		.pref_tx_phy = phy,
	};

	if (!default_conn) {
		return -ENOTCONN;
	}

	return bt_conn_le_phy_update(default_conn, &phy_param);
}

static int set_conn_rate_defaults(uint32_t interval_min_us, uint32_t interval_max_us)
{
	const struct bt_conn_le_conn_rate_param params = {
		.interval_min_125us = interval_min_us / 125,
		.interval_max_125us = interval_max_us / 125,
		.subrate_min = 1,
		.subrate_max = 1,
		.max_latency = 5,
		.continuation_number = 0,
		.supervision_timeout_10ms = 400,
		.min_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MIN_125US,
		.max_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MAX_125US,
	};

	return bt_conn_le_conn_rate_set_defaults(&params);
}

static int request_conn_rate(uint32_t interval_min_us, uint32_t interval_max_us)
{
	const struct bt_conn_le_conn_rate_param params = {
		.interval_min_125us = interval_min_us / 125,
		.interval_max_125us = interval_max_us / 125,
		.subrate_min = 1,
		.subrate_max = 1,
		.max_latency = 0,
		.continuation_number = 0,
		.supervision_timeout_10ms = 400,
		.min_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MIN_125US,
		.max_ce_len_125us = BT_HCI_LE_SCI_CE_LEN_MAX_125US,
	};

	if (!default_conn) {
		return -ENOTCONN;
	}

	return bt_conn_le_conn_rate_request(default_conn, &params);
}

static int select_lowest_frame_space(void)
{
	const struct bt_conn_le_frame_space_update_param params = {
		.phys = BT_HCI_LE_FRAME_SPACE_UPDATE_PHY_2M_MASK,
		.spacing_types = BT_CONN_LE_FRAME_SPACE_TYPES_MASK_ACL_IFS,
		.frame_space_min = 0,
		.frame_space_max = 150,
	};

	if (!default_conn) {
		return -ENOTCONN;
	}

	return bt_conn_le_frame_space_update(default_conn, &params);
}

/*
 * Connection setup thread
 */
static void connection_setup_thread(void)
{
	int err;

	/* Wait for discovery to complete */
	k_sem_take(&discovery_complete_sem, K_FOREVER);

	if (!default_conn || current_state != STATE_CONNECTED) {
		return;
	}

	LOG_INF("Setting up low-latency connection...");

	/* Update to the user-selected PHY (not forced to 2M) */
	if (preferred_phy != BT_GAP_LE_PHY_1M) {
		LOG_INF("Updating PHY to %s...", phy_to_str(preferred_phy));
		err = update_phy(preferred_phy);
		if (err == 0) {
			k_sem_take(&phy_updated_sem, K_SECONDS(5));
		}
	}

	/* Request frame space update for shorter intervals (only for 2M PHY) */
	if (preferred_phy == BT_GAP_LE_PHY_2M) {
		LOG_INF("Requesting frame space update...");
		err = select_lowest_frame_space();
		if (err == 0) {
			k_sem_take(&frame_space_updated_sem, K_SECONDS(5));
		}
	}

	/* Read remote minimum interval if available */
	if (remote_min_interval_handle != 0) {
		err = read_remote_min_interval();
		if (err == 0) {
			k_sem_take(&min_interval_read_sem, K_SECONDS(2));
			LOG_INF("Remote min interval: %u us", remote_min_interval_us);
		}
	}

	/* Calculate common minimum interval */
	uint32_t common_min = MAX(local_min_interval_us, remote_min_interval_us);
	common_min = MAX(common_min, target_interval_min_us);

	/* Only central should request connection rate update to avoid conflicts */
	if (current_role == ROLE_CENTRAL) {
		LOG_INF("Requesting connection interval: %u us", common_min);
		err = request_conn_rate(common_min, target_interval_max_us);
		if (err) {
			LOG_WRN("Connection rate request failed: %d", err);
		}

		/* Start latency measurements */
		k_work_reschedule(&latency_work, K_MSEC(LATENCY_POLL_INTERVAL_MS));
	}
}

K_THREAD_DEFINE(conn_setup_tid, 2048, connection_setup_thread, NULL, NULL, NULL, 7, 0, 0);

/*
 * Connection Callbacks
 */
static void connected(struct bt_conn *conn, uint8_t err)
{
	struct bt_conn_info info;

	if (err) {
		LOG_ERR("Connection failed: 0x%02x", err);
		if (current_role == ROLE_CENTRAL) {
			k_work_submit(&reconnect_work);
		} else if (current_role == ROLE_PERIPHERAL) {
			start_advertising();
		}
		return;
	}

	default_conn = bt_conn_ref(conn);

	bt_conn_get_info(default_conn, &info);

	if (info.role == BT_CONN_ROLE_CENTRAL) {
		bt_scan_stop();
	} else {
#if defined(CONFIG_BT_CTLR_PHY_CODED)
		if (ext_adv) {
			bt_le_ext_adv_stop(ext_adv);
			bt_le_ext_adv_delete(ext_adv);
			ext_adv = NULL;
		} else
#endif
		{
			bt_le_adv_stop();
		}
	}

	current_state = STATE_CONNECTED;
	sci_discovery_done = false;
	remote_min_interval_handle = 0;
	remote_min_interval_us = 0;

	led_update();

	LOG_INF("Connected as %s (interval: %u us)",
		info.role == BT_CONN_ROLE_CENTRAL ? "central" : "peripheral",
		info.le.interval_us);

	/* Apply TX power to connection */
	apply_tx_power_to_conn();

	/* Start RSSI polling */
	k_work_reschedule(&rssi_work, K_MSEC(RSSI_POLL_INTERVAL_MS));

	/* Start service discovery */
	bt_gatt_dm_start(default_conn, BT_UUID_LATENCY, &latency_discovery_cb, &latency_client);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	LOG_INF("Disconnected: 0x%02x", reason);

	k_work_cancel_delayable(&rssi_work);
	k_work_cancel_delayable(&latency_work);

	if (default_conn) {
		bt_conn_unref(default_conn);
		default_conn = NULL;
	}

	current_state = STATE_IDLE;
	sci_discovery_done = false;
	led_update();

	/* Auto-reconnect based on role */
	if (current_role != ROLE_NONE) {
		k_work_submit(&reconnect_work);
	}
}

static void le_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *param)
{
	LOG_INF("PHY updated: TX %s, RX %s", phy_to_str(param->tx_phy), phy_to_str(param->rx_phy));
	k_sem_give(&phy_updated_sem);
}

static bool le_param_req(struct bt_conn *conn, struct bt_le_conn_param *param)
{
	return true;
}

static void conn_rate_changed(struct bt_conn *conn, uint8_t status,
			      const struct bt_conn_le_conn_rate_changed *params)
{
	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_INF("Connection interval: %u us (subrate: %d)",
			params->interval_us, params->subrate_factor);
	} else {
		LOG_WRN("Connection rate change failed: 0x%02x", status);
	}
}

static void frame_space_updated(struct bt_conn *conn,
				const struct bt_conn_le_frame_space_updated *params)
{
	if (params->status == BT_HCI_ERR_SUCCESS) {
		LOG_INF("Frame space: %u us", params->frame_space);
	}
	k_sem_give(&frame_space_updated_sem);
}

static void security_changed(struct bt_conn *conn, bt_security_t level,
			     enum bt_security_err err)
{
	if (err) {
		LOG_WRN("Security failed: %d", err);
	} else {
		LOG_INF("Security level: %d", level);
	}
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.le_phy_updated = le_phy_updated,
	.le_param_req = le_param_req,
	.conn_rate_changed = conn_rate_changed,
	.frame_space_updated = frame_space_updated,
	.security_changed = security_changed,
};

/*
 * Reconnect work handler
 */
static void reconnect_work_handler(struct k_work *work)
{
	if (current_state == STATE_CONNECTED) {
		return;
	}

	LOG_INF("Reconnecting as %s...", role_to_str(current_role));

	if (current_role == ROLE_PERIPHERAL) {
		start_advertising();
	} else if (current_role == ROLE_CENTRAL) {
		start_scanning();
	}
}

/*
 * Latency response callback
 */
static void latency_response_handler(const void *buf, uint16_t len)
{
	if (len == sizeof(uint32_t) && latency_send_time != 0) {
		/* Use locally stored send time instead of echoed data */
		uint32_t cycles_spent = k_cycle_get_32() - latency_send_time;
		/* Convert to one-way latency: cycles->ns->us, divide by 2 for one-way */
		last_latency_us = (uint32_t)k_cyc_to_ns_floor64(cycles_spent) / 2000;
		LOG_INF("Latency: %u us", last_latency_us);
		latency_send_time = 0;  /* Reset for next measurement */
	}
}

static const struct bt_latency_client_cb latency_client_cb = {
	.latency_response = latency_response_handler,
};

/*
 * Shell Commands
 */
static int cmd_demo_start(const struct shell *sh, size_t argc, char **argv)
{
	if (!bt_initialized) {
		shell_error(sh, "Bluetooth not initialized");
		return -ENODEV;
	}

	if (argc < 2) {
		shell_error(sh, "Usage: demo start <central|peripheral>");
		return -EINVAL;
	}

	if (strcmp(argv[1], "peripheral") == 0 || strcmp(argv[1], "p") == 0) {
		return start_advertising();
	} else if (strcmp(argv[1], "central") == 0 || strcmp(argv[1], "c") == 0) {
		return start_scanning();
	} else {
		shell_error(sh, "Invalid role: %s (use 'central' or 'peripheral')", argv[1]);
		return -EINVAL;
	}
}

static int cmd_demo_stop(const struct shell *sh, size_t argc, char **argv)
{
	if (current_state == STATE_CONNECTED && default_conn) {
		bt_conn_disconnect(default_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}

	stop_advertising();
	stop_scanning();
	current_role = ROLE_NONE;

	shell_print(sh, "Stopped");
	return 0;
}

static int cmd_demo_phy(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_print(sh, "Current PHY preference: %s", phy_to_str(preferred_phy));
		return 0;
	}

	if (strcmp(argv[1], "1m") == 0 || strcmp(argv[1], "1M") == 0) {
		preferred_phy = BT_GAP_LE_PHY_1M;
	} else if (strcmp(argv[1], "2m") == 0 || strcmp(argv[1], "2M") == 0) {
		preferred_phy = BT_GAP_LE_PHY_2M;
	} else if (strcmp(argv[1], "coded") == 0 || strcmp(argv[1], "Coded") == 0) {
#if defined(CONFIG_BT_CTLR_PHY_CODED)
		preferred_phy = BT_GAP_LE_PHY_CODED;
#else
		shell_error(sh, "Coded PHY not enabled in build");
		return -ENOTSUP;
#endif
	} else {
		shell_error(sh, "Invalid PHY: %s (use '1m', '2m', or 'coded')", argv[1]);
		return -EINVAL;
	}

	shell_print(sh, "PHY preference set to: %s", phy_to_str(preferred_phy));

	/* Update PHY if connected */
	if (current_state == STATE_CONNECTED) {
		int err = update_phy(preferred_phy);
		if (err) {
			shell_warn(sh, "PHY update request failed: %d", err);
		}
	}

	return 0;
}

static int cmd_demo_interval(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_print(sh, "Target interval: %u - %u us",
			    target_interval_min_us, target_interval_max_us);
		shell_print(sh, "Local min supported: %u us", local_min_interval_us);
		return 0;
	}

	uint32_t min_us = strtoul(argv[1], NULL, 10);
	uint32_t max_us = (argc > 2) ? strtoul(argv[2], NULL, 10) : INTERVAL_INITIAL_US;

	if (min_us < 375 || min_us > 4000000) {
		shell_error(sh, "Invalid interval: %u (must be 375-4000000 us)", min_us);
		return -EINVAL;
	}

	/* Round to 125us boundary */
	min_us = (min_us / 125) * 125;
	max_us = (max_us / 125) * 125;

	if (min_us < local_min_interval_us) {
		shell_warn(sh, "Requested %u us, but local minimum is %u us",
			   min_us, local_min_interval_us);
		min_us = local_min_interval_us;
	}

	target_interval_min_us = min_us;
	target_interval_max_us = max_us;

	shell_print(sh, "Target interval set: %u - %u us", min_us, max_us);

	/* Request update if connected */
	if (current_state == STATE_CONNECTED) {
		int err = request_conn_rate(min_us, max_us);
		if (err) {
			shell_warn(sh, "Connection rate request failed: %d", err);
		}
	}

	return 0;
}

/* TX power setting */
static int8_t desired_tx_power;
static int8_t actual_tx_power;

static int set_tx_power(uint8_t handle_type, uint16_t handle, int8_t tx_power)
{
	struct bt_hci_cp_vs_write_tx_power_level *cp;
	struct bt_hci_rp_vs_write_tx_power_level *rp;
	struct net_buf *buf, *rsp = NULL;
	int err;

	buf = bt_hci_cmd_alloc(K_MSEC(100));
	if (!buf) {
		return -ENOMEM;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	cp->handle = sys_cpu_to_le16(handle);
	cp->handle_type = handle_type;
	cp->tx_power_level = tx_power;

	err = bt_hci_cmd_send_sync(BT_HCI_OP_VS_WRITE_TX_POWER_LEVEL, buf, &rsp);
	if (err) {
		return err;
	}

	rp = (void *)rsp->data;
	actual_tx_power = rp->selected_tx_power;
	net_buf_unref(rsp);

	return 0;
}

/* Apply TX power to active connection */
static void apply_tx_power_to_conn(void)
{
	uint16_t conn_handle;
	int err;

	if (!default_conn) {
		return;
	}

	err = bt_hci_get_conn_handle(default_conn, &conn_handle);
	if (err == 0) {
		err = set_tx_power(BT_HCI_VS_LL_HANDLE_TYPE_CONN, conn_handle, desired_tx_power);
		if (err) {
			LOG_WRN("Failed to set connection TX power: %d", err);
		} else {
			LOG_INF("Connection TX power: %d dBm", actual_tx_power);
		}
	}
}

static int cmd_demo_txpower(const struct shell *sh, size_t argc, char **argv)
{
	int8_t tx_power;

	if (argc < 2) {
		shell_print(sh, "Desired TX power: %d dBm", desired_tx_power);
		if (current_state == STATE_CONNECTED) {
			shell_print(sh, "Actual TX power: %d dBm", actual_tx_power);
		}
		shell_print(sh, "nRF54L15 range: -8 to +7 dBm");
		shell_print(sh, "Note: TX power is applied when advertising starts or connecting");
		return 0;
	}

	tx_power = (int8_t)strtol(argv[1], NULL, 10);

	if (tx_power < -8 || tx_power > 7) {
		shell_error(sh, "TX power must be between -8 and +7 dBm");
		return -EINVAL;
	}

	desired_tx_power = tx_power;
	shell_print(sh, "TX power set to: %d dBm", desired_tx_power);

	/* Apply immediately if connected */
	if (current_state == STATE_CONNECTED && default_conn) {
		apply_tx_power_to_conn();
		shell_print(sh, "Applied to connection: %d dBm", actual_tx_power);
	} else {
		shell_print(sh, "Will be applied when advertising/connecting");
	}

	return 0;
}

static int cmd_demo_status(const struct shell *sh, size_t argc, char **argv)
{
	struct bt_conn_info info;

	shell_print(sh, "=== HMI-Actuator Demo Status ===");
	shell_print(sh, "State: %s", state_to_str(current_state));
	shell_print(sh, "Role: %s", role_to_str(current_role));
	shell_print(sh, "Preferred PHY: %s", phy_to_str(preferred_phy));
	shell_print(sh, "TX Power: %d dBm (desired: %d)", actual_tx_power, desired_tx_power);
	shell_print(sh, "Target interval: %u - %u us", target_interval_min_us, target_interval_max_us);
	shell_print(sh, "Local min interval: %u us", local_min_interval_us);

	if (default_conn && bt_conn_get_info(default_conn, &info) == 0) {
		shell_print(sh, "--- Connection Info ---");
		shell_print(sh, "Interval: %u us", info.le.interval_us);
		shell_print(sh, "Latency: %u", info.le.latency);
		shell_print(sh, "TX PHY: %s", phy_to_str(info.le.phy->tx_phy));
		shell_print(sh, "RX PHY: %s", phy_to_str(info.le.phy->rx_phy));

		if (last_latency_us > 0) {
			shell_print(sh, "Last measured latency: %u us", last_latency_us);
		}
	}

	return 0;
}

static int cmd_demo_disconnect(const struct shell *sh, size_t argc, char **argv)
{
	if (!default_conn) {
		shell_error(sh, "Not connected");
		return -ENOTCONN;
	}

	bt_conn_disconnect(default_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	shell_print(sh, "Disconnecting...");
	return 0;
}

/* Shell command registration */
SHELL_STATIC_SUBCMD_SET_CREATE(demo_cmds,
	SHELL_CMD_ARG(start, NULL, "Start as <central|peripheral>", cmd_demo_start, 2, 0),
	SHELL_CMD_ARG(stop, NULL, "Stop and disconnect", cmd_demo_stop, 1, 0),
	SHELL_CMD_ARG(phy, NULL, "Set/get PHY <1m|2m|coded>", cmd_demo_phy, 1, 1),
	SHELL_CMD_ARG(interval, NULL, "Set/get interval <min_us> [max_us]", cmd_demo_interval, 1, 2),
	SHELL_CMD_ARG(txpower, NULL, "Set/get TX power <-8 to +7 dBm>", cmd_demo_txpower, 1, 1),
	SHELL_CMD_ARG(status, NULL, "Show status", cmd_demo_status, 1, 0),
	SHELL_CMD_ARG(disconnect, NULL, "Disconnect", cmd_demo_disconnect, 1, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(demo, &demo_cmds, "HMI-Actuator Demo commands", NULL);

/*
 * Main
 */
int main(void)
{
	int err;

	LOG_INF("HMI-Actuator Demo v2.0");
	LOG_INF("Use 'demo start <central|peripheral>' to begin");

	/* Initialize LEDs */
	err = dk_leds_init();
	if (err) {
		LOG_ERR("LED init failed: %d", err);
	}

#if HAS_LATENCY_GPIO
	if (gpio_is_ready_dt(&latency_gpio)) {
		gpio_pin_configure_dt(&latency_gpio, GPIO_OUTPUT_INACTIVE);
		LOG_INF("Latency GPIO ready (P1.00)");
	}
#endif

	/* Initialize work items */
	k_work_init_delayable(&led_work, led_work_handler);
	k_work_init_delayable(&rssi_work, rssi_work_handler);
	k_work_init_delayable(&latency_work, latency_work_handler);
	k_work_init(&reconnect_work, reconnect_work_handler);

	/* Initialize Bluetooth */
	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("Bluetooth init failed: %d", err);
		return 0;
	}

	bt_initialized = true;
	LOG_INF("Bluetooth initialized");

	/* Read local minimum connection interval */
	err = bt_conn_le_read_min_conn_interval(&local_min_interval_us);
	if (err) {
		LOG_WRN("Failed to read min interval: %d", err);
		local_min_interval_us = INTERVAL_MIN_US;
	}
	LOG_INF("Local min connection interval: %u us", local_min_interval_us);

	/* Set SCI defaults */
	set_conn_rate_defaults(local_min_interval_us, INTERVAL_INITIAL_US);

	/* Initialize latency service */
	bt_latency_init(&latency, NULL);
	bt_latency_client_init(&latency_client, &latency_client_cb);

	/* Initialize scanning */
	scan_init();

	LOG_INF("Ready. Type 'demo start peripheral' or 'demo start central'");

	return 0;
}

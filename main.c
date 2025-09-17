#include <zephyr/types.h>
#include <stddef.h>
#include <zephyr/sys/printk.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/usb/class/hid.h>
#include <zephyr/drivers/gpio.h>



#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <stdio.h>
#include <zephyr/sys/util.h>


// Create device tree node for User button on board
#define BTN1_NODE DT_ALIAS(sw0)


//sensor code, done through interrupts
static struct sensor_value gyro_x, gyro_y, gyro_z;
static struct sensor_value accel_x, accel_y, accel_z;

const float MOTION_THRESHOLD = 0.1; // Minimal acceleration to trigger 
const float CLICK_THRESHOLD = 0.25;
const float SCALE_X = 30.0;
const float SCALE_Y = 100.0; 

static void lsm6dsl_trigger_handler(const struct device *dev,
				    const struct sensor_trigger *trig)
{
	// static struct sensor_value accel_x, accel_y, accel_z;	
	sensor_sample_fetch_chan(dev, SENSOR_CHAN_ACCEL_XYZ);
	sensor_channel_get(dev, SENSOR_CHAN_ACCEL_X, &accel_x);
	sensor_channel_get(dev, SENSOR_CHAN_ACCEL_Y, &accel_y);
	sensor_channel_get(dev, SENSOR_CHAN_ACCEL_Z, &accel_z);

	// static struct sensor_value gyro_x, gyro_y, gyro_z;
	sensor_sample_fetch_chan(dev, SENSOR_CHAN_GYRO_XYZ);
	sensor_channel_get(dev, SENSOR_CHAN_GYRO_X, &gyro_x);
	sensor_channel_get(dev, SENSOR_CHAN_GYRO_Y, &gyro_y);
	sensor_channel_get(dev, SENSOR_CHAN_GYRO_Z, &gyro_z);
}

// Required services: HID, BAS (battery service), and DIS (device information service)
// UUID for HID is 0x1812
// UUID for BAS is 0x180F
// UUID DIS is 0x180A
//source: https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Assigned_Numbers/out/en/Assigned_Numbers.pdf
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL,
		BT_UUID_16_ENCODE(0x1812),
		BT_UUID_16_ENCODE(0x180F),
		BT_UUID_16_ENCODE(0x180A)
		)
};

static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME)-1)
};

static void connected(struct bt_conn *conn, uint8_t err) {
	if (err) {
		printk("Connection failed\n");
        return;
	}
	else {
		printk("Connected\n");
        bt_conn_set_security(conn, BT_SECURITY_L2);
	}
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
	printk("Disconnected (reason 0x%02x)\n", reason);
}



static struct bt_conn_cb conn_callbacks = {
	.connected = connected,
	.disconnected = disconnected,
};


static void auth_cancel(struct bt_conn *conn) {
	printk("Pairing cancelled\n");
}

static void pairing_confirm(struct bt_conn *conn) {
	bt_conn_auth_passkey_confirm(conn);
}

static struct bt_conn_auth_cb auth_cb = {
	.passkey_display = NULL,
	.passkey_entry = NULL,
	.cancel = auth_cancel,
	.pairing_confirm = pairing_confirm,
};

//////////////////////////

struct hid_info {
	uint16_t hid_version;
	uint8_t country_code;
	uint8_t flags;
} __packed;

static struct hid_info dev_info = {
	.hid_version = USB_HID_VERSION,
	.country_code = 0x00,
	.flags = 0x02
};

struct hids_report {
	uint8_t id; /* report id */
	uint8_t type; /* report type */
} __packed;

static struct hids_report input = {
	.id = 0x01,
	.type = 0x01,
};

//////////////////////////////////

/* 
GATT characteristics
Mandatory GATT characteristics for HID: 
	- Report Map
	- HID Information
	- HID Control Point
Mandatory GATT characteristics for mouse:
	TODO: need this???
	- Boot Mouse Input Report

Optional characteristics: 
	- Protocal Mode. Implement this if we want our mouse to have different modes.
	
Will also need one input descriptor
 */

// Standard mouse report map
static uint8_t report_map[] = {
    0x05, 0x01, /* Usage Page (Generic Desktop Ctrls) */
	0x09, 0x02, /* Usage (Mouse) */
	0xA1, 0x01, /* Collection (Application) */
	0x85, 0x01, /*	 Report Id (1) */
	0x09, 0x01, /*   Usage (Pointer) */
	0xA1, 0x00, /*   Collection (Physical) */
	0x05, 0x09, /*     Usage Page (Button) */
	0x19, 0x01, /*     Usage Minimum (0x01) */
	0x29, 0x03, /*     Usage Maximum (0x03) */
	0x15, 0x00, /*     Logical Minimum (0) */
	0x25, 0x01, /*     Logical Maximum (1) */
	0x95, 0x03, /*     Report Count (3) */
	0x75, 0x01, /*     Report Size (1) */
	0x81, 0x02, /*     Input (Data,Var,Abs,No Wrap,Linear,...) */
	0x95, 0x01, /*     Report Count (1) */
	0x75, 0x05, /*     Report Size (5) */
	0x81, 0x03, /*     Input (Const,Var,Abs,No Wrap,Linear,...) */
	0x05, 0x01, /*     Usage Page (Generic Desktop Ctrls) */
	0x09, 0x30, /*     Usage (X) */
	0x09, 0x31, /*     Usage (Y) */
	0x15, 0x81, /*     Logical Minimum (129) */
	0x25, 0x7F, /*     Logical Maximum (127) */
	0x75, 0x08, /*     Report Size (8) */
	0x95, 0x02, /*     Report Count (2) */
	0x81, 0x06, /*     Input (Data,Var,Rel,No Wrap,Linear,...) */
	0xC0,       /*   End Collection */
	0xC0,       /* End Collection */
};

static bool ccc_input;

static ssize_t read_report_map(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset) {
	return bt_gatt_attr_read(conn, attr, buf, len, offset, report_map, sizeof(report_map));
}

static ssize_t read_info(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset) {
	const char *value = attr->user_data;
	return bt_gatt_attr_read(conn, attr, buf, len, offset, value, sizeof(struct hid_info));
}

static ssize_t write_ctrl_point(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf, uint16_t len, uint16_t offset, uint8_t flags) {
	return len;
}

static ssize_t read_input_report(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset) {
	return bt_gatt_attr_read(conn, attr, buf, len, offset, NULL, 0);
}

static void input_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value) {
	ccc_input = (value == BT_GATT_CCC_NOTIFY);
	if (value == BT_GATT_CCC_NOTIFY) {
		printk("Subscribed to notifications\n");
	}
	else {
		printk("Not subscribed to notifications\n");
	}
}

static ssize_t read_report(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset) {
	const char *value = attr->user_data;
	return bt_gatt_attr_read(conn, attr, buf, len, offset, value, sizeof(struct hids_report));
}

uint8_t ctrl_pnt;

	BT_GATT_SERVICE_DEFINE(ble_mouse_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_HIDS),

	// HID Information
	BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_INFO, BT_GATT_CHRC_READ, BT_GATT_PERM_READ, read_info, NULL, &dev_info),

	// HID Control Point
	BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_CTRL_POINT, BT_GATT_CHRC_WRITE_WITHOUT_RESP, BT_GATT_PERM_WRITE, NULL, write_ctrl_point, &ctrl_pnt),

	// Report map
	BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT_MAP, BT_GATT_CHRC_READ, BT_GATT_PERM_READ, read_report_map, NULL, NULL),

	// Mouse Input Descriptor
	BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_READ_AUTHEN, read_input_report, NULL, NULL),
	BT_GATT_CCC(input_ccc_changed, BT_GATT_PERM_READ_AUTHEN | BT_GATT_PERM_WRITE_AUTHEN),
	BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ, read_report, NULL, &input),
);

bool BTN_PRESSED = false;
 
 
void btn1_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
	BTN_PRESSED = true;
}

static struct gpio_callback btn1_cb;

int main(void) {

	//sensor setup
	struct sensor_value odr_attr;
	const struct device *const lsm6dsl_dev = DEVICE_DT_GET_ONE(st_lsm6dsl);

	if (!device_is_ready(lsm6dsl_dev)) {
		printk("sensor: device not ready.\n");
		return 0;
	}

	/* set accel/gyro sampling frequency to 104 Hz */
	odr_attr.val1 = 104; //integral part
	odr_attr.val2 = 0;  //fractional part

	if (sensor_attr_set(lsm6dsl_dev, SENSOR_CHAN_ACCEL_XYZ,
			    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr_attr) < 0) {
		printk("Cannot set sampling frequency for accelerometer.\n");
		return 0;
	}

	if (sensor_attr_set(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ,
			    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr_attr) < 0) {
		printk("Cannot set sampling frequency for gyro.\n");
		return 0;
	}

#ifdef CONFIG_LSM6DSL_TRIGGER
	struct sensor_trigger trig;

	trig.type = SENSOR_TRIG_DATA_READY;
	trig.chan = SENSOR_CHAN_ACCEL_XYZ;

	if (sensor_trigger_set(lsm6dsl_dev, &trig, lsm6dsl_trigger_handler) != 0) {
		printk("Could not set sensor type and channel\n");
		return 0;
	}
#endif

	if (sensor_sample_fetch(lsm6dsl_dev) < 0) {
		printk("Sensor sample update error\n");
		return 0;
	}

	//ble setup

    int err = bt_enable(NULL);
    
    if (err) {
        printk("BLE failed to init\n");
    }
	
	bt_conn_cb_register(&conn_callbacks);
    
	settings_load();
	
    err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        printk("Advertising failed\n");
		return 0;
    }
    printk("Advertising started for BLE mouse\n");
    
    bt_conn_auth_cb_register(&auth_cb);
	bt_passkey_set(385385);
    
	
	////////////////////////////////////////////////////
	// Interrupt prototype for handling button press
	
	// Configure User button
	static const struct gpio_dt_spec btn1 = GPIO_DT_SPEC_GET_OR(BTN1_NODE, gpios, {0});
	gpio_pin_configure_dt(&btn1, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&btn1, GPIO_INT_EDGE_RISING);
	gpio_init_callback(&btn1_cb, btn1_isr, BIT(btn1.pin));
	gpio_add_callback(btn1.port, &btn1_cb);
	
	////////////////////////////////////////////////////

	float smoothed_accel_x = 0.0;
	float smoothed_accel_y = 0.0;
	const float SMOOTHING_FACTOR = 0.2; // Adjust 0.1~0.3 for more/less smoothing

	

	while (true) {
        int8_t report[3] = {0, 0, 0}; // [buttons, dx, dy]

		float raw_accel_x = sensor_value_to_float(&accel_x);
		float raw_accel_y = sensor_value_to_float(&accel_y);

		float ax = (SMOOTHING_FACTOR * raw_accel_x);
		float ay = (SMOOTHING_FACTOR * raw_accel_y);

        // If the physical button is pressed, send a click (left or right based on gesture)
        if (BTN_PRESSED) {
			report[1] = 0;
			report[2] = 0;

            if (ay > CLICK_THRESHOLD) {
				report[0] |= BIT(1); // Left click
				BTN_PRESSED = false;
			} else if (ay < -CLICK_THRESHOLD) {
				report[0] |= BIT(0); // Right click
				BTN_PRESSED = false;
			}

        } else {
            // X movement (horizontal)
            if (ax > MOTION_THRESHOLD || ax < -MOTION_THRESHOLD) {
                report[1] = (int8_t)(ax * SCALE_X);
            }
            // Y movement (vertical)
            if (ay > MOTION_THRESHOLD || ay < -MOTION_THRESHOLD) {
                report[2] = (int8_t)(-ay * SCALE_Y);
            }
        }

        // Send HID report over BLE
        bt_gatt_notify(NULL, &ble_mouse_svc.attrs[7], report, sizeof(report));
		k_sleep(K_MSEC(4));
    }
    return 0;
}

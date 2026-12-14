/* SPDX-License-Identifier: Apache-2.0 */
#include <stddef.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

/* 1000 ms (1600 * 0.625 ms) non-connectable advertising interval */
#define ADV_INT_1S_UNITS 0x0640U

static const struct gpio_dt_spec green_led =
	GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_NO_BREDR),
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
		sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void blink_once(uint32_t ms)
{
	if (!gpio_is_ready_dt(&green_led)) {
		return;
	}
	gpio_pin_configure_dt(&green_led, GPIO_OUTPUT_INACTIVE);
	gpio_pin_set_dt(&green_led, 1);
	k_msleep(ms);
	gpio_pin_set_dt(&green_led, 0);
}

int main(void)
{
	int err;

	err = bt_enable(NULL);
	if (err) {
		return err;
	}

	const struct bt_le_adv_param adv_param =
		BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_USE_IDENTITY,
				     ADV_INT_1S_UNITS,
				     ADV_INT_1S_UNITS,
				     NULL);

	err = bt_le_adv_start(&adv_param, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		return err;
	}

	/* Brief visual confirmation, then LED off for minimum power */
	blink_once(150);

	/* Returning from main lets Zephyr enter Stop 2 during idle */
	return 0;
}

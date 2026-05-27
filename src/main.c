#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <dk_buttons_and_leds.h>

#include "vl53l0x_sensor.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define OBSTACLE_THRESHOLD_MM 300

static void range_callback(uint16_t range_mm)
{
	if (range_mm < OBSTACLE_THRESHOLD_MM) {
		dk_set_led_on(DK_LED1);
		LOG_INF("Obstacle at %u mm — LED ON", range_mm);
	} else {
		dk_set_led_off(DK_LED1);
	}
}

int main(void)
{
	int err;

	LOG_INF("VL53L0X obstacle test starting");

	err = dk_leds_init();
	if (err) {
		LOG_ERR("LEDs init failed (err %d)", err);
		return 0;
	}

	vl53l0x_set_result_callback(range_callback);

	err = vl53l0x_sensor_init();
	if (err) {
		LOG_ERR("VL53L0X init failed (err %d)", err);
		return 0;
	}

	/* Sensor fires measurements via its internal timer — nothing to do here */
	while (1) {
		k_sleep(K_FOREVER);
	}

	return 0;
}

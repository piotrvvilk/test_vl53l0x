#ifndef VL53L0X_SENSOR_H_
#define VL53L0X_SENSOR_H_

#include <stdint.h>

typedef void (*vl53l0x_result_cb_t)(uint16_t range_mm);

int  vl53l0x_sensor_init(void);
int  vl53l0x_start_measurement(void);
void vl53l0x_set_result_callback(vl53l0x_result_cb_t cb);
uint16_t vl53l0x_get_last_range_mm(void);

#endif /* VL53L0X_SENSOR_H_ */

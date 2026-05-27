#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

#include "vl53l0x_sensor.h"

LOG_MODULE_REGISTER(vl53l0x, LOG_LEVEL_INF);

#define VL53L0X_I2C_ADDR     0x29
#define VL53L0X_EXPECTED_ID  0xEE
#define MEASURE_TIMEOUT_MS   100

/* Registers */
#define REG_SYSRANGE_START    0x00
#define REG_SEQUENCE_CONFIG   0x01
#define REG_RESULT_INT_STATUS 0x13
#define REG_SYS_INT_CLEAR     0x0B
#define REG_MSRC_CONFIG       0x60
#define REG_MODEL_ID          0xC0
#define REG_RANGE_MM_H        0x1E   /* 2 bytes big-endian */

static const struct device *i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));

static struct k_work   start_work;
static struct k_timer  measure_timer;
static uint8_t         stop_variable;
static uint16_t        last_range_mm;
static vl53l0x_result_cb_t result_cb;

/* ---------- I2C helpers ---------- */

static int reg_write(uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = {reg, val};
	return i2c_write(i2c_dev, buf, sizeof(buf), VL53L0X_I2C_ADDR);
}

static int reg_read(uint8_t reg, uint8_t *val)
{
	return i2c_write_read(i2c_dev, VL53L0X_I2C_ADDR, &reg, 1, val, 1);
}

static int reg_update(uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur;
	int ret = reg_read(reg, &cur);

	if (ret) {
		return ret;
	}
	return reg_write(reg, (cur & ~mask) | (val & mask));
}

/* ---------- Internal calibration ---------- */

static int perform_single_ref_calibration(uint8_t vhv_init_byte)
{
	int ret = reg_write(REG_SYSRANGE_START, 0x01 | vhv_init_byte);

	if (ret) {
		return ret;
	}

	int64_t deadline = k_uptime_get() + 500;

	uint8_t status = 0;

	do {
		k_sleep(K_MSEC(1));
		ret = reg_read(REG_RESULT_INT_STATUS, &status);
		if (ret) {
			return ret;
		}
	} while (!(status & 0x07) && k_uptime_get() < deadline);

	if (!(status & 0x07)) {
		return -ETIMEDOUT;
	}

	ret  = reg_write(REG_SYS_INT_CLEAR, 0x01);
	ret |= reg_write(REG_SYSRANGE_START, 0x00);
	return ret;
}

/* ---------- Tuning settings (ST/Pololu reference) ---------- */

static int load_tuning_settings(void)
{
	static const uint8_t tbl[][2] = {
		{0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00},
		{0x10, 0x00}, {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF},
		{0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
		{0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00},
		{0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
		{0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
		{0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00},
		{0x62, 0x00}, {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},
		{0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
		{0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
		{0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00},
		{0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
		{0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00},
		{0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01}, {0x31, 0x04},
		{0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
		{0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28},
		{0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE},
		{0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
		{0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01},
		{0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
	};

	for (size_t i = 0; i < ARRAY_SIZE(tbl); i++) {
		int ret = reg_write(tbl[i][0], tbl[i][1]);

		if (ret) {
			return ret;
		}
	}
	return 0;
}

/* ---------- Measurement ---------- */

int vl53l0x_start_measurement(void)
{
	int ret;

	/* Required preamble for every single-shot (uses saved stop_variable) */
	ret  = reg_write(0x80, 0x01);
	ret |= reg_write(0xFF, 0x01);
	ret |= reg_write(0x00, 0x00);
	ret |= reg_write(0x91, stop_variable);
	ret |= reg_write(0x00, 0x01);
	ret |= reg_write(0xFF, 0x00);
	ret |= reg_write(0x80, 0x00);
	ret |= reg_write(REG_SYSRANGE_START, 0x01);

	return ret;
}

static void start_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	int ret = vl53l0x_start_measurement();

	if (ret) {
		LOG_ERR("start failed: %d", ret);
		return;
	}

	/* Poll RESULT_INTERRUPT_STATUS bit[2] = new range ready */
	uint8_t status = 0;
	int64_t deadline = k_uptime_get() + MEASURE_TIMEOUT_MS;

	do {
		k_sleep(K_MSEC(1));
		ret = reg_read(REG_RESULT_INT_STATUS, &status);
		if (ret) {
			LOG_ERR("poll failed: %d", ret);
			return;
		}
	} while (!(status & 0x07) && k_uptime_get() < deadline);

	if (!(status & 0x07)) {
		LOG_ERR("measurement timeout");
		return;
	}

	/* Check range status (bits [7:3]): 11=RANGE_COMPLETE (valid), others are errors */
	uint8_t range_status;

	ret = reg_read(0x14, &range_status);
	if (ret == 0 && (range_status >> 3) != 11) {
		LOG_WRN("range status error: 0x%X", range_status >> 3);
	}

	/* Read result */
	uint8_t reg = REG_RANGE_MM_H;
	uint8_t buf[2];

	ret = i2c_write_read(i2c_dev, VL53L0X_I2C_ADDR, &reg, 1, buf, sizeof(buf));
	if (ret) {
		LOG_ERR("read range failed: %d", ret);
	} else {
		last_range_mm = ((uint16_t)buf[0] << 8) | buf[1];
		LOG_INF("VL53L0X range: %u mm", last_range_mm);
		if (result_cb) {
			result_cb(last_range_mm);
		}
	}

	/* Clear INT — sensor wraca do idle (~5uA) */
	reg_write(REG_SYS_INT_CLEAR, 0x01);
}

static void timer_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&start_work);
}

/* ---------- I2C scan ---------- */

static void i2c_scan(void)
{
	bool found = false;

	LOG_INF("I2C scan (0x08-0x77):");
	for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
		uint8_t dummy;
		int ret = i2c_read(i2c_dev, &dummy, 1, addr);

		if (ret == 0) {
			LOG_INF("  device at 0x%02X", addr);
			found = true;
		}
	}
	if (!found) {
		LOG_WRN("  no devices found");
	}
}

/* ---------- Init ---------- */

int vl53l0x_sensor_init(void)
{
	int ret;
	uint8_t val;

	if (!device_is_ready(i2c_dev)) {
		LOG_ERR("I2C bus not ready");
		return -ENODEV;
	}

	i2c_scan();

	ret = reg_read(REG_MODEL_ID, &val);
	if (ret || val != VL53L0X_EXPECTED_ID) {
		LOG_ERR("VL53L0X not found (id=0x%02X, ret=%d)", val, ret);
		return -ENODEV;
	}
	LOG_INF("VL53L0X detected");

	/* Data init - save stop_variable needed for every single-shot start */
	ret  = reg_write(0x88, 0x00);
	ret |= reg_write(0x80, 0x01);
	ret |= reg_write(0xFF, 0x01);
	ret |= reg_write(0x00, 0x00);
	ret |= reg_read(0x91, &stop_variable);
	ret |= reg_write(0x00, 0x01);
	ret |= reg_write(0xFF, 0x00);
	ret |= reg_write(0x80, 0x00);
	if (ret) {
		LOG_ERR("data init failed: %d", ret);
		return ret;
	}

	ret = reg_update(REG_MSRC_CONFIG, 0x12, 0x12);
	if (ret) {
		return ret;
	}

	/* Signal rate limit: 0.25 MCPS (Q9.7 = 0x0020) */
	ret  = reg_write(0x44, 0x00);
	ret |= reg_write(0x45, 0x20);
	if (ret) {
		return ret;
	}

	ret = load_tuning_settings();
	if (ret) {
		LOG_ERR("tuning failed: %d", ret);
		return ret;
	}

	/* Interrupt on new sample ready */
	ret = reg_write(0x0A, 0x04);
	if (ret) {
		return ret;
	}

	/* Clear any pending interrupt */
	ret = reg_write(REG_SYS_INT_CLEAR, 0x01);
	if (ret) {
		return ret;
	}

	/* VHV calibration */
	ret = reg_write(REG_SEQUENCE_CONFIG, 0x01);
	ret |= perform_single_ref_calibration(0x40);
	if (ret) {
		LOG_ERR("VHV calibration failed: %d", ret);
		return ret;
	}

	/* Phase calibration */
	ret = reg_write(REG_SEQUENCE_CONFIG, 0x02);
	ret |= perform_single_ref_calibration(0x00);
	if (ret) {
		LOG_ERR("Phase calibration failed: %d", ret);
		return ret;
	}

	/* Restore default sequence: DSS + TCC + MSRC + PRE_RANGE + FINAL_RANGE */
	ret = reg_write(REG_SEQUENCE_CONFIG, 0xE8);
	if (ret) {
		return ret;
	}

	LOG_INF("VL53L0X calibration done");

	k_work_init(&start_work, start_work_handler);
	k_timer_init(&measure_timer, timer_expiry, NULL);
	k_timer_start(&measure_timer, K_SECONDS(1), K_SECONDS(1));

	LOG_INF("VL53L0X ready, measuring every 1 s");
	return 0;
}

void vl53l0x_set_result_callback(vl53l0x_result_cb_t cb)
{
	result_cb = cb;
}

uint16_t vl53l0x_get_last_range_mm(void)
{
	return last_range_mm;
}

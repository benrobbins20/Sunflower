/* SPDX-License-Identifier: MIT */
#include "app.h"
#include "app_config.h"
#include "em_core.h"
#include "sl_sleeptimer.h"
#include "sl_status.h"
#include <stdio.h>
#include <string.h>
#include "i2c_bus.h"
#include "ina237.h"
#include "servo.h"
#include "adc.h"
#include "board_pins.h"
#include "em_cmu.h"
#include "em_gpio.h"
#include "sl_bt_api.h"
#include "app_assert.h"
#include "gatt_db.h"   /* generated from config/btconf/gatt_configuration.btconf */
#include "photo.h"
#include "tracker.h"

/* Timers post work; the main loop owns processing. Keep handles alive globally. */
static sl_sleeptimer_timer_handle_t period_timer;
/* volatile makes ISR updates visible; atomic sections protect compound changes. */
static volatile uint32_t pending_jobs;
static volatile bool init_failed;
volatile app_stats_t app_stats;

/* 1 = print the INA237 readings every second over RTT. 0 = still read them into
 * the ina_* variables below (watch them in the debugger/Commander), but don't print. */
#define APP_LOG_INA 1

/* ======================= UI (BLE) interface ======================================
 * Everything the Android app can read or write. Service 3cdac709-8c5f-4076-b4a3-1ab13fa4a390.
 * Firmware -> app: ble_publish(), once per second.  App -> firmware: sl_bt_on_event().
 *
 *   Characteristic  GATT handle         Dir  Format (LE)                  Variable
 *   Servo A (pan)   gattdb_servo_a      R/W  u8, 0-180 deg                servo.c target angle
 *   Servo B (tilt)  gattdb_servo_b      R/W  u8, 0-180 deg                servo.c target angle
 *   Mode            gattdb_mode         R/W  u8, 0 = auto, 1 = manual     ui_manual_mode
 *   INA Monitor     gattdb_ina_monitor  R    3 x f32: mV, mA, mW          ina_bus_mv, ina_current_ma, ina_power_mw
 *   Photodiodes     gattdb_photodiodes  R    4 x f32: mV, PD1..PD4        photo_mv[]
 *   Battery         gattdb_battery      R    1 x f32: mV                  vbat_mv
 * ================================================================================= */
static bool ui_manual_mode = false;                               // app writes Mode: slider turns on manual control
static float vbat_mv;                                             // battery mV, set by the 1 s job
volatile uint32_t photo_mv[PHOTO_COUNT];                          // photodiode mV, filled by photo.c, used by tracker.c
static volatile float ina_bus_mv, ina_current_ma, ina_power_mw;   // INA237 panel mV, mA, mW
/* ================================================================================= */

// INA237 internal state: not sent to the app
static int ina_rc;                                                // init result: reads + publish skipped unless I2C_BUS_OK
static volatile float ina_shunt_uv, ina_temp_c;                   // debug only: printed/dumped, not published

#define SERVO_RAMP_MS        20u
#define SERVO_TEST_PERIOD_S  5u
static sl_sleeptimer_timer_handle_t servo_timer;
static volatile bool servo_pending;
static uint32_t servo_test_seconds;
static uint8_t servo_test_target = 90;

// sweep servos for testing (off)
static bool servo_test_enabled = false;


static uint8_t advertising_set_handle = 0xff;

static void servo_elapsed(sl_sleeptimer_timer_handle_t *timer, void *data)
{
	(void)timer;
	(void)data;
	/* Interrupt context: only post the work. Missed ticks coalesce into one step. */
	servo_pending = true;
}

static void period_elapsed(sl_sleeptimer_timer_handle_t *timer, void *data)
{
	(void)timer;
	(void)data;
	++app_stats.timer_events;
	/* Overflow is observable in app_stats rather than silently losing all timing evidence. */
	if (pending_jobs < APP_QUEUE_LIMIT) {
		++pending_jobs;
	} else {
		++app_stats.dropped_events;
	}
	/* Interrupt context: no processing, printing, blocking I/O, or sleep call. */
}

/* Copy the latest readings into the GATT database so the app can read them.
 * Local writes only: the stack answers the phone's reads from these values.
 * Status is ignored on purpose: before the BLE boot event these calls fail harmlessly. */
static void ble_publish(void)
{
	/* INA Monitor: 3 x float32 LE, same units as the RTT logger: mV, mA, mW. */
	if (ina_rc == I2C_BUS_OK) {
		float ina[3] = { ina_bus_mv, ina_current_ma, ina_power_mw };
		uint8_t buf[sizeof ina];
		memcpy(buf, ina, sizeof ina);
		(void)sl_bt_gatt_server_write_attribute_value(gattdb_ina_monitor, 0, sizeof buf, buf);
	}

	/* Photodiodes: 4 x float32 LE, mV (photo_mv[] from photo_dump()). */
	float pd[PHOTO_COUNT];
	for (int i = 0; i < PHOTO_COUNT; ++i) {
		pd[i] = (float)photo_mv[i];
	}
	uint8_t pd_buf[sizeof pd];
	memcpy(pd_buf, pd, sizeof pd);
	(void)sl_bt_gatt_server_write_attribute_value(gattdb_photodiodes, 0, sizeof pd_buf, pd_buf);

	/* Servo A/B: current target angle, so the app reads real positions on connect. */
	uint8_t a = servo_get_target_angle(SERVO_1);
	uint8_t b = servo_get_target_angle(SERVO_2);
	(void)sl_bt_gatt_server_write_attribute_value(gattdb_servo_a, 0, 1, &a);
	(void)sl_bt_gatt_server_write_attribute_value(gattdb_servo_b, 0, 1, &b);

	// Battery: 1 x float32 LE, mV
	uint8_t vb[sizeof vbat_mv];
	memcpy(vb, &vbat_mv, sizeof vb);
	(void)sl_bt_gatt_server_write_attribute_value(gattdb_battery, 0, sizeof vb, vb);
}

// 20 ms ramp timer runs only while the servos are powered (otherwise 50 wakeups/s for nothing)
static void servo_timer_update(void)
{
	bool running = false;
	sl_sleeptimer_is_timer_running(&servo_timer, &running);
	if (servo_is_active() && !running) {
		sl_sleeptimer_start_periodic_timer_ms(&servo_timer, SERVO_RAMP_MS, servo_elapsed, NULL, 0, 0);
		printf("Servo power on\r\n");
	} else if (!servo_is_active() && running) {
		sl_sleeptimer_stop_timer(&servo_timer);
		printf("Servo power off\r\n");
	}
}

void app_init(void)
{
	printf("Sunflower boot\r\n");
	/* Expose the compiled mode so the debugger can confirm the flashed image. */
	app_stats.mode = APP_MODE;
#if APP_MODE == APP_MODE_EM1 || APP_MODE == APP_MODE_DEMO
	/* TIMER PWM needs the high-frequency clock in EM1; EM2 stops that clock. */
	sl_power_manager_add_em_requirement(SL_POWER_MANAGER_EM1);
#endif
	/* Add project driver initialization here and check each returned status. */
	sl_status_t status = SL_STATUS_OK;

	// start INA237 
	i2c_bus_init();

	// IADC: FSRCO clock, VDD reference, single conversions
	adc_init();

	photo_init();

	/* Debug: read the ID registers directly, before the driver checks them. */
	uint8_t raw[2] = {0, 0};
	int id_rc = i2c_bus_read_reg(INA237_ADDR_DEFAULT, 0x3E, raw, 2);   /* MFG_ID */
	printf("INA237 MFG_ID rc=%d raw=0x%02X%02X (expect 0x5449)\r\n", id_rc, raw[0], raw[1]);
	raw[0] = raw[1] = 0;
	id_rc = i2c_bus_read_reg(INA237_ADDR_DEFAULT, 0x3F, raw, 2);       /* DEVICE_ID */
	printf("INA237 DEV_ID rc=%d raw=0x%02X%02X (expect 0x238x)\r\n", id_rc, raw[0], raw[1]);

	ina_rc = ina237_init(INA237_ADDR_DEFAULT, 0.100f, 0.4f);  /* Sunflower PCB: 100 mOhm shunt, 0.4 A max */
	/* 0 = OK; -1 NACK (wrong address / unpowered), -2 bus error, -3 timeout, -10 not an INA237. */
	printf("INA237 init: %d\r\n", ina_rc);

	/* Servos: TIMER1 PWM on PB03/PB04, both start centred at 90 deg. */
	servo_init();
	printf("Servo init: 50 Hz on PB03/PB04, center 90 deg\r\n");

	/* Tracker: steps the servos toward the brighter side once per period. */
	tracker_init();

	if (status == SL_STATUS_OK) {
		status = sl_sleeptimer_start_periodic_timer_ms(
				&period_timer, APP_PERIOD_MS, period_elapsed, NULL, 0, 0);
	}
	if (status == SL_STATUS_OK) {
		status = sl_sleeptimer_start_periodic_timer_ms(
				&servo_timer, SERVO_RAMP_MS, servo_elapsed, NULL, 0, 0);
	}

	// Latch startup failures so the sleep hooks leave the CPU available to debug
	app_stats.init_status = status;
	init_failed = status != SL_STATUS_OK;
}

void app_process_action(void)
{
	// macro for irqState: saves the interrupt on/off state
	CORE_DECLARE_IRQ_STATE;
	bool run_job;
	bool run_servo;

	/* Read + decrement is a transaction. Volatile alone cannot protect it. */
	CORE_ENTER_ATOMIC();
	run_job = pending_jobs != 0u;
	if (run_job) {
		--pending_jobs;
	}
	run_servo = servo_pending;
	servo_pending = false;
	CORE_EXIT_ATOMIC();

	if (run_servo) {
		/* Move each servo 1 deg toward its target (50 deg/s). */
		servo_ramp_step();
		servo_timer_update();          // stop the ramp timer once servos power off
	}

	if (run_job) {
		uint32_t start = sl_sleeptimer_get_tick_count();

		/* Test sweep (until Bluetooth sets targets): every SERVO_TEST_PERIOD_S seconds
		 * flip both targets between 0 and 180 deg. The ramp takes ~3.6 s to get there. */
		if (servo_test_enabled && ++servo_test_seconds >= SERVO_TEST_PERIOD_S) {
			servo_test_seconds = 0;
			servo_test_target = (servo_test_target == 180u) ? 0u : 180u;
			servo_set_target_angle(SERVO_1, servo_test_target);
			servo_set_target_angle(SERVO_2, servo_test_target);
			printf("Servo target: %u deg\r\n", (unsigned)servo_test_target);
		}

		/* Read the INA237 once per second (polled I2C, a few ms total). Skip if init failed. */
		if (ina_rc == I2C_BUS_OK) {
			ina237_read_bus_mV((float *)&ina_bus_mv);
			ina237_read_shunt_uV((float *)&ina_shunt_uv);
			ina237_read_current_mA((float *)&ina_current_ma);
			ina237_read_power_mW((float *)&ina_power_mw);
			ina237_read_die_temp_C((float *)&ina_temp_c);
			ina237_dump_regs();
			ina237_trigger();   // next one-shot conversion; INA237 powers down after ~50 ms
#if APP_LOG_INA
			/* newlib-nano printf has no %f, so print scaled integers: uA and uW keep small values visible. */
			printf("INA237: %ld mV  %ld uA  %ld uW  %ld C\r\n",
						 (long)ina_bus_mv,
						 (long)(ina_current_ma * 1000.0f),
						 (long)(ina_power_mw * 1000.0f),
						 (long)ina_temp_c);
#endif
		}

		// photodiodes: reads all 4 into photo_mv[] and prints one line
		photo_dump();

		// tracker: step the servos toward the brighter side
		if (!ui_manual_mode && tracker_step()) {
			printf("Track: pan %u, tilt %u deg\r\n",
				(unsigned)servo_get_target_angle(SERVO_1),
				(unsigned)servo_get_target_angle(SERVO_2)
			);
		}

		// battery: pin voltage through the 300k/100k divider (until vbat.c exists)
		uint32_t vbat_pin_mv;
		int vbat_rc = adc_read_mV(VBAT_SENSE_PORT, VBAT_SENSE_PIN, ADC_CONFIG_SLOW, &vbat_pin_mv);
		if (vbat_rc == ADC_OK) {
			vbat_mv = (float)(vbat_pin_mv * VBAT_DIVIDER_RATIO); // published by ble_publish()
			printf("VBAT: %lu mV (pin %lu mV)\r\n",
				(unsigned long)(vbat_pin_mv * VBAT_DIVIDER_RATIO),
				(unsigned long)vbat_pin_mv
			);
		}

		else {
			printf("VBAT read failed: rc=%d\r\n", vbat_rc);
		}

		// BLE: publish INA, photodiodes and servo angles for the app
		ble_publish();
		servo_timer_update();          // start the ramp timer if the tracker/test sweep set a new target

		/* Debug: how long the job took (sleeptimer ticks, 32768/s) and how many have run. */
		app_stats.last_job_ticks = sl_sleeptimer_get_tick_count() - start;
		++app_stats.completed_jobs;
	}
}

bool app_is_ok_to_sleep(void)
{
#if APP_MODE == APP_MODE_AWAKE
	/* Reference build: intentionally refuse idle sleep for the energy comparison. */
	return false;
#else
	/* SDK calls this with its sleep-decision critical section held. */
#if APP_MODE == APP_MODE_DEMO
	if (breath_pending) {
		return false;
	}
#endif
	return pending_jobs == 0u && !servo_pending && !init_failed;
#endif
}

sl_power_manager_on_isr_exit_t app_sleep_on_isr_exit(void)
{
	/* Wake into the cooperative loop instead of returning directly to sleep. */
	/* A posted event must reach the main loop before another sleep. */
#if APP_MODE == APP_MODE_DEMO
	if (breath_pending) {
		return SL_POWER_MANAGER_WAKEUP;
	}
#endif
	return pending_jobs != 0u || servo_pending || init_failed
			? SL_POWER_MANAGER_WAKEUP : SL_POWER_MANAGER_IGNORE;
}

/* Start (or restart) connectable advertising, 100 ms interval. */
static void advertising_start(void)
{
	sl_status_t sc;
	/* Advertising data: flags + the device name from the GATT database ("Sunflower"). */
	sc = sl_bt_legacy_advertiser_generate_data(advertising_set_handle,
																						 sl_bt_advertiser_general_discoverable);
	app_assert_status(sc);
	sc = sl_bt_legacy_advertiser_start(advertising_set_handle,
																		 sl_bt_legacy_advertiser_connectable);
	app_assert_status(sc);
}

/* Bluetooth stack events. Overrides the SDK's weak default.
 * NOT an interrupt: the stack calls this from sl_system_process_action() in the main loop. */
void sl_bt_on_event(sl_bt_msg_t *evt)
{
	sl_status_t sc;

	switch (SL_BT_MSG_ID(evt->header)) {
		/* Radio is ready. Do not call any stack command before this event. */
		case sl_bt_evt_system_boot_id: {
			bd_addr address;
			uint8_t address_type;
			sc = sl_bt_system_get_identity_address(&address, &address_type);
			app_assert_status(sc);
			/* Stored little-endian: print backwards so it matches what a phone shows. */
			printf("BLE boot, address %02X:%02X:%02X:%02X:%02X:%02X\r\n",
						 address.addr[5], address.addr[4], address.addr[3],
						 address.addr[2], address.addr[1], address.addr[0]);

			sc = sl_bt_advertiser_create_set(&advertising_set_handle);
			app_assert_status(sc);
			/* Interval in 0.625 ms units: 160 = 100 ms. Duration/events 0 = forever. */
			// 1600 x 0.625 ms = 1 s advertising interval (was 100 ms): ~10x less radio time while waiting
			sc = sl_bt_advertiser_set_timing(advertising_set_handle, 1600, 1600, 0, 0);
			app_assert_status(sc);
			advertising_start();
			printf("BLE advertising as \"Sunflower\"\r\n");
			break;
		}

		case sl_bt_evt_connection_opened_id:
			/* A phone owns the servos now: stop the test sweep. */
			servo_test_enabled = false;
			printf("BLE connected (test sweep off)\r\n");
			break;

		case sl_bt_evt_connection_closed_id:
			printf("BLE disconnected, reason 0x%04X\r\n",
						 (unsigned)evt->data.evt_connection_closed.reason);

			// clear manual mode on disconnect
			ui_manual_mode = false;
			uint8_t auto_mode = 0;
			(void)sl_bt_gatt_server_write_attribute_value(gattdb_mode, 0, 1, &auto_mode);

			/* Advertising stops on connect; restart it so the phone can reconnect. */
			advertising_start();
			break;

		/* A phone wrote a characteristic. Servo A/B: 1 byte, 0-180 degrees. */
		case sl_bt_evt_gatt_server_attribute_value_id: {
			uint16_t att = evt->data.evt_gatt_server_attribute_value.attribute;
			uint8_t len = evt->data.evt_gatt_server_attribute_value.value.len;
			const uint8_t *data = evt->data.evt_gatt_server_attribute_value.value.data; // read only pointer to the first byte of data

			/* Mode: 0 = auto (tracker), 1 = manual (app steers via Servo A/B). */
			if (att == gattdb_mode) {
				ui_manual_mode = (len == 1u && data[0] == 1u);
				printf("BLE mode: %s\r\n", ui_manual_mode ? "manual" : "auto");
				break;
			}

			// Servo A/B: the byte is the target angle, 0-180 deg
			if (att == gattdb_servo_a || att == gattdb_servo_b) {
				uint8_t angle = data[0];

				if (len != 1 || angle > 180u) {
					printf("BLE write ignored: len %u, value %u\r\n", (unsigned)len, (unsigned)angle);
					break;
				}
				/* Only set the target: the 20 ms ramp moves the servo there. */
				if (att == gattdb_servo_a) {
					servo_set_target_angle(SERVO_1, angle);
					printf("BLE Servo A target: %u deg\r\n", (unsigned)angle);
				} else {
					servo_set_target_angle(SERVO_2, angle);
					printf("BLE Servo B target: %u deg\r\n", (unsigned)angle);
				}
				servo_timer_update();      // phone set a new target: start the ramp timer
			} else {
				printf("BLE write to unhandled attribute %u\r\n", (unsigned)att);
			}
			break;
		}

		default:
			break;
	}
}

/* SG90 servo driver: TIMER1 CC0/CC1, 50 Hz PWM, pins from board_pins.h. */
#ifndef SERVO_H
#define SERVO_H
#include <stdint.h>
#include <stdbool.h>

typedef enum {
	SERVO_1 = 0,
	SERVO_2 = 1,
	SERVO_COUNT,
} servo_t;

void servo_init(void);
void servo_set_us(servo_t servo, uint16_t pulse_us);
void servo_set_angle(servo_t servo, uint8_t angle_deg);
void servo_set_target_angle(servo_t servo, uint8_t angle_deg);
uint8_t servo_get_target_angle(servo_t servo);
void servo_ramp_step(void);
void servo_disable(void);
void servo_enable(void);
bool servo_is_active(void);

#endif // SERVO_H

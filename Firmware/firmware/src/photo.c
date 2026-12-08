#include "photo.h"
#include "adc.h"
#include "board_pins.h"
#include "em_gpio.h"
#include <stdio.h>

typedef struct {
    GPIO_Port_TypeDef port; 
    uint8_t pin; 
} photo_pin_t;

static const photo_pin_t photo_pins[PHOTO_COUNT] = {
    [PHOTO_1] = { PHOTO_1_PORT, PHOTO_1_PIN },
    [PHOTO_2] = { PHOTO_2_PORT, PHOTO_2_PIN },
    [PHOTO_3] = { PHOTO_3_PORT, PHOTO_3_PIN },
    [PHOTO_4] = { PHOTO_4_PORT, PHOTO_4_PIN },
};

// photo_mv[] is defined in app.c (UI section): photo.c fills it, tracker.c and BLE read it

#define PHOTO_SAMPLES 8u   // ADC reads averaged per sensor: smooths 10-20 mV jitter so the tracker doesn't hunt


void photo_init(void) {
    // called after adc_init() in app.c
    for (photo_t s = PHOTO_1; s < PHOTO_COUNT; s++) {
        // AIN: digital input buffer off, no pullup
        GPIO_PinModeSet(photo_pins[s].port, photo_pins[s].pin, gpioModeDisabled, 0);
        photo_mv[s] = 0u;
    }
}

int photo_read_mV(photo_t sensor, uint32_t *mv) {
    if (sensor >= PHOTO_COUNT) {
        return ADC_BAD_ARG;
    }

    // average PHOTO_SAMPLES fast reads (a few us each) into one value
    uint32_t sum = 0;
    for (uint32_t n = 0; n < PHOTO_SAMPLES; n++) {
        uint32_t one;
        int rc = adc_read_mV(photo_pins[sensor].port, photo_pins[sensor].pin, ADC_CONFIG_FAST, &one);
        if (rc != ADC_OK) {
            return rc;   // keep the caller's last good value
        }
        sum += one;
    }
    *mv = (sum + PHOTO_SAMPLES / 2u) / PHOTO_SAMPLES;   // rounded average
    return ADC_OK;
}

int photo_read_all_mV(void) {

    // overall result for 4 PD readings
    int rc = ADC_OK;

    for (photo_t s = PHOTO_1; s < PHOTO_COUNT; s++) {
        uint32_t mv;
        int r = photo_read_mV(s, &mv);

        // read returns OK, write to array
        if (r == ADC_OK) {
            photo_mv[s] = mv;
        }

        // read failed: keep this sensor's last good mV,
        //   and record the error in rc on the first failure
        else if (rc == ADC_OK) {
            rc = r;
        }
    }

    return rc;
}

void photo_dump(void) {
    int rc = photo_read_all_mV();
    printf("PD: %lu %lu %lu %lu mV%s\r\n",
        (unsigned long)photo_mv[PHOTO_1],
        (unsigned long)photo_mv[PHOTO_2],
        (unsigned long)photo_mv[PHOTO_3],
        (unsigned long)photo_mv[PHOTO_4],
        rc == ADC_OK ? "" : " (read failed, stale)" // add stale note if the read failed
    );
}
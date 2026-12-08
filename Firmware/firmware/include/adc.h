#ifndef ADC_H
#define ADC_H
#include <stdint.h>
#include "em_gpio.h"

#define ADC_OK        0
#define ADC_TIMEOUT  (-1)
#define ADC_BAD_ARG  (-2)

typedef enum {
    ADC_CONFIG_SLOW = 0, // 1MHz for longer higher impedance reads. Must charge the internal adc cap
    ADC_CONFIG_FAST = 1 // 10MHz for faster lower impedance reads
} adc_config_t;

void adc_init(void);
int  adc_read_mV(GPIO_Port_TypeDef port, uint8_t pin, adc_config_t cfg, /*out*/ uint32_t *mv);

#endif

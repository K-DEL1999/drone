#ifndef HC_S04_HEADER_H
#define HC_S04_HEADER_H

#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ultra-sonic sensors pins
typedef struct {
    gpio_num_t trig;
    gpio_num_t echo;
} uss_pins_t;

void init_HC_S04(gptimer_handle_t *gp, uss_pins_t *p, QueueHandle_t msg_queue);

#endif /*HC_S04_MODULE_HEADER_H*/
    

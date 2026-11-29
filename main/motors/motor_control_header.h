#ifndef MOTOR_CONTROL_HEADER_H
#define MOTOR_CONTROL_HEADER_H

#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "dshot/dshot_esc_encoder.h"
#include "driver/rmt_tx.h"

typedef struct {
    QueueHandle_t msg_queue_1;
    QueueHandle_t msg_queue_2;
} Msg_Queues_t;

typedef struct {
    gpio_num_t motor1;
    gpio_num_t motor2;
    gpio_num_t motor3;
    gpio_num_t motor4;
} motor_pins_t;

void init_motors(gptimer_handle_t *gptimer, motor_pins_t *p, Msg_Queues_t *msg_queues, 
                 float (*altitude_pid_controller)(gptimer_handle_t gp, uint64_t alt_val));

#endif /*MOTOR_CONTROL_HEADER_H*/

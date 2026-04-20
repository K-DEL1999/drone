#ifndef MOTOR_CONTROL_HEADER_H
#define MOTOR_CONTROL_HEADER_H

#include "dshot/dshot_esc_encoder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rmt_tx.h"

#define DSHOT_MOTOR_OFF (uint16_t)0
#define DSHOT_SAVE_SETTINGS (uint16_t)12
#define DSHOT_REVERSE_SPIN (uint16_t)8

// Throttle value type -- dshot_esc_throttle_t defined in dshot_esc_encoder.h
typedef uint16_t throttle_speed_t;
typedef uint16_t command_t;

// Struct holding all important variables for RMT peripheral
typedef struct {
    char id;
    rmt_channel_handle_t esc_chan;
    rmt_encoder_handle_t dshot_encoder;
    rmt_transmit_config_t tx_config;
    dshot_esc_throttle_t throttle; 
} motor_t;

// Start the motors before using them -- you shuld heat a start up beep!
void start_motors(gpio_num_t gpio_num_1, gpio_num_t gpio_num_2, gpio_num_t gpio_num_3, gpio_num_t gpio_num_4);

// Set motor throttle values --- both commands and throttle
int set_throttle_m1(throttle_speed_t thro);
int set_throttle_m2(throttle_speed_t thro);
int set_throttle_m3(throttle_speed_t thro);
int set_throttle_m4(throttle_speed_t thro);

// Get motor throttle values
throttle_speed_t get_throttle_m1(void);
throttle_speed_t get_throttle_m2(void);
throttle_speed_t get_throttle_m3(void);
throttle_speed_t get_throttle_m4(void);

// Check motor functionality -- increases throttle then decreases and maintains
void test_motors(void);

#endif /*MOTOR_CONTROL_HEADER_H*/

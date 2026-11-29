#include "motor_control_header.h"

#define INCREMENT    (uint16_t)10
#define MIN_THROTTLE (uint16_t)60
#define MAX_THROTTLE (uint16_t)200
#define DSHOT_ESC_RESOLUTION_HZ 40000000 // 40MHz resolution, DSHot protocol needs a relative high resolution

#define MIN(a,b) (((a) < (b)) ? (a) : (b)) 
#define MAX(a,b) (((a) > (b)) ? (a) : (b)) 

// Struct holding all important variables for RMT peripheral
typedef struct {
    char id;
    rmt_channel_handle_t esc_chan;
    rmt_encoder_handle_t dshot_encoder;
    rmt_transmit_config_t tx_config;
    dshot_esc_throttle_t throttle; 
} motor_t;

typedef struct {
    motor_t m1;
    motor_t m2;
    motor_t m3;
    motor_t m4;
} quadcopter_motors_t;

typedef struct {
    quadcopter_motors_t motors;
    QueueHandle_t msg_queue_1; 
    QueueHandle_t msg_queue_2; 
    gptimer_handle_t gptimer;
    float (*altitude_pid_controller)(gptimer_handle_t gp, uint64_t alt_val);
} task_data_t;

static void motor_manager(void * pvParameters);
static void create_RMT_TX_channel(rmt_channel_handle_t *esc_chan, gpio_num_t gpio_num);
static void install_dshot_esc_encoder(rmt_encoder_handle_t *dshot_encoder);
static void add_motor(motor_t *m);
static void connect_rmt_channel_to_motor(motor_t *m, gpio_num_t gpio_num);

#define MOTORS_STACK_SIZE 16384
void init_motors(gptimer_handle_t *gptimer, motor_pins_t *m, Msg_Queues_t *msg_queues, 
                float (*altitude_pid_controller)(gptimer_handle_t gp, uint64_t alt_val)){

    quadcopter_motors_t motors;
    
    add_motor(&motors.m1);
    add_motor(&motors.m2);
    add_motor(&motors.m3);
    add_motor(&motors.m4);
    
    connect_rmt_channel_to_motor(&motors.m1, m->motor1);
    connect_rmt_channel_to_motor(&motors.m2, m->motor2);
    connect_rmt_channel_to_motor(&motors.m3, m->motor3);
    connect_rmt_channel_to_motor(&motors.m4, m->motor4);

    printf("M1 channel: %p\n", (void*)motors.m1.esc_chan);
    printf("M2 channel: %p\n", (void*)motors.m2.esc_chan);
    printf("M3 channel: %p\n", (void*)motors.m3.esc_chan);
    printf("M4 channel: %p\n", (void*)motors.m4.esc_chan);

    task_data_t *pvparameters = pvPortMalloc(sizeof(task_data_t));
    pvparameters->motors = motors;
    pvparameters->msg_queue_1 = msg_queues->msg_queue_1; 
    pvparameters->msg_queue_2 = msg_queues->msg_queue_2;
    pvparameters->gptimer = *gptimer;
    pvparameters->altitude_pid_controller = altitude_pid_controller; 

    xTaskCreate(motor_manager, "Motor_Task", MOTORS_STACK_SIZE, (void *)pvparameters, 5, NULL);
    vTaskDelay(pdMS_TO_TICKS(5000));
}

#define HC_S04_MAX_READING 23000UL
#define HC_S04_MIN_READING 116UL 
// 100 --- capped   76 mph
// 75  --- capped   55 mph
// 50  --- capped   38 mph
// 25  --- capped   20 mph
// 12  --- capped    9 mph
// 6   --- capped    5 mph
// 1   --- capped 0.75 mph 
#define DELTA_LIMIT 50 
#define FAULT_HEIGHT 10607UL

#define FAULT_HEIGHT_CHECK(x) (x & 0b1)
#define SET_FAULT_HEIGHT_FLAG(x) (x |= 0x0001)
#define ALTITUDE_SIGN_CHECK(x) (x & 0b10)
#define SET_ALTITUDE_SIGN(x) (x |= 0x0002)
static void motor_manager(void * pvParameters){
    task_data_t *p = (task_data_t*)pvParameters;     
    QueueHandle_t altitude_msg_queue = p->msg_queue_1;
    QueueHandle_t user_input_msg_queue = p->msg_queue_2;
    quadcopter_motors_t motors = p->motors;
    gptimer_handle_t gptimer = p->gptimer;
    float (*altitude_pid_controller)(gptimer_handle_t, uint64_t) = p->altitude_pid_controller;
 
    vPortFree(p);

    uint64_t altitude_reading;
    uint16_t altitude_adjustment, prev_altitude_adjustment = 0;
    float raw_altitude_adjustment;

    uint16_t user_input_thrust;
    uint16_t scalar;
    
    //uint16_t attitude_adjustment_pitch_1;
    //uint16_t attitude_adjustment_pitch_2;
    //uint16_t attitude_adjustment_roll_1;
    //uint16_t attitude_adjustment_roll_2;

    int current_delta;

    register unsigned int flags = 0x0000; 

    while (1){
        user_input_thrust = 30;
        altitude_adjustment = 0;
        raw_altitude_adjustment = 0;
        //attitude_adjustment_pitch_1 = 0;
        //attitude_adjustment_pitch_2 = 0;
        //attitude_adjustment_roll_1 = 0;
        //attitude_adjustment_roll_2 = 0;

        if (FAULT_HEIGHT_CHECK(flags)){
            motors.m1.throttle.throttle = (motors.m1.throttle.throttle <= MIN_THROTTLE) ? MIN_THROTTLE : (motors.m1.throttle.throttle - (uint16_t)10);
            motors.m2.throttle.throttle = (motors.m2.throttle.throttle <= MIN_THROTTLE) ? MIN_THROTTLE : (motors.m2.throttle.throttle - (uint16_t)10);
            motors.m3.throttle.throttle = (motors.m3.throttle.throttle <= MIN_THROTTLE) ? MIN_THROTTLE : (motors.m3.throttle.throttle - (uint16_t)10);
            motors.m4.throttle.throttle = (motors.m4.throttle.throttle <= MIN_THROTTLE) ? MIN_THROTTLE : (motors.m4.throttle.throttle - (uint16_t)10);
        }
        else if (altitude_msg_queue != NULL && uxQueueMessagesWaiting(altitude_msg_queue) != 0){ 
            xQueueReceive(altitude_msg_queue, &altitude_reading, 0);
            
            if (altitude_reading >= FAULT_HEIGHT){
                SET_FAULT_HEIGHT_FLAG(flags); 
            }
            else if (altitude_reading < HC_S04_MAX_READING){ 
                raw_altitude_adjustment = altitude_pid_controller(gptimer, altitude_reading);
                if (raw_altitude_adjustment < 0){
                    SET_ALTITUDE_SIGN(flags);
                    altitude_adjustment = (uint16_t)MIN(UINT16_MAX, ((-1)*raw_altitude_adjustment));
                }
                else {
                    altitude_adjustment = (uint16_t)MIN(UINT16_MAX, raw_altitude_adjustment);
                }
                
                current_delta = altitude_adjustment - prev_altitude_adjustment;
               
                altitude_adjustment = (current_delta < DELTA_LIMIT) ? altitude_adjustment : 0;
            }
        }      
    
        /* 
        if (uxQueueMessageWaiting(MPU_msg_queue) != 0){
        }
        */ 

        if (uxQueueMessagesWaiting(user_input_msg_queue) != 0){
            xQueueReceive(user_input_msg_queue, &user_input_thrust, 0);
            if (user_input_thrust < 10){
                scalar = 3;
                motors.m1.throttle.throttle = MIN((motors.m1.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m2.throttle.throttle = MIN((motors.m2.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m3.throttle.throttle = MIN((motors.m3.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m4.throttle.throttle = MIN((motors.m4.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
            }
            else if (user_input_thrust < 20){
                scalar = 2;
                motors.m1.throttle.throttle = MIN((motors.m1.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m2.throttle.throttle = MIN((motors.m2.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m3.throttle.throttle = MIN((motors.m3.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m4.throttle.throttle = MIN((motors.m4.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
            }
            else if (user_input_thrust < 30){
                scalar = 1;
                motors.m1.throttle.throttle = MIN((motors.m1.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m2.throttle.throttle = MIN((motors.m2.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m3.throttle.throttle = MIN((motors.m3.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
                motors.m4.throttle.throttle = MIN((motors.m4.throttle.throttle + scalar*INCREMENT), MAX_THROTTLE);
            }
            else if (user_input_thrust < 40){
                scalar = 0;
            }
            else if (user_input_thrust < 50){
                scalar = 1;
                motors.m1.throttle.throttle = MAX((motors.m1.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m2.throttle.throttle = MAX((motors.m2.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m3.throttle.throttle = MAX((motors.m3.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m4.throttle.throttle = MAX((motors.m4.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
            }
            else if (user_input_thrust < 60){
                scalar = 2;
                motors.m1.throttle.throttle = MAX((motors.m1.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m2.throttle.throttle = MAX((motors.m2.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m3.throttle.throttle = MAX((motors.m3.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m4.throttle.throttle = MAX((motors.m4.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
            }
            else if (user_input_thrust < 70){
                scalar = 3;
                motors.m1.throttle.throttle = MAX((motors.m1.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m2.throttle.throttle = MAX((motors.m2.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m3.throttle.throttle = MAX((motors.m3.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
                motors.m4.throttle.throttle = MAX((motors.m4.throttle.throttle - scalar*INCREMENT), MIN_THROTTLE);
            }
        }

        if (ALTITUDE_SIGN_CHECK(flags)){
            motors.m1.throttle.throttle = MAX((motors.m1.throttle.throttle - altitude_adjustment), MIN_THROTTLE);
            motors.m2.throttle.throttle = MAX((motors.m2.throttle.throttle - altitude_adjustment), MIN_THROTTLE);
            motors.m3.throttle.throttle = MAX((motors.m3.throttle.throttle - altitude_adjustment), MIN_THROTTLE);
            motors.m4.throttle.throttle = MAX((motors.m4.throttle.throttle - altitude_adjustment), MIN_THROTTLE);
        }
        else {
            motors.m1.throttle.throttle = MIN((motors.m1.throttle.throttle + altitude_adjustment), MAX_THROTTLE);
            motors.m2.throttle.throttle = MIN((motors.m2.throttle.throttle + altitude_adjustment), MAX_THROTTLE);
            motors.m3.throttle.throttle = MIN((motors.m3.throttle.throttle + altitude_adjustment), MAX_THROTTLE);
            motors.m4.throttle.throttle = MIN((motors.m4.throttle.throttle + altitude_adjustment), MAX_THROTTLE);
        }
/*
        motors.m1.throttle.throttle += (attitude_adjustment_pitch_1 + attitude_adjustment_roll_1);
        motors.m2.throttle.throttle += (attitude_adjustment_pitch_2 + attitude_adjustment_roll_1);
        motors.m3.throttle.throttle += (attitude_adjustment_pitch_2 + attitude_adjustment_roll_2);
        motors.m4.throttle.throttle += (attitude_adjustment_pitch_1 + attitude_adjustment_roll_2);
 */  
       esp_err_t err; 
       err = rmt_transmit(motors.m1.esc_chan, motors.m1.dshot_encoder, &(motors.m1.throttle), sizeof(motors.m1.throttle), &(motors.m1.tx_config));
       if (err != ESP_OK) {
           printf("M1 TX ERROR: %s\n", esp_err_to_name(err));
       }
        
        err = rmt_transmit(motors.m2.esc_chan, motors.m2.dshot_encoder, &(motors.m2.throttle), sizeof(motors.m2.throttle), &(motors.m2.tx_config));
        if (err != ESP_OK) {
            printf("M2 TX ERROR: %s\n", esp_err_to_name(err));
        }
        
        err = rmt_transmit(motors.m3.esc_chan, motors.m3.dshot_encoder, &(motors.m3.throttle), sizeof(motors.m3.throttle), &(motors.m3.tx_config));
        if (err != ESP_OK) {
            printf("M3 TX ERROR: %s\n", esp_err_to_name(err));
        }
        
        err = rmt_transmit(motors.m4.esc_chan, motors.m4.dshot_encoder, &(motors.m4.throttle), sizeof(motors.m4.throttle), &(motors.m4.tx_config));
        if (err != ESP_OK) {
            printf("M4 TX ERROR: %s\n", esp_err_to_name(err));
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

//=====================================================================================================
// These functions initialize motor classes and sets up RMT channels for each motor.
// RMT is used to communicate with ESCs which control motors.
// RMT will be sending DSHOT300 frames to the ESCs which will control the motors.
//=====================================================================================================
// Creates RMT Channel

// Why is mem block 48 and not 64 ?
// For esp32s3 mem_block_symbol has to be 48 when using more than 2 channels. Otherwise 64 is to be used.
//  For the ESP32 wroom (nodemcu32s) this restriction does not exist. Previous iteration has 4 channels
//  each with 64. Since we are using 4 tx channels with esp32s3 then we set it to 48
static void create_RMT_TX_channel(rmt_channel_handle_t *esc_chan, gpio_num_t gpio_num){
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT, // select a clock that can provide needed resolution
        .gpio_num = gpio_num,
        .mem_block_symbols = 48, // originally 64 but if we want 4 RMT channels it cannot exeed 48 for ESP32s3
        .resolution_hz = DSHOT_ESC_RESOLUTION_HZ,
        .trans_queue_depth = 10, // set the number of transactions that can be pending in the background
    };
    esp_err_t err = rmt_new_tx_channel(&tx_chan_config, esc_chan);
    
    printf("GPIO %d: RMT creation: %s\n",
           gpio_num, esp_err_to_name(err));

    ESP_ERROR_CHECK(err);
}

// Configure RMT encoder 
static void install_dshot_esc_encoder(rmt_encoder_handle_t *dshot_encoder){
    dshot_esc_encoder_config_t encoder_config = {
        .resolution = DSHOT_ESC_RESOLUTION_HZ,
        .baud_rate = 300000, // DSHOT300 protocol
        .post_delay_us = 40, // extra delay between each frame

    };
    //ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, &dshot_encoder));
    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, dshot_encoder));
}

// Initialize motor class
static void add_motor(motor_t *m){
    m->esc_chan = NULL;
    m->dshot_encoder = NULL;
    (m->tx_config).loop_count = 0;
    (m->throttle).throttle = 48;
    (m->throttle).telemetry_req = 0;     
}

// Create and connect RMT channels to motors
static void connect_rmt_channel_to_motor(motor_t *m, gpio_num_t gpio_num){
    printf("\nInitializing motor on GPIO %d\n", gpio_num);

    // Create RMT TX Channel
    create_RMT_TX_channel(&(m->esc_chan), gpio_num);

    printf("RMT channel created: %p\n", (void*)m->esc_chan);

    // Install Dshot ESC encoder
    install_dshot_esc_encoder(&(m->dshot_encoder));

    printf("DSHOT encoder installed: %p\n", (void*)m->dshot_encoder);

    // Enable RMT TX Channel
    esp_err_t err = rmt_enable(m->esc_chan);

    printf("RMT enable result: %s\n", esp_err_to_name(err));

    ESP_ERROR_CHECK(err);
}

//=====================================================================================================



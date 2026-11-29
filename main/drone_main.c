#include <stdio.h>
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gptimer.h"
#include "drone_header.h"

#define MOTOR_PIN_1 4 // TL 1
#define MOTOR_PIN_2 5 // BL 2
#define MOTOR_PIN_3 6 // BR 3
#define MOTOR_PIN_4 7 // TR 4

#define TRIG_PIN 41
#define ECHO_PIN 42

static void start_reciever(QueueHandle_t msg_queue);
static void start_data_fetching(void * pvParameters);

void app_main(void){
    QueueHandle_t HC_S04_msg_queue = xQueueCreate(4, sizeof(uint64_t));
    QueueHandle_t User_Input_msg_queue = xQueueCreate(4, sizeof(uint16_t));
    Msg_Queues_t msg_queues = {
        .msg_queue_1 = HC_S04_msg_queue,
        .msg_queue_2 = User_Input_msg_queue
    }; 

    gptimer_handle_t gptimer;
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = resolution_hz,
    };
    gptimer_new_timer(&timer_config, &gptimer);
     
    gptimer_enable(gptimer);
    gptimer_start(gptimer);

    uss_pins_t uss_pins = {
        .trig = TRIG_PIN,
        .echo = ECHO_PIN 
    }; 
    init_HC_S04(&gptimer, &uss_pins, HC_S04_msg_queue);

    start_reciever(User_Input_msg_queue);

    motor_pins_t motor_pins = {
        .motor1 = MOTOR_PIN_1,
        .motor2 = MOTOR_PIN_2,
        .motor3 = MOTOR_PIN_3,
        .motor4 = MOTOR_PIN_4
    };
    init_motors(&gptimer, &motor_pins, &msg_queues, get_altitude_PID_adjustments); 
    
    while (1){
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

#define RECEIVER_STACK_SIZE 4096
static void start_reciever(QueueHandle_t msg_queue){
    init_rc_controller();
    
    BaseType_t ret = xTaskCreate(start_data_fetching, "Receive_Data_Task", RECEIVER_STACK_SIZE, (void *)msg_queue, 5, NULL);
    printf("xTaskCreate returned: %d\n", ret);
}

static void start_data_fetching(void * pvParameters){
    unsigned char * array;    
    uint16_t user_val;
    QueueHandle_t msg_queue = (QueueHandle_t)pvParameters;
    
    while (1){
        array = get_data();
        user_val = (uint16_t)(((array[2] >> 4) * 10) + (array[2] & 0x0F));
        
        xQueueSend(msg_queue, &user_val, 0); 
        vTaskDelay(pdMS_TO_TICKS(100));
    } 
}   


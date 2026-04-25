#include "motor_control_header.h"

#define DSHOT_ESC_RESOLUTION_HZ 40000000 // 40MHz resolution, DSHot protocol needs a relative high resolution
#define STACK_SIZE 1024
#define SPECIAL_COMMAND_CHECK(m,throttle) ((throttle < (uint16_t)48) ? send_command(m,throttle) : send_throttle(m,throttle))

// Motor classes - only visible in this file
static motor_t m1;
static throttle_speed_t new_throttle_m1; // used to update throttle value in class and make sure value is valid

static motor_t m2;
static throttle_speed_t new_throttle_m2; // used to update throttle value in class and make sure value is valid

static motor_t m3;
static throttle_speed_t new_throttle_m3; // used to update throttle value in class and make sure value is valid

static motor_t m4;
static throttle_speed_t new_throttle_m4; // used to update throttle value in class and make sure value is valid

// flags signaling whether motor tasks are ready to update throttle
static int update_motor_throttle_1;
static int update_motor_throttle_2;
static int update_motor_throttle_3;
static int update_motor_throttle_4;

// =================================================================
// Function Prototypes -- function declarations 
// =================================================================
static void send_command(motor_t *m, command_t cmd);
static void send_throttle(motor_t *m, throttle_speed_t thro);


static void motor_manager(void * pvParameters);
/*
static void motor_manager_1(void * pvParameters);
static void motor_manager_2(void * pvParameters);
static void motor_manager_3(void * pvParameters);
static void motor_manager_4(void * pvParameters);
*/

static void create_RMT_TX_channel(rmt_channel_handle_t *esc_chan, gpio_num_t gpio_num);
static void install_dshot_esc_encoder(rmt_encoder_handle_t *dshot_encoder);
static void new_motor(motor_t *m);
static void connect_rmt_channel_to_motor(motor_t *m, gpio_num_t gpio_num);
// =================================================================

// =================================================================
// Function defintions
// =================================================================
void test_motors(void){
    throttle_speed_t thro = 100;
    
    for (; thro < 200; thro+=1){
        set_throttle_m1(thro);
        set_throttle_m2(thro);
        set_throttle_m3(thro);
        set_throttle_m4(thro);
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    for (; thro > 100; thro-=1){
        set_throttle_m1(thro);
        set_throttle_m2(thro);
        set_throttle_m3(thro);
        set_throttle_m4(thro);

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void start_motors(gpio_num_t gpio_num_1, gpio_num_t gpio_num_2, gpio_num_t gpio_num_3, gpio_num_t gpio_num_4){
    new_motor(&m1);
    new_motor(&m2);
    new_motor(&m3);
    new_motor(&m4);
    
    connect_rmt_channel_to_motor(&m1, gpio_num_1);
    connect_rmt_channel_to_motor(&m2, gpio_num_2);
    connect_rmt_channel_to_motor(&m3, gpio_num_3);
    connect_rmt_channel_to_motor(&m4, gpio_num_4);

    TaskHandle_t xHandle_1 = NULL;
    xTaskCreate(motor_manager, "Motor1_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY, &xHandle_1);

    /* 
    TaskHandle_t xHandle_1 = NULL;
    xTaskCreate(motor_manager_1, "Motor1_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY, &xHandle_1);

    TaskHandle_t xHandle_2 = NULL;
    xTaskCreate(motor_manager_2, "Motor2_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY, &xHandle_2);
    
    TaskHandle_t xHandle_3 = NULL;
    xTaskCreate(motor_manager_3, "Motor3_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY, &xHandle_3);

    TaskHandle_t xHandle_4 = NULL;
    xTaskCreate(motor_manager_4, "Motor4_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY, &xHandle_4);
    */

    vTaskDelay(pdMS_TO_TICKS(5000));
 
}

// unsigned int 16 so data type wont allow negative values --- return 0 if success otherwise ERROR!
int set_throttle_m1(throttle_speed_t thro){
    if (thro < 2048){
        new_throttle_m1 = thro;
        update_motor_throttle_1 = 1;
        return 0; 
    }

    return 1; // out of range
}

int set_throttle_m2(throttle_speed_t thro){
    if (thro < 2048){
        new_throttle_m2 = thro;
        update_motor_throttle_2 = 1;
        return 0; 
    }

    return 1; // out of range
}

int set_throttle_m3(throttle_speed_t thro){
    if (thro < 2048){
        new_throttle_m3 = thro;
        update_motor_throttle_3 = 3;
        return 0; 
    }

    return 1; // out of range
}

int set_throttle_m4(throttle_speed_t thro){
    if (thro < 2048){
        new_throttle_m4 = thro;
        update_motor_throttle_4 = 1;
        return 0; 
    }

    return 1; // out of range
}

throttle_speed_t get_throttle_m1(void){
    return m1.throttle.throttle;
}

throttle_speed_t get_throttle_m2(void){
    return m2.throttle.throttle;
}

throttle_speed_t get_throttle_m3(void){
    return m3.throttle.throttle;
}

throttle_speed_t get_throttle_m4(void){
    return m4.throttle.throttle;
}

// Error checking for throttle done in set_throttle function
static void send_throttle(motor_t *m, throttle_speed_t thro){
    m->throttle.throttle = thro; 
}

// ==================================
// Still in progess -- INCOMPLETE
// ==================================
static void send_command(motor_t *m, command_t cmd){
    switch(cmd){
        case DSHOT_MOTOR_OFF :
            send_throttle(&(*m), 0);
            return;
        case DSHOT_REVERSE_SPIN : 
            send_throttle(&(*m), 0);
            m->throttle.telemetry_req = 1;
            
            for (int i = 0; i < 1600000; i++){
                ESP_ERROR_CHECK(rmt_transmit(m->esc_chan, m->dshot_encoder, &(m->throttle), sizeof(m->throttle), &(m->tx_config)));
            } 
            
            send_throttle(&(*m), DSHOT_REVERSE_SPIN);
            
            for (int i = 0; i < 6; i++){
                ESP_ERROR_CHECK(rmt_transmit(m->esc_chan, m->dshot_encoder, &(m->throttle), sizeof(m->throttle), &(m->tx_config)));
            }
            return;
        default:
            // COMMAND NOT SUPPORTED
            return;
    }
}
// ==================================

static void motor_manager(void * pvParameters){
    while (1){
        ESP_ERROR_CHECK(rmt_transmit(m1.esc_chan, m1.dshot_encoder, &(m1.throttle), sizeof(m1.throttle), &(m1.tx_config)));
        ESP_ERROR_CHECK(rmt_transmit(m2.esc_chan, m2.dshot_encoder, &(m2.throttle), sizeof(m2.throttle), &(m2.tx_config)));
        ESP_ERROR_CHECK(rmt_transmit(m3.esc_chan, m3.dshot_encoder, &(m3.throttle), sizeof(m3.throttle), &(m3.tx_config)));
        ESP_ERROR_CHECK(rmt_transmit(m4.esc_chan, m4.dshot_encoder, &(m4.throttle), sizeof(m4.throttle), &(m4.tx_config)));
        
        if (update_motor_throttle_1){
            SPECIAL_COMMAND_CHECK(&m1, new_throttle_m1);
            update_motor_throttle_1 = 0;
        }
        if (update_motor_throttle_2){
            SPECIAL_COMMAND_CHECK(&m2, new_throttle_m2);
            update_motor_throttle_2 = 0;
        }
        if (update_motor_throttle_3){
            SPECIAL_COMMAND_CHECK(&m3, new_throttle_m3);
            update_motor_throttle_3 = 0;
        }
        if (update_motor_throttle_4){
            SPECIAL_COMMAND_CHECK(&m4, new_throttle_m4);
            update_motor_throttle_4 = 0;
        }
    }
}


/*
static void motor_manager_1(void * pvParameters){
    while (1){
        ESP_ERROR_CHECK(rmt_transmit(m1.esc_chan, m1.dshot_encoder, &(m1.throttle), sizeof(m1.throttle), &(m1.tx_config)));
        
        if (update_motor_throttle_1){
            SPECIAL_COMMAND_CHECK(&m1, new_throttle_m1);
            update_motor_throttle_1 = 0;
        }
    }
}

static void motor_manager_2(void * pvParameters){
    while (1){
        ESP_ERROR_CHECK(rmt_transmit(m2.esc_chan, m2.dshot_encoder, &(m2.throttle), sizeof(m2.throttle), &(m2.tx_config)));
        
        if (update_motor_throttle_2){
            SPECIAL_COMMAND_CHECK(&m2, new_throttle_m2);
            update_motor_throttle_2 = 0;
        }
    }
}

static void motor_manager_3(void * pvParameters){
    while (1){
        ESP_ERROR_CHECK(rmt_transmit(m3.esc_chan, m3.dshot_encoder, &(m3.throttle), sizeof(m3.throttle), &(m3.tx_config)));
        
        if (update_motor_throttle_3){
            SPECIAL_COMMAND_CHECK(&m3, new_throttle_m3);
            update_motor_throttle_3 = 0;
        }
    }
}

static void motor_manager_4(void * pvParameters){
    while (1){
        ESP_ERROR_CHECK(rmt_transmit(m4.esc_chan, m4.dshot_encoder, &(m4.throttle), sizeof(m4.throttle), &(m4.tx_config)));
        
        if (update_motor_throttle_4){
            SPECIAL_COMMAND_CHECK(&m4, new_throttle_m4);
            update_motor_throttle_4 = 0;
        }
    }
}
*/

//=====================================================================================================
// These functions initialize motor classes and sets up RMT channels for each motor.
// RMT is used to communicaten with ESCs which control motor.
// RMT will be sending DSHOT300 frames to the ESCs which will control the motors.
//=====================================================================================================
// Creats RMT Channel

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
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, esc_chan));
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
static void new_motor(motor_t *m){
    m->esc_chan = NULL;
    m->dshot_encoder = NULL;
    (m->tx_config).loop_count = 0;
    (m->throttle).throttle = 48;
    (m->throttle).telemetry_req = 0;     
}

// Create and connect RMT channels to motors
static void connect_rmt_channel_to_motor(motor_t *m, gpio_num_t gpio_num){
    // Create RMT TX Channel
    create_RMT_TX_channel(&(m->esc_chan), gpio_num);
    
    // Install Dshot ESC encoder
    install_dshot_esc_encoder(&(m->dshot_encoder));
     
    // Enable RMT TX Channel
    ESP_ERROR_CHECK(rmt_enable(m->esc_chan));
}

//=====================================================================================================



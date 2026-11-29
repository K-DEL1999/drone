#include "HC_S04_header.h"

static void hc_s04_callback(void *data);
static void HC_S04_sensor_manager(void *pvParameters);

typedef struct {
    gptimer_handle_t gptimer;
    gpio_num_t echo_gpio;
    QueueHandle_t msg_queue;
    uint64_t start_time;
} gpio_callback_data_t;

#define SENSOR_STACK_SIZE 2048
void init_HC_S04(gptimer_handle_t *gp, uss_pins_t *p, QueueHandle_t msg_queue){    
    gpio_config_t trig_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << p->trig,
    };
    gpio_config(&trig_conf);
    gpio_set_level(p->trig, 0);

    gpio_config_t echo_conf = {
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_ANYEDGE, // capture signal on both edge
        .pull_up_en = true, // pull up internally
        .pin_bit_mask = 1ULL << p->echo,
    };
    gpio_config(&echo_conf);

    gpio_install_isr_service(ESP_INTR_FLAG_IRAM);

    gpio_callback_data_t *callback_data = (gpio_callback_data_t *)pvPortMalloc(sizeof(gpio_callback_data_t)); 
    *callback_data = (gpio_callback_data_t){
        .gptimer = *gp,
        .echo_gpio = p->echo,
        .msg_queue = msg_queue  
    };
    gpio_isr_handler_add(p->echo, hc_s04_callback, callback_data);

    xTaskCreate(HC_S04_sensor_manager, "HC_S04_Task", SENSOR_STACK_SIZE, (void *)&(p->trig), 5, NULL);
}

static void IRAM_ATTR hc_s04_callback(void *data){
    gpio_callback_data_t *callback_data = (gpio_callback_data_t *)data;
    uint64_t current = 0;

    gptimer_get_raw_count(callback_data->gptimer, &current);

    if (gpio_get_level(callback_data->echo_gpio)){
        callback_data->start_time = current; 
    }
    else {
        uint64_t duration = current - callback_data->start_time;
        
        // passes pointer but queue stores a copy not actual pointer
        xQueueSendFromISR(callback_data->msg_queue, &duration, 0);     
    }      
}

static void HC_S04_sensor_manager(void * pvParameters){
    gpio_num_t trig = *((gpio_num_t *)pvParameters);

    while (1){
        gpio_set_level(trig, 1);
        esp_rom_delay_us(10);
        gpio_set_level(trig, 0);
        
        vTaskDelay(pdMS_TO_TICKS(50));
    }
} 



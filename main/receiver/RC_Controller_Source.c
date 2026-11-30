#include "RC_Controller_Header.h"
#include <stdio.h>

#define DATA_SIZE PAYLOAD_BYTES
#define RECEIVER_STACK_SIZE 4096

static void reciever_manager(void * pvParameters);

void init_reciever(QueueHandle_t msg_queue){
    configure_transceiver(); 
    
    BaseType_t ret = xTaskCreate(reciever_manager, "Receiver_Task", RECEIVER_STACK_SIZE, (void *)msg_queue, 5, NULL);
    printf("xTaskCreate returned: %d\n", ret);
}

static void reciever_manager(void * pvParameters){    
    unsigned char data[DATA_SIZE];
    //or
    /*
        unsigned char * data = (unsigned char *)pvPortMalloc(DATA_SIZE*sizeof(unsigned char));
        unsigned char * data = pvPortMalloc(DATA_SIZE*sizeof(unsigned char));
    */
    uint16_t user_val;
    QueueHandle_t msg_queue = (QueueHandle_t)pvParameters;
    
    while (1){
        nrf_read(data);
        user_val = (uint16_t)(((data[2] >> 4) * 10) + (data[2] & 0x0F));
        
        xQueueSend(msg_queue, &user_val, 0); 
        vTaskDelay(pdMS_TO_TICKS(100));
    } 
}   



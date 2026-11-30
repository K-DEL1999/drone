#ifndef RC_CONTROLLER_HEADER_H
#define RC_CONTROLLER_HEADER_H

#include "nRF24L01_PLUS_driver/nRF24L01_PLUS_Header.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

void init_reciever(QueueHandle_t msg_queue);

#endif /* RC_CONTROLLER_HEADER_H 
*/

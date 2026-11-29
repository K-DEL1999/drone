#include "RC_Controller_Header.h"
#include <stdio.h>

static unsigned char data[DATA_SIZE];

void init_rc_controller(void){
    configure_transceiver(); 
}

unsigned char * get_data(void){
    nrf_read(data);
    return data;
}


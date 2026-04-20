#include "drone_header.h"
#include <stdio.h>

// TL 1
// BL 2
// BR 3
// TR 4

#define MOTOR_PIN_1 4
#define MOTOR_PIN_2 5
#define MOTOR_PIN_3 6
#define MOTOR_PIN_4 7

#define SPEED_MAX(a,b) ((a > b) ? a : b )
#define SPEED_MIN(a,b) ((a < b) ? a : b )

#define HOVER_THROTTLE 800
#define MAX_THROTTLE 2000 
static const throttle_speed_t thresholds[6] = {
    HOVER_THROTTLE,
    MAX_THROTTLE-1000,
    MAX_THROTTLE-800,
    MAX_THROTTLE-600,
    MAX_THROTTLE-400,
    MAX_THROTTLE-200
};

void update_vertical(unsigned char data);
throttle_speed_t adjust_throttle(unsigned char d, throttle_speed_t s);

void app_main(void){

    init_rc_controller();
    start_motors(MOTOR_PIN_1, MOTOR_PIN_2, MOTOR_PIN_3, MOTOR_PIN_4);
    
    printf("Test Started\n");
    test_motors();
    printf("Test Finsihed\n");
   
    unsigned char * data;

    while (1){
        data = get_data();
        
        printf("x1: %d\ty1: %d\ty2: %d\n", *(data+0), *(data+1), *(data+2));

        // x1 0-5 (left)    6 (still) 7-12 (right)
        // y1 0-5 (forward) 6 (still) 7-12 (backward)
        // y2 0-5 (up)      6 (still) 7-12 (down)
        
        //update_horizontal_x(data[0]);
        //update_horizontal_y(data[1]);
        update_vertical(data[2]);
    }
}

void update_vertical(unsigned char data){
    set_throttle_m1(adjust_throttle(data, get_throttle_m1()));          
    set_throttle_m2(adjust_throttle(data, get_throttle_m2()));          
    set_throttle_m3(adjust_throttle(data, get_throttle_m3()));          
    set_throttle_m4(adjust_throttle(data, get_throttle_m4()));          
}

throttle_speed_t adjust_throttle(unsigned char d, throttle_speed_t s){
    int adjuster = 6 - d;
    if (s != thresholds[d]){
        s = ( (adjuster <= 0) ? SPEED_MAX((2000-thresholds[d]), (s-(adjuster*25))) : SPEED_MIN(thresholds[d], (s+(adjuster*25))) );
    }

    return s;
}

   


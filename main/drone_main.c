#include "drone_header.h"
#include <stdio.h>
#define STACK_SIZE 2048

// TL 1
// BL 2
// BR 3
// TR 4

#define MOTOR_PIN_1 4
#define MOTOR_PIN_2 5
#define MOTOR_PIN_3 6
#define MOTOR_PIN_4 7

#define HOVER_THROTTLE 120
#define MAX_THROTTLE 180
static volatile throttle_speed_t s1 = HOVER_THROTTLE;
static volatile throttle_speed_t s2 = HOVER_THROTTLE;
static volatile throttle_speed_t s3 = HOVER_THROTTLE;
static volatile throttle_speed_t s4 = HOVER_THROTTLE;

static const throttle_speed_t speed_thresholds[13] = {60,70,80,90,100,110,120,130,140,150,160,170,180};
static const unsigned char accelerations[13] = {6,5,4,3,2,1,6,1,2,3,4,5,6};

static unsigned new_data[3];
static unsigned current_data[3] = {HOVER_THROTTLE, HOVER_THROTTLE, HOVER_THROTTLE};
static volatile int data_ready_for_read;

#define update_vert_target_throttle() \
    current_data[0] = new_data[0]; \
    current_data[1] = new_data[1]; \
    current_data[2] = new_data[2]; 

#define update_throttles() \
    set_throttle_m1(s1); \
    set_throttle_m2(s2); \
    set_throttle_m3(s3); \
    set_throttle_m4(s4);  
    

static void start_data_fetching(void * pvParameters);
static inline void update_vertical(unsigned char data); // inline offers the same performance as a macro but ensures type safety
static inline void adjust_throttle(unsigned char d, int vert_or_hori);

void app_main(void){

    init_rc_controller();

    TaskHandle_t xHandle_0 = NULL;
    xTaskCreate(start_data_fetching, "Receive_Data_Task", STACK_SIZE, NULL, tskIDLE_PRIORITY+1, &xHandle_0);

    start_motors(MOTOR_PIN_1, MOTOR_PIN_2, MOTOR_PIN_3, MOTOR_PIN_4); 
 
    printf("Test Started\n");
    test_motors();
    printf("Test Finsihed\n");

    while (1){
        if (data_ready_for_read){
            //update_horizontal_x(data[0]);
            //update_horizontal_y(data[1]);
        
            update_vert_target_throttle();
            data_ready_for_read = 0;
        }
        
        update_vertical(current_data[2]);

        update_throttles();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static inline void update_vertical(unsigned char data){
    adjust_throttle(data, 1);          
}

static inline void adjust_throttle(unsigned char d, int vert_or_hori){
    if (vert_or_hori){
        d = 12 - d;
        
        // eliminate oscillation -- hovers around value but never truly reaches it 

        if (s1 != speed_thresholds[d]){
            s1 = (s1 > speed_thresholds[d]) ? s1 - accelerations[d]*1 : s1 + accelerations[d]*1;
        }
        if (s2 != speed_thresholds[d]){
            s2 = (s2 > speed_thresholds[d]) ? s2 - accelerations[d]*1 : s2 + accelerations[d]*1;
        }  
        if (s3 != speed_thresholds[d]){
            s3 = (s3 > speed_thresholds[d]) ? s3 - accelerations[d]*1 : s3 + accelerations[d]*1;
        }
        if (s4 != speed_thresholds[d]){
            s4 = (s4 > speed_thresholds[d]) ? s4 - accelerations[d]*1 : s4 + accelerations[d]*1;
        }   
        
    }
    else {
    
    }
}

static void start_data_fetching(void * pvParameters){
    
    // Needed for critical section
    // https://stackoverflow.com/questions/75763410/trouble-with-portenter-critical-vtasksuspendall-in-esp32

    unsigned char * array;    

    
    while (1){
        array = get_data();
 
        new_data[0] = *(array+0);
        new_data[1] = *(array+1);
        new_data[2] = *(array+2);
        
        data_ready_for_read = 1;
        while (data_ready_for_read);        
    
        //printf("x1: %d\ty1: %d\ty2: %d\n", *(array+0), *(array+1), *(array+2));

        // x1 0-5 (left)    6 (still) 7-12 (right)
        // y1 0-5 (forward) 6 (still) 7-12 (backward)
        // y2 0-5 (up)      6 (still) 7-12 (down)
    } 
}   


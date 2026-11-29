#include "pid_header.h"

/*
incremental PID controller

u(k) = K_P(error - prev_error) + K_I(error*dt) + K_D(error - 2*prev_error + prev_prev_error)/dt
*/

/* 
A reading is made about every 60 ms so there are 1/0.06 = 16.66... measurements per second.
Therefore we dont want a reading to take more than about 0.06 rounded up which is about 0.10f
*/
#define MAX_DT 0.10f 
#define REFERENCE_HEIGHT_CM 150.0f

#define K_P 1.0f 
#define K_I 0.1f
#define K_D 0.01f

extern uint32_t resolution_hz;

float get_altitude_PID_adjustments(gptimer_handle_t gptimer, uint64_t altitude_val){
    static uint64_t prev_time;
    static float prev_error;
    static float prev_prev_error;

    float altitude_cm = altitude_val / 58.0f;
    float error = REFERENCE_HEIGHT_CM - altitude_cm;
    float delta_p, delta_i, delta_d, dt;
    uint64_t current;

    if (gptimer_get_raw_count(gptimer, &current) != 0 ){
        return 0.0f;
    }
    
    dt = ((current - prev_time) / (float)resolution_hz);

    if (prev_time == 0 || current <= prev_time || dt > MAX_DT){
        prev_prev_error = error;
        prev_error = error;
        prev_time = current;

        return 0.0f;
    }
    
    delta_p = K_P * (error - prev_error);

    delta_i = K_I * error * dt;

    delta_d = K_D * (error - 2.0f*prev_error + prev_prev_error) / dt;

    prev_prev_error = prev_error; 
    prev_error = error;
    prev_time = current;

    return delta_p + delta_i + delta_d;
}

#ifndef ALTITUDE_PID_HEADER_H
#define ALTITUDE_PID_HEADER_H

#include "driver/gptimer.h"

float get_altitude_PID_adjustments(gptimer_handle_t gptimer, uint64_t altitude_val);

#endif /*ALTITUDE_PID_HEADER_H*/

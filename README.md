QuadCopter

Project is still in progress but please feel free to look over the code.

## Project Structure

### drone
- **drone_source.c**: current empty
- **drone_main.c**: currently contains some experimental functions
- **drone_header.c**: contains 2 include - motors and receiver

### motors
- **motor_control_source.c**: motor initialization function, motor setting and getting function definitions
- **motor_header.h**: motor setting and getting function declarations

### dshot
- **dshot_esc_encoder.c**: source from ESP-IDF (**I DID NOT WRITE THIS**)
- **dshot_esc_encoder.c**: header from ESP_IDF (**I DID NOT WRITE THIS**)

## receiver
**same library from RC controller repository**

## Provided Functions

### motors
```c
// Start the motors before using them -- you shuld heat a start up beep!
void start_motors(gpio_num_t gpio_num_1, gpio_num_t gpio_num_2, gpio_num_t gpio_num_3, gpio_num_t gpio_num_4);

// Set motor throttle values --- both commands and throttle
int set_throttle_m1(throttle_speed_t thro);
int set_throttle_m2(throttle_speed_t thro);
int set_throttle_m3(throttle_speed_t thro);
int set_throttle_m4(throttle_speed_t thro);

// Get motor throttle values
throttle_speed_t get_throttle_m1(void);
throttle_speed_t get_throttle_m2(void);
throttle_speed_t get_throttle_m3(void);
throttle_speed_t get_throttle_m4(void);

// Check motor functionality -- increases throttle then decreases and maintains
void test_motors(void);
```

### receiver

```c
void init_rc_controller(void);
unsigned char * get_data(void);
```

## Current Status

I am currently handling scheduling on the drone and am integrating the WT901B high-Precision Accelerometer + Gyroscope + Angle + Magnetometer with Kalman Filtering, Three-axis MPU9250 AHRS IMU (IIC/TTL, 200Hz). These update will be coming soon!

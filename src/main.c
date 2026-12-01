#include "uart.h"
#include "timer.h"
#include "control.h"
#include "ik.h"

#include "quaternionops.h"

#define SCL_PIN   GPIO_PG12
#define SDA_PIN   GPIO_PG13

void uart_reinit_custom(int, int, gpio_id_t, gpio_id_t, unsigned int);


void main(void) {

    
    uart_init();
    uart_reinit_custom(0, 500000, GPIO_PB8, GPIO_PB9, GPIO_FN_ALT6);
    timer_init();

    init_control();

    // quat_t position = {0, 22, 15.5, 10};
    // quat_t wrist_orientation = {1, 0, 0, 0};

    // joint_angles_t joint_angles_array[2] = {0};
    // ik_calculate_joint_angles(position, wrist_orientation, 0, joint_angles_array);

    // print_joint_angles(joint_angles_array[0], 0);
    // print_joint_angles(joint_angles_array[1], 1);

    while (1)
    {   
        control_loop();
        control_publish_sensors();
    }
    
}
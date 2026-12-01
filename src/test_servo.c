#include "uart.h"
#include "printf.h"
#include "gpio.h"
#include "timer.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "feetech.h"
#include "quaternionops.h"
#include "ik.h"
#include "so101.h"

void uart_reinit_custom(int uart_id, int baud, gpio_id_t tx, gpio_id_t rx, unsigned int gpio_fn);

// mango_abort LED, reused as a clamp indicator:
// lights when IK asked for a joint outside its limits and clamp_pose pulled it back.
static const gpio_id_t led = GPIO_PD18;

void main(void) {
    gpio_init();
    gpio_set_output(led);
    gpio_write(led, 0);

    so101_init();
    timer_delay_ms(1000);

    //quat_t position = {0, 15.0f, 15.4f,  8.3f};   // T2
    //quat_t position = {0, 14.8f,  8.1f,  7.8f};   // T1
    //quat_t position = {0,  5.9f, 15.1f, 13.8f};   // T3
    quat_t position = {0, 0, 7.0f,  20.0f};   // T4

    quat_t wrist_quat = {0.7071f, 0.0f, 0.7071f, 0.0f};

    joint_angles_t joint_angles_array[2] = {0};
    ik_calculate_joint_angles(position, wrist_quat, 0, joint_angles_array);

    uint16_t out_servo_command[6];
    pick_ik_solution(joint_angles_array, out_servo_command);

    // clamp + LED indicator
    uint16_t before[6];
    for (int i = 0; i < 6; i++) before[i] = out_servo_command[i];

    clamp_pose(out_servo_command);

    bool clamped = false;
    for (int i = 0; i < 5; i++) {
        if (out_servo_command[i] != before[i]) { clamped = true; break; }
    }
    gpio_write(led, clamped);

    for (int step = 0; step < 200; step++) {
        uint16_t buf[6];
        move_safely(get_current_pos(), out_servo_command, buf);
        send_positions(buf, 5);
        uint16_t *cp = get_current_pos();
        for (int i = 0; i < 5; i++) cp[i] = buf[i];
        timer_delay_ms(20);
    }
}


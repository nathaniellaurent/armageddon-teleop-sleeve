#ifndef SO101_H
#define SO101_H


#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
 

typedef enum {

    J1_SHOULDER = 0,
    J2_SHOULDER_LIFT = 1,
    J3_ELBOW_FLEX = 2,
    J4_WRIST_FLEX = 3,
    J5_WRIST_ROLL = 4,
    J6_GRIPPER = 5

} so101_joint_index_t;



typedef struct {
    float joint[6];
    bool  status;
} joint_angles_t;
 
void     so101_init(void);
void     so101_torque_on(void);
void     so101_torque_off(void);
void     so101_go_home(void);
void     so101_update(uint16_t targets[6]);
void     move_safely(uint16_t current[6], uint16_t targets[6], uint16_t out[6]);
bool     clamp_pose(uint16_t targets[6]);
uint16_t angles_to_ticks(int joint, float angle_rad);   
uint16_t* get_current_pos(void);

bool pick_ik_solution(joint_angles_t solutions[4], uint16_t* best_out);

void send_positions(uint16_t pos[], size_t n);


void print_joint_angles(joint_angles_t joint_angles, int idx);

void print_servo_ticks(uint16_t input[6], int idx );



#endif
 
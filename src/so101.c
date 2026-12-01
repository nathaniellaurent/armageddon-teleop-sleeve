// upper level (calls feetech.c to actually move joints) but this is what IK sends values to first

//converts the degrees or floats into servo motor numbers

#include "so101.h"
#include "feetech.h"
#include "timer.h"
#include <stdbool.h>
#include "ik.h"
#include "math.h"
#include "printf.h"


#define DEFAULT_SPEED 1000
#define DEFAULT_ACCEL  75
#define MAX_MOTOR_TICK 50
#define TICKS_PER_RAD  651.9f // 4096/2pi 

typedef struct {
    uint16_t min;
    uint16_t max;
    uint16_t neutral;
} JointLimit;

// got manually from sweeping through with encoder

typedef struct { 
    uint16_t zero_tick; 
    int direction; 
} JointMapping;

static const JointLimit Limits[6] = {
    {1300, 3100, 2200},   
    {2000, 4000, 3000},   
    {2300, 3800, 2300},   
    {1000, 2200, 1600},   
    {950, 2700, 2000}, 
    {80, 1550, 500}    
};

static const JointMapping Mapping[6] = {
    {3224, -1},
    {3800, -1},
    {2300,  -1},
    {1000,  1},           
    {2000,  1},
    {500,  1}
};

 
static uint16_t current_pos[6];
 
uint16_t angles_to_ticks(int joint, float angle_rad) {

    float t = Mapping[joint].zero_tick + Mapping[joint].direction * angle_rad * TICKS_PER_RAD;
    if (t < 0.0f) {
        t = 0.0f;
    }
    if (t > 4095.0f) {
        t = 4095.0f;
    }

    // uint16_t ticks = (uint16_t)(t + 0.5f);

    // printf("angles_to_ticks: joint=%d, angle_rad=%f -> raw=%f, ticks=%d\n",
    //        joint, angle_rad, t, ticks);

    return (int)(t + 0.5f);
}


static bool needs_clamping(uint16_t pos[6]) {
    for (int i = 0; i < 6; i++) {          
        if (pos[i] < Limits[i].min || pos[i] > Limits[i].max) {
            return true;
        }
    }
    return false;
}

bool clamp_pose(uint16_t targets[6]) {    
    bool clamped = false;
    for (int i = 0; i < 6; i++) {
        if (targets[i] < Limits[i].min) { targets[i] = Limits[i].min; clamped = true; }
        if (targets[i] > Limits[i].max) { targets[i] = Limits[i].max; clamped = true; }
    }
    return clamped;
}

 static int total_distance(uint16_t a[6], uint16_t b[6]) {
    int dist = 0;
    for (int i = 0; i < 6; i++) {
        dist += abs_int((int)a[i] - (int)b[i]);
    }
    return dist;
}

uint16_t* get_current_pos(void) {
    return current_pos;
}

 bool pick_ik_solution(joint_angles_t solutions[4], uint16_t* best) {

    uint16_t ticks[4][6];
    bool valid[4];

    for (int s = 0; s < 4; s++) {
        valid[s] = solutions[s].status;
        if (valid[s]) {
            for (int i = 0; i < 6; i++) {
                ticks[s][i] = (uint16_t)angles_to_ticks(i, solutions[s].joint[i]);
            }
        }
    }

    // dont pick clamped one (if any unclamped exists)
    bool any_unclamped = false;
    for (int s = 0; s < 4; s++) {
        if (valid[s] && !needs_clamping(ticks[s])) {
            any_unclamped = true;
            break;
        }
    }

    //shortest distance
    int best_idx = -1;
    int best_dist = 0;
    for (int s = 0; s < 4; s++) {
        if (!valid[s]) continue;
        if (any_unclamped && needs_clamping(ticks[s])) continue;

        int dist = total_distance(ticks[s], current_pos);
        if (best_idx < 0 || dist < best_dist) {
            best_idx = s;
            best_dist = dist;
        }
    }

    if (best_idx < 0) {
        return false;
    }

    for (int i = 0; i < 6; i++) {
        best[i] = ticks[best_idx][i];
    }

    printf("Index chosen: %d\n", best_idx);
    return true;
}


 static void moving_limit(uint16_t current[6], uint16_t targets[6], uint16_t buf[6]) {
    for (int i = 0; i < 6; i++) {
        int delta = (int)targets[i] - (int)current[i];
        if (delta > MAX_MOTOR_TICK){
            delta = MAX_MOTOR_TICK;
        }  
        if (delta < -MAX_MOTOR_TICK) {
            delta = -MAX_MOTOR_TICK;
        }
        buf[i] = (uint16_t)((int)current[i] + delta);
    }
}

 
void move_safely(uint16_t current[6], uint16_t targets[6], uint16_t buf[6]) {
    uint16_t clamped[6];
    for (int i = 0; i < 6; i++) {
        clamped[i] = targets[i];
    }
    clamp_pose(clamped);
    moving_limit(current, clamped, buf);
}


void send_positions(uint16_t pos[], size_t n) {
    uint8_t ids[6];
    uint8_t accel[6];
    uint16_t speed[6];
    for (int i = 0; i < n; i++) {
        ids[i] = i + 1;
        accel[i] = DEFAULT_ACCEL;
        speed[i] = DEFAULT_SPEED;
    }

    write_sync_motor(ids, accel, pos, speed, n);
}

 
void so101_torque_on(void) {
    for (int i = 0; i < 6; i++) {
        set_torque(i+1, true);
    }
}
 
void so101_torque_off(void) {
    for (int i = 0; i < 6; i++) {
        set_torque(i+1, false);
    }
}
 
void so101_init(void) {
    sts_motor_init();
    for (int i = 0; i < 6; i++) {
    uint16_t p;
    if (read_position(i + 1, &p)) {
        current_pos[i] = p;
    } else {
        current_pos[i] = Limits[i].neutral;  // fallback only
    }
}
    so101_torque_on();
    timer_delay_ms(500);
}

void print_joint_angles(joint_angles_t joint_angles, int idx){
    printf("--- Joint Angles (idx %d) ---\n", idx);
    printf("J1_SHOULDER       : %f\n", joint_angles.joint[J1_SHOULDER]);
    printf("J2_SHOULDER_LIFT  : %f\n", joint_angles.joint[J2_SHOULDER_LIFT]);
    printf("J3_ELBOW_FLEX     : %f\n", joint_angles.joint[J3_ELBOW_FLEX]);
    printf("J4_WRIST_FLEX     : %f\n", joint_angles.joint[J4_WRIST_FLEX]);
    printf("J5_WRIST_ROLL     : %f\n", joint_angles.joint[J5_WRIST_ROLL]);
    printf("J6_GRIPPER        : %f\n", joint_angles.joint[J6_GRIPPER]);
    printf("STATUS            : %d\n", joint_angles.status);
}

void print_servo_ticks(uint16_t input[6], int idx ){

    printf("--- Servo Ticks (idx %d) ---\n", idx);
    printf("J1_SHOULDER       : %4d\n", input[0]);
    printf("J2_SHOULDER_LIFT  : %4d\n", input[1]);
    printf("J3_ELBOW_FLEX     : %4d\n", input[2]);
    printf("J4_WRIST_FLEX     : %4d\n", input[3]);
    printf("J5_WRIST_ROLL     : %4d\n", input[4]);
    printf("J6_GRIPPER        : %4d\n", input[5]);
}
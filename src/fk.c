#include "quaternionops.h"
#include "math.h"

#define UPPER_ARM_LEN_CM 31
#define LOWER_ARM_LEN_CM 27

static quat_t cal_quat_shoulder = {0, 0, 0, 0};
static quat_t cal_quat_wrist = {0, 0, 0, 0};
static int cal_pot = 0;

static float pot_value_to_deg = 180.0f/976.0f;


static quat_t upper_arm = {0, UPPER_ARM_LEN_CM, 0, 0};
static quat_t lower_arm = {0, LOWER_ARM_LEN_CM, 0, 0};

void fk_calibrate(quat_t real_quat_shoulder, quat_t real_quat_wrist, int pot_value){
    cal_quat_shoulder = quat_inverse(real_quat_shoulder);  
    cal_quat_wrist    = quat_inverse(real_quat_wrist);
    cal_pot = -pot_value;
}

static quat_t q_align = {0.70710678f, 0, 0, -0.70710678f};

quat_t fk_generate_calibrated_shoulder(quat_t real_quat_shoulder){
    quat_t rel = quat_multiply(real_quat_shoulder, cal_quat_shoulder);
    return quat_multiply(quat_multiply(q_align, rel), quat_inverse(q_align));
}

quat_t fk_generate_calibrated_wrist(quat_t real_quat_wrist){
    quat_t rel = quat_multiply(real_quat_wrist, cal_quat_wrist);
    return quat_multiply(quat_multiply(q_align, rel), quat_inverse(q_align));
}

float fk_generate_calibrated_pot(int pot_value){

    float calibrated = pot_value + cal_pot;
    return deg2rad(pot_value_to_deg*calibrated);
}

quat_t fk_calculate_elbow_pos(quat_t quat_shoulder){

    quat_t elbow_pos = quat_rotate_vector(quat_shoulder, upper_arm);
    return elbow_pos;
}

quat_t fk_calculate_end_pose(quat_t quat_shoulder, quat_t quat_elbow, quat_t quat_wrist){
    quat_t elbow_pos    = quat_rotate_vector(quat_shoulder, upper_arm);
    quat_t quat_forearm = quat_multiply(quat_shoulder, quat_elbow);  
    quat_t wrist_pos    = quat_add(elbow_pos, quat_rotate_vector(quat_forearm, lower_arm));
    return wrist_pos;
}

quat_t fk_calculate_wrist_orientation(quat_t quat_shoulder, quat_t quat_elbow, quat_t quat_wrist){
    quat_t quat_forearm = quat_multiply(quat_shoulder, quat_elbow);
    
    quat_t wrist_orientation = quat_multiply(quat_conjugate(quat_forearm), quat_wrist);
    return wrist_orientation;
}

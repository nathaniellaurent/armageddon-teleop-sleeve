//all measurments in cm
#include "quaternionops.h"
#include "so101.h"
#include "math.h"
#include "stdbool.h"

static const float d = 3.2;
static const float h = 7.0;
static const float L2 = 11.5;
static const float L3 = 13.8;

static const float FOREARM_PITCH_SIGN = -1.0f;
static const float FOREARM_YAW_SIGN   = 1.0f;

typedef struct { float roll, flex; } wrist_t;

static quat_t quat_axis_z(float a) {
    return (quat_t){ cosf(0.5f*a), 0.0f, 0.0f, sinf(0.5f*a) };
}

static quat_t quat_axis_y(float a) {
    return (quat_t){ cosf(0.5f*a), 0.0f, sinf(0.5f*a), 0.0f };
}

static quat_t forearm_orientation(float q1, float q2, float q3) {
    quat_t yaw   = quat_axis_z(FOREARM_YAW_SIGN * q1);
    quat_t pitch = quat_axis_y(FOREARM_PITCH_SIGN * (q2 + q3));
    return quat_multiply(yaw, pitch);
}

static wrist_t wrist_roll_flex(quat_t q, float* last_roll) {

    q = quat_normalize(q);
    if (q.w < 0.0f) {
        q.w = -q.w;
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
    }

    float roll;
    float twist_mag = sqrtf(q.w*q.w + q.x*q.x);

    if (twist_mag < 1e-4f) {
        roll = *last_roll;
    } else {
        roll = 2.0f * fast_atan2(q.x, q.w);
        if (roll >   _PI) roll -= 2.0f * _PI;
        if (roll <= -_PI) roll += 2.0f * _PI;

        *last_roll = roll;
    }

    quat_t twist = quat_normalize((quat_t){ q.w, q.x, 0.0f, 0.0f });

    quat_t s = quat_multiply(q, quat_conjugate(twist));
    if (s.w < 0.0f) {
        s.w = -s.w;
        s.x = -s.x;
        s.y = -s.y;
        s.z = -s.z;
    }

    float nv = sqrtf(s.x*s.x + s.y*s.y + s.z*s.z);
    float k  = (nv < 1e-7f) ? 2.0f : 2.0f * fast_atan2(nv, s.w) / nv;
    return (wrist_t){ roll, s.y * k };
}

bool ik_calculate_joint_angles(quat_t end_effector_pos, quat_t wrist_quat, float gripper_rad, joint_angles_t* joint_angles_out_array){

    float x = end_effector_pos.x;
    float y = end_effector_pos.y;
    float z = end_effector_pos.z;

    float q1 = fast_atan2(y, x);
    float r = sqrtf(x*x + y*y);

    float q1_flip = q1 + _PI;
    if (q1_flip > _PI) q1_flip -= 2.0f * _PI;

    float delta_z = z - h;

    wrist_quat = quat_normalize(wrist_quat);

    static float last_roll[4] = {0};

    bool any_valid = false;

    float delta_r_arr[2] = { r - d, -r - d };
    float q1_arr[2]      = { q1, q1_flip };

    for (int b = 0; b < 2; b++) {

        float delta_r = delta_r_arr[b];

        float D = sqrtf(delta_r*delta_r + delta_z*delta_z);

        if(D < abs(L2 - L3) || D > L2 + L3){
            joint_angles_out_array[2*b].status     = false;
            joint_angles_out_array[2*b + 1].status = false;
            continue;
        }

        float cosq3 = (delta_r*delta_r + delta_z*delta_z - L2*L2 - L3*L3) / (2 * L2 * L3);
        if (cosq3 >  1.0f) cosq3 =  1.0f;
        if (cosq3 < -1.0f) cosq3 = -1.0f;

        float q3_pos = fast_acos(cosq3);
        float q3_neg = -fast_acos(cosq3);

        float q2_pos = fast_atan2(delta_z, delta_r) - fast_atan2(L3*sinf(q3_pos), L2 + L3*cosf(q3_pos));
        float q2_neg = fast_atan2(delta_z, delta_r) - fast_atan2(L3*sinf(q3_neg), L2 + L3*cosf(q3_neg));

        float q2_arr2[2] = { q2_pos, q2_neg };
        float q3_arr2[2] = { q3_pos, q3_neg };

        for (int e = 0; e < 2; e++) {
            int idx = 2*b + e;

            quat_t fore  = forearm_orientation(q1_arr[b], q2_arr2[e], q3_arr2[e]);
            quat_t q_rel = quat_multiply(quat_conjugate(fore), wrist_quat);

            wrist_t wrist = wrist_roll_flex(q_rel, &last_roll[idx]);

            joint_angles_out_array[idx].joint[J1_SHOULDER]      = q1_arr[b];
            joint_angles_out_array[idx].joint[J2_SHOULDER_LIFT] = q2_arr2[e];
            joint_angles_out_array[idx].joint[J3_ELBOW_FLEX]    = q3_arr2[e];
            joint_angles_out_array[idx].joint[J4_WRIST_FLEX]    = wrist.flex;
            joint_angles_out_array[idx].joint[J5_WRIST_ROLL]    = -wrist.roll;
            joint_angles_out_array[idx].joint[J6_GRIPPER]       = -gripper_rad;
            joint_angles_out_array[idx].status                  = true;
        }

        any_valid = true;
    }

    return any_valid;

}
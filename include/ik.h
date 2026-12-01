
//all measurments in cm
#include "quaternionops.h"
#include "so101.h"

static const float d = 3.2;
static const float h = 7.5;
static const float L2 = 11.0;
static const float L3 = 13.9;


bool ik_calculate_joint_angles(quat_t end_effector_pos, quat_t wrist_quat, float gripper_rad, joint_angles_t* joint_angles_out_array);

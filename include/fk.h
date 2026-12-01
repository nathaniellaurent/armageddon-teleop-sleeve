#ifndef _FK_H
#define _FK_H

#include "i2c.h"
#include "quaternionops.h"
#include <stdbool.h>

void fk_calibrate(quat_t quat_upper, quat_t quat_lower, int pot_value);

quat_t fk_generate_calibrated_shoulder(quat_t real_quat_shoulder);

quat_t fk_generate_calibrated_wrist(quat_t real_quat_wrist);

float fk_generate_calibrated_pot(int pot_value);


quat_t fk_calculate_end_pose(quat_t quat_shoulder, quat_t quat_elbow, quat_t quat_wrist);

quat_t fk_calculate_elbow_pos(quat_t quat_shoulder);

quat_t fk_calculate_wrist_orientation(quat_t quat_shoulder, quat_t quat_elbow, quat_t quat_wrist);


#endif
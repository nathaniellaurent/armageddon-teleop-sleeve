#ifndef QUATERNIONOPS_H
#define QUATERNIONOPS_H


#include <stdint.h>

// quaternion library to use for FK



typedef struct { float w, x, y, z; } quat_t;

 
quat_t quat_multiply(quat_t a, quat_t b);
quat_t quat_conjugate(quat_t q);
quat_t quat_inverse(quat_t q);
quat_t quat_from_potentiometer(float angle_rad, quat_t axis);
quat_t quat_add(quat_t a, quat_t b);
quat_t quat_rotate_vector(quat_t q, quat_t v);
quat_t quat_normalize(quat_t a);

void print_quat(quat_t a, uint8_t idx);
void print_pos(quat_t a, uint8_t idx);

#endif


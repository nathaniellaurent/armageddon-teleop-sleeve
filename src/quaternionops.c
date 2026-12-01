
#include "quaternionops.h"
#include <stdint.h>
#include "printf.h"

#include "math.h"

quat_t quat_multiply(quat_t a, quat_t b) {

    quat_t quat = {a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z, 
                a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y, 
                a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x, 
                a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w};
    return quat;
}


quat_t quat_conjugate(quat_t q) {
    return (quat_t){q.w, -q.x, -q.y, -q.z};
}

quat_t quat_inverse(quat_t q) {
    return quat_conjugate(q);
}

quat_t quat_from_potentiometer(float angle_rad, quat_t axis){
    float s = sinf(angle_rad / 2.0f);
    return quat_normalize((quat_t){cosf(angle_rad / 2.0f), axis.x*s, axis.y*s, axis.z*s});
}

quat_t quat_rotate_vector(quat_t q, quat_t v) {

    quat_t quat = quat_multiply(quat_multiply(q,v), quat_conjugate(q));
    return quat;
}

quat_t quat_add(quat_t a, quat_t b) {
    return (quat_t){0, a.x + b.x, a.y + b.y, a.z + b.z};
}

quat_t quat_normalize(quat_t a) {
    float mag = sqrtf(a.w*a.w + a.x*a.x + a.y*a.y + a.z*a.z);
    if (mag < 1e-9f) {
        return (quat_t){1.0f, 0.0f, 0.0f, 0.0f};
    }
    return (quat_t){a.w/mag, a.x/mag, a.y/mag, a.z/mag};
}



void print_quat(quat_t a, uint8_t idx){

    printf("--- Quat (idx %d) ---\n", idx);
    printf("w    : %f\n", a.w);
    printf("x    : %f\n", a.x);
    printf("y    : %f\n", a.y);
    printf("z    : %f\n", a.z);

}

void print_pos(quat_t a, uint8_t idx){

    printf("--- Position (idx %d) ---\n", idx);
    printf("x    : %f\n", a.x);
    printf("y    : %f\n", a.y);
    printf("z    : %f\n", a.z);

}

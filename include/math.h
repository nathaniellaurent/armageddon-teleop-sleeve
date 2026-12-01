#ifndef _MATH_H
#define _MATH_H


#define _PI_2  1.57079632679490f
#define _PI  3.14159265358979f
#define _2PI 6.28318530717959f

float deg2rad(float deg);
float sqrtf(float x);
float sinf(float x);
float cosf(float x);

 
float ApproxAtan(float z);
float fast_atan2(float y, float x);
float fast_acos(float x);

float abs(float a);
int abs_int(int a);





#endif
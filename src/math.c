#include "math.h"


 

float sqrtf(float x) {
    if (x <= 0.0f){
        return 0.0f;
    }
    float g = x;        // guess
    for (int i = 0; i < 20; i++) {
        g = 0.5f * (g + x / g);
    }
    return g;
}

float sinf(float x) {
    while (x > _PI){
        x -= _2PI;  
    }
    while (x < -_PI){
        x += _2PI;
    }

    float x2 = x*x;
    float term = x;    
    float sum = x;
    for (int k = 1; k < 9; k++) {
        term *= -x2 / ((2 * k) * (2 * k + 1));
        sum += term;
    }
    return sum;
}

float cosf(float x) {
    return sinf(x + _PI / 2.0f);
}


float deg2rad(float deg){
    return deg*_PI/180;
}

float ApproxAtan(float z) {
    const float n1 =  0.97239411f;
    const float n2 = -0.19194795f;
    return (n1 + n2 * z * z) * z;
}

float fast_atan2(float y, float x) {
    float ay = y < 0 ? -y : y;
    float ax = x < 0 ? -x : x;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;

    int invert = ay > ax;
    float z = invert ? (ax / ay) : (ay / ax);
    float th = ApproxAtan(z);

    if (invert) { th = _PI_2 - th; }  // [0, pi/2]
    if (x < 0)  { th = _PI   - th; }  // [0, pi]
    if (y < 0)  { th = -th;        }  // [-pi, pi]
    return th;
}


float abs(float a){
    if(a < 0){
        return -a;
    }

    return a;
}

int abs_int(int a){
    if(a < 0){
        return -a;
    }

    return a;
}


// Source: Abramowitz & Stegun 4.4.45; FastMath.hlsl
float fast_acos(float x) {
    if (x >  1.0f) x =  1.0f;
    if (x < -1.0f) x = -1.0f;
    float negate = x < 0 ? 1.0f : 0.0f;
    float ax = x < 0 ? -x : x;               

    float s = -0.0187293f;
    s = s * ax + 0.0742610f;
    s = s * ax - 0.2121144f;
    s = s * ax + 1.5707288f;
    s = s * sqrtf(1.0f - ax);

    // mirror: acos(-x) = pi - acos(x)
    return negate * (_PI - 2.0f * s) + s;
}

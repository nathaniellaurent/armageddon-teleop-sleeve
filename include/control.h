#ifndef _CONTROL_H
#define _CONTROL_H


#include "quaternionops.h"



void init_control(void);

void control_loop(void);

void control_publish_sensors();


#endif
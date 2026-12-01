#ifndef _SENSORS_H
#define _SENSORS_H

#include "i2c.h"
#include <stdbool.h>
#include "bno.h"
#include "ads.h"




typedef struct sensors {
    bno_dev_t* upper_bno;
    bno_dev_t* lower_bno;
    ads_dev_t* pot_ads;
    ads_dev_t* hand_ads;
} sensors_t;




void sensor_read_handler(void* aux_data);
void sensor_begin_read();
void sensor_stop_read();

bno_dev_t* setup_bno(bno_dev_t* bno);
sensors_t* init_sensors(void);
bool bno_soft_reset(bno_dev_t* bno);

float touch_to_rad(int value);



#endif
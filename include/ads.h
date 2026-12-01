#ifndef _ADS_H
#define _ADS_H

#include "i2c.h"
#include <stdbool.h>



typedef struct ads_dev {
    i2c_device_t* dev;
    uint16_t error_count;
    uint8_t i2c_addr;
    int16_t value;
    int16_t idx;
} ads_dev_t;




//must enable i2c before running
ads_dev_t* ads_new(uint8_t i2c_addr, uint8_t idx); 

bool ads_read_value(ads_dev_t* ads);
void print_ads_value(ads_dev_t* ads);



#endif
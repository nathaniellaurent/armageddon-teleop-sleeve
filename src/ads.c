#include "uart.h"
#include "ads.h"
#include "i2c.h"
#include "printf.h"
#include "timer.h"
#include "malloc.h"
#include "mango.h"
#include "strings.h"
#include "interrupts.h"


// Set to 0 to disable all prints in this file
#define PRINTS_ENABLED 0

#if PRINTS_ENABLED
#define DBG(call) do { call; } while (0)
#else
#define DBG(call) do { } while (0)
#endif



ads_dev_t* ads_new(uint8_t i2c_addr, uint8_t idx){
    ads_dev_t* ads =  malloc(sizeof(ads_dev_t));
    ads->dev = i2c_new(i2c_addr);
    if(ads->dev == NULL){
        DBG(printf("I2C ADS DEV ERROR\n"));
        mango_abort();
    }
    else{
        DBG(printf("Found ADS on %x\n", (unsigned int) i2c_addr));

    }

    ads->error_count = 0;
    ads->i2c_addr = i2c_addr;
    ads->value = 0;
    ads->idx = idx;

    //config to continuous mode:

    uint8_t cfg[2] = { 0x82, 0x83 };   // MSB, LSB
    i2c_write_reg_n(ads->dev, 0x01, cfg, 2);
    
    
    return ads;
}


bool ads_read_value(ads_dev_t* ads){

    
    uint8_t buf[2];
    bool retval = i2c_read_reg_n(ads->dev, 0b0000000, buf, 2);

    // printf("Upper %d, Lower %d\n", buf[0], buf[1]);

    int16_t raw = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    ads->value = raw >> 4;  

    return retval;
    
}


void print_ads_value(ads_dev_t* ads){


    DBG(printf("--- ADS Read (idx %d) ---\n", ads->idx));
    DBG(printf("value    : %d \n", ads->value));
}
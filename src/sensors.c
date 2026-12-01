#include "sensors.h"
#include "gpio.h"
#include "malloc.h"
#include "timer.h"
#include "interrupts.h"
#include "hstimer.h"
#include "bno.h"
#include "printf.h"
#include "ads.h"
#include "twi_driver.h"
#include "math.h"


// Set to 0 to disable all prints in this file
#define PRINTS_ENABLED 0

#if PRINTS_ENABLED
#define DBG(call) do { call; } while (0)
#else
#define DBG(call) do { } while (0)
#endif


#define SENSOR_TIMER_PERIOD_US 5000
#define BNO_UPPER_EN           true
#define BNO_LOWER_EN           true
#define POT_ADS_EN             true
#define HAND_ADS_EN            true



static const long BNO_ERROR_MAX_TIME_US = 2e5;
static const long BNO_ERROR_MAX_COUNT = 100;

static const int TOUCH_SENSOR_MIN_VALUE = 300;
static const int TOUCH_SENSOR_MAX_VALUE = 750;

static const float TOUCH_SENSOR_MIN_RAD = 0.0f;
static const float TOUCH_SENSOR_MAX_RAD = 0.645f;




static bool sensor_read_en = true;


static void sensor_read_bno(bno_dev_t* bno){

    if(gpio_read(bno->int_pin) == 0){
        bno->us_since_int_ticks = timer_get_ticks();
        if(!bno_read_packet(bno)){
            bno->error_count++;
        }
    }

    if(bno->error_count > BNO_ERROR_MAX_COUNT){
        bno->needs_restart = true;   
        bno->error_count = 0;
    }

    unsigned long now = timer_get_ticks();
    if((now - bno->us_since_int_ticks) > BNO_ERROR_MAX_TIME_US * TICKS_PER_USEC){
        bno->needs_restart = true;
        bno->us_since_int_ticks = now;
    }
}

void sensor_read_handler(void* aux_data){

    sensors_t* sensors = (sensors_t*) aux_data;

    if(!sensor_read_en){
        hstimer_interrupt_clear(HSTIMER0);
        return;
    }

    if(BNO_UPPER_EN){
        sensor_read_bno(sensors->upper_bno);
    }

    if(BNO_LOWER_EN){
        sensor_read_bno(sensors->lower_bno);
    }

    if(POT_ADS_EN){
        ads_dev_t* pot_ads   = sensors->pot_ads;

        ads_read_value(pot_ads);
    }

    if(HAND_ADS_EN){
        ads_dev_t* hand_ads   = sensors->hand_ads;

        ads_read_value(hand_ads);
    }

    hstimer_interrupt_clear(HSTIMER0);
}



void sensor_begin_read(){
    sensor_read_en = true;

}

void sensor_stop_read(){
    sensor_read_en = false;
}

float touch_to_rad(int value){
    if(value > TOUCH_SENSOR_MAX_VALUE){
        value = TOUCH_SENSOR_MAX_VALUE;
    }
    if(value < TOUCH_SENSOR_MIN_VALUE){
        value = TOUCH_SENSOR_MIN_VALUE;
    }

    float proportion =  ((float) (value - TOUCH_SENSOR_MIN_VALUE))/(TOUCH_SENSOR_MAX_VALUE - TOUCH_SENSOR_MIN_VALUE);

    return (TOUCH_SENSOR_MAX_RAD - TOUCH_SENSOR_MIN_RAD)*proportion + TOUCH_SENSOR_MIN_RAD;
}

bno_dev_t* setup_bno(bno_dev_t* bno){

    gpio_set_input(bno->int_pin);
    // i2c_init(I2C_20KHZ);

    // twi_reset();
    
    

    bno_soft_reset(bno);    
    gpio_set_output(bno->rst_pin);
    gpio_write(bno->rst_pin, 0); 

    timer_delay_ms(50); 
    gpio_write(bno->rst_pin, 1); 
    timer_delay_ms(100); 


    int drain = 0;
    while(gpio_read(bno->int_pin) == 0 && drain++ < 100){
        bno_read_packet(bno);
        timer_delay_ms(10);
    }

    bool retval = bno_enable_feature(bno, 0x05, 10000);
    DBG(printf("bno_enable_feature returned: %d\n", retval));

    timer_delay_ms(20);
    bno_read_packet(bno);
    timer_delay_ms(20);

    bno_configure_me_calibration(bno, 1, 1, 1, 0, 0);
    retval = bno_get_me_calibration(bno);

    (void) retval;
    DBG(printf("bno_get_me_calibration returned: %d\n", retval));

    timer_delay_ms(10);

    bno->needs_restart = false;
    bno->us_since_int_ticks = timer_get_ticks();

    return bno;
}

sensors_t* init_sensors(void){

    i2c_init(I2C_100KHZ);
    gpio_init();


    sensors_t* sensors = malloc(sizeof(sensors_t));

    if(!interrupts_are_initialized()){
        interrupts_init();
    }
    hstimer_init(HSTIMER0, SENSOR_TIMER_PERIOD_US, HSTIMER_PERIODIC);
    hstimer_set_handler(HSTIMER0, &sensor_read_handler, sensors);
    hstimer_enable(HSTIMER0);


    if(BNO_UPPER_EN) sensors->upper_bno = bno_new(0x4A, GPIO_PB4, GPIO_PB3, 1e5, 0);
    if(BNO_UPPER_EN) sensors->lower_bno = bno_new(0x4B, GPIO_PB12, GPIO_PB2, 1e5, 1);
    if(POT_ADS_EN)   sensors->pot_ads   = ads_new(0x48, 0);
    if(HAND_ADS_EN)   sensors->hand_ads   = ads_new(0x49, 1);


    interrupts_global_enable(); 



    return sensors;
    
}



#include "uart.h"
#include "i2c.h"
#include "gpio.h"
#include "bno.h"


#include "timer.h"
#include "printf.h"
#include "mango.h"
#include "sensors.h"
#include "hstimer.h"

#define SCL_PIN   GPIO_PG12
#define SDA_PIN   GPIO_PG13



void main(void) {
    uart_init();
    timer_init();
    gpio_set_input(GPIO_PB4);

    sensors_t* sensors = init_sensors();

    unsigned long time = timer_get_ticks()/TICKS_PER_USEC;

    uint8_t count_lower = 0;
    uint8_t num_lower = 0;
    unsigned long time_lower = timer_get_ticks()/TICKS_PER_USEC;
    uint8_t count_upper = 0;
    uint8_t num_upper = 0;

    unsigned long time_upper = timer_get_ticks()/TICKS_PER_USEC;

    while (1)
    {   

        if(sensors->upper_bno->needs_restart){
            printf("Restarting upper bno...\n");
            sensor_stop_read();
            hstimer_disable(HSTIMER0);    
            sensors->upper_bno = setup_bno(sensors->upper_bno);
            hstimer_enable(HSTIMER0);
            sensor_begin_read();
        }

        if(sensors->lower_bno->needs_restart){
            printf("Restarting upper bno...\n");
            sensor_stop_read();
            hstimer_disable(HSTIMER0);    
            sensors->lower_bno = setup_bno(sensors->lower_bno);
            hstimer_enable(HSTIMER0);
            sensor_begin_read();
        }

        // printf("Count lower: %d\n", count_lower);
        // printf("seq lower: %d\n", sensors->lower_bno->rot_seq_num);

        

        // if(count_upper != sensors->upper_bno->rotation->seq_num){
        //     count_upper = sensors->upper_bno->rotation->seq_num;
        //     num_upper++;
        // }

        // if(num_upper > 10){
        //     unsigned long time_diff = timer_get_ticks()/TICKS_PER_USEC - time_upper;
        //     printf("Count per sec upper: %f\n", (((float) 10.0)/time_diff*1e6));
        //     time_upper = timer_get_ticks()/TICKS_PER_USEC;
        //     num_upper = 0;

        // }


        // if(count_lower != sensors->lower_bno->rotation->seq_num){
        //     count_lower = sensors->lower_bno->rotation->seq_num;
        //     num_lower++;
        // }
        // if(num_lower > 10){
        //     unsigned long time_diff = timer_get_ticks()/TICKS_PER_USEC - time_lower;
        //     printf("Count per sec lower: %f\n", (((float) 10.0)/time_diff*1e6));
        //     time_lower = timer_get_ticks()/TICKS_PER_USEC;
        //     num_lower = 0;

        // }



        // printf("%f\n", sensors->upper_bno->rotation->quat_r);
        // print_rot_vector(sensors->upper_bno);
        // print_rot_vector(sensors->lower_bno);
        // print_me_calibration(sensors->upper_bno);
        print_ads_value(sensors->pot_ads);
        print_ads_value(sensors->hand_ads);

        // printf("Error count: %d\n", sensors->upper_bno->error_count);
        // printf("US count: %ld\n", sensors->upper_bno->us_since_int_ticks);
        // time = timer_get_ticks()/TICKS_PER_USEC;

        // if(timer_get_ticks()/TICKS_PER_USEC > time + 100000){
            
        // }

        

    }
    
}
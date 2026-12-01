#ifndef _BNO_H
#define _BNO_H

#include "i2c.h"
#include <stdbool.h>
#include "quaternionops.h"




typedef struct rot_vec {
    uint8_t simple_accuracy;
    float quat_i;
    float quat_j;
    float quat_k;
    float quat_r;
    float accuracy;
    uint8_t seq_num;
} rot_vec_t;

typedef struct me_cal {
    int8_t accel_en;
    int8_t gyro_en;
    int8_t mag_en;
    int8_t planar;
    int8_t on_table;
} me_cal_t;

typedef struct bno_dev {
    i2c_device_t* dev;
    rot_vec_t rotation;
    me_cal_t cal;
    uint8_t status;
    uint8_t rot_seq_num;
    uint32_t timeout_us;
    uint8_t int_pin;
    uint8_t rst_pin;
    uint16_t error_count;
    unsigned long us_since_int_ticks;
    uint8_t i2c_addr;
    bool needs_restart;
    uint8_t idx;
} bno_dev_t;




//must enable i2c before running
bno_dev_t* bno_new(uint8_t i2c_addr, uint8_t int_pin, uint8_t rst_pin, uint32_t timeout_us, uint8_t idx); 
bool bno_enable_feature(bno_dev_t* bno, uint8_t  feature_id, uint32_t interval_us);

bool bno_read_packet(bno_dev_t* bno);

int bno_parse_rot_vec(bno_dev_t* bno, uint8_t* packet, int startIndex);
int bno_parse_game_rot_vec(bno_dev_t* bno, uint8_t* packet, int startIndex);
int bno_parse_timestamp_ref(bno_dev_t* bno, uint8_t* packet, int startIndex);
int bno_parse_timestamp_rebase(bno_dev_t* bno, uint8_t* packet, int startIndex);
void print_rot_vector(bno_dev_t* bno);

bool bno_get_me_calibration(bno_dev_t* bno);
bool bno_configure_me_calibration(bno_dev_t* bno, uint8_t accel_en, uint8_t gyro_en, uint8_t mag_en, uint8_t planar_en, uint8_t on_table_en);
int bno_parse_me_calibration(bno_dev_t* bno, uint8_t* packet, int startIndex);
void print_me_calibration(bno_dev_t* bno);


quat_t quat_from_rot(rot_vec_t rot);


#endif
#include "uart.h"
#include "bno.h"
#include "i2c.h"
#include "printf.h"
#include "timer.h"
#include "malloc.h"
#include "mango.h"
#include "strings.h"
#include "interrupts.h"     
#include "quaternionops.h"


// Set to 0 to disable all prints in this file
#define PRINTS_ENABLED 0

#if PRINTS_ENABLED
#define DBG(call) do { call; } while (0)
#else
#define DBG(call) do { } while (0)
#endif

#define MAX_LEN 1000

static uint8_t seq_num = 0;
static uint8_t command_seq_num = 0;





bno_dev_t* bno_new(uint8_t i2c_addr, uint8_t int_pin, uint8_t rst_pin, uint32_t timoeut_us, uint8_t idx){
    bno_dev_t* bno =  malloc(sizeof(bno_dev_t));
    bno->dev = i2c_new(i2c_addr);
    if(bno->dev == NULL){
        DBG(printf("I2C DEV ERROR\n"));
        mango_abort();
        
    }
    else{
        DBG(printf("Found BNO on %x\n", (unsigned int) i2c_addr));

    }

    bno->status = 0;
    bno->rot_seq_num = 0;
    bno->timeout_us = timoeut_us;

    bno->rotation = (rot_vec_t){0};
    bno->cal      = (me_cal_t){0};

    bno->int_pin = int_pin;
    bno->rst_pin = rst_pin;
    bno->error_count = 0;
    bno->i2c_addr = i2c_addr;
    bno->idx = idx;

    bno->us_since_int_ticks = timer_get_ticks();
    bno->needs_restart = true;

    return bno;
}


bool bno_enable_feature(bno_dev_t* bno, uint8_t  feature_id, uint32_t interval_us){
    uint8_t packet[21];

    uint16_t len = sizeof(packet);

    memset(packet, 0, sizeof(packet));

    packet[0] = len & 0xff;
    packet[1] = len >> 8;
    packet[2] = 0x02;
    packet[3] = seq_num++;
    packet[4] = 0xFD;
    packet[5] = feature_id;
    packet[6] = 0b00000000; //feature flags
    packet[7] = 0;   //sensitivity LSB (not enabled by feature flags)
    packet[8] = 0;   //sensitivity MSB (not enabled by feature flags)
    packet[9] = interval_us & 0xff; // LSB report interval
    packet[10] = (interval_us >> 8) & 0xff;
    packet[11] = (interval_us >> 16) & 0xff;
    packet[12] = (interval_us >> 24) & 0xff;
    packet[13] = 0; //lsb batch interval (delay)
    packet[14] = 0;
    packet[15] = 0;
    packet[16] = 0;
    packet[17] = 0; //sensor specific configuration word 1
    packet[18] = 0;
    packet[19] = 0;
    packet[20] = 0;
    
    return i2c_block_write(bno->dev, packet, sizeof(packet));

}

bool bno_get_me_calibration(bno_dev_t* bno){
    uint8_t packet[16];

    uint16_t len = sizeof(packet);

    memset(packet, 0, sizeof(packet));

    packet[0] = len & 0xff;
    packet[1] = len >> 8;
    packet[2] = 0x02;
    packet[3] = seq_num++;

    packet[4] = 0xF2;
    packet[5] = command_seq_num++;
    packet[6] = 0x07; //0x07 – ME Calibration Command
    packet[7] = 0;  
    packet[8] = 0;   
    packet[9] = 0;
    packet[10] = 0x01; // Subcommand: Get ME Calibration
    packet[11] = 0;
    packet[12] = 0;
    packet[13] = 0;
    packet[14] = 0;
    packet[15] = 0;

    
    return i2c_block_write(bno->dev, packet, sizeof(packet));
}

bool bno_configure_me_calibration(bno_dev_t* bno, uint8_t accel_en, uint8_t gyro_en, uint8_t mag_en, uint8_t planar_en, uint8_t on_table_en){
    uint8_t packet[16];  
    uint16_t len = sizeof(packet);

    memset(packet, 0, sizeof(packet));

    packet[0] = len & 0xff;
    packet[1] = len >> 8;
    packet[2] = 0x02;              
    packet[3] = seq_num++;

    packet[4]  = 0xF2;             // Report ID: Command Request
    packet[5]  = command_seq_num++;
    packet[6]  = 0x07;             // Command: ME Calibration
    packet[7]  = accel_en;       // P0: Accel Cal Enable
    packet[8]  = gyro_en;        // P1: Gyro Cal Enable
    packet[9]  = mag_en;         // P2: Mag Cal Enable
    packet[10] = 0x00;             
    packet[11] = planar_en;      // P4: Planar Accel Cal Enable
    packet[12] = on_table_en;      // P5: On Table Cal Enable
    packet[13] = 0;
    packet[14] = 0;
    packet[15] = 0;

    return i2c_block_write(bno->dev, packet, sizeof(packet));
}


bool parse_sensor_report(bno_dev_t* bno, uint8_t* packet, int len){

    int dataProcessed = 4;

    while(dataProcessed < len){
        uint8_t reportID = packet[dataProcessed];
        DBG(printf("Next Report ID: %x\n", reportID));


        switch (reportID)
        {
        case 0x05:
            dataProcessed += bno_parse_rot_vec(bno, packet, dataProcessed);
            break;
        case 0x08:
            dataProcessed += bno_parse_game_rot_vec(bno, packet, dataProcessed);
            break;
        case 0xf1:
            dataProcessed += bno_parse_me_calibration(bno, packet, dataProcessed);
            break;
        case 0xfb:
            dataProcessed += bno_parse_timestamp_ref(bno, packet, dataProcessed);
            break;
        case 0xfa:
            dataProcessed += bno_parse_timestamp_rebase(bno, packet, dataProcessed);
            break;
        default:
            DBG(printf("WARNING Unknown Report ID: %x\n", reportID));
            return false;
            break;
        }
    }

    return true;

    
}
    
    


bool bno_read_packet(bno_dev_t* bno){



    uint16_t len;
    uint8_t header[4];


    memset(header, 0, sizeof(header));


    uint16_t header_len = sizeof(header);

    if(!i2c_block_read(bno->dev, header, header_len)) return false;

    // for(int i = 0; i < sizeof(header); i++){
    //     printf("Header %d: %2x\n", i,(unsigned int) header[i]);
    // }
    // printf("Header: %2x\n", (unsigned int) *packet);

    len = header[0] | (header[1] << 8);
    // int flag = (len & 0x8000) >> 15;
    len = len & 0x7fff;
    
    // printf("Len: %d\n", len);
    // printf("Flag: %d\n", flag);

    if(len <= 4){
        return true;
    }

    if (len > MAX_LEN) return false;



  
    uint8_t packet[len];

    memset(packet,0, len );

    // while(gpio_read(bno->int_pin) == 1);


    if(!i2c_block_read(bno->dev, packet, len)) return false;


    // for(int i = 0; i < len; i++){
    //     printf("Data %d: %2x\n", i,(unsigned int) packet[i]);
    // }


    DBG(printf("Len: %d\n", len));

    uint8_t channel = packet[2];

    DBG(printf("Channel: %x\n", channel));


    switch (channel) {
        case 1:     
            if (len > 4 && packet[4] == 0x01) DBG(printf("BNO reset complete\n"));
            break;
        case 2: {  
            uint8_t rid = packet[4];
            if (rid == 0xFC)      DBG(printf("Feature enabled (0xFC)\n"));
            else if (rid == 0xF1) DBG(printf("Command response\n"));
            else                  DBG(printf("control rid=%x\n", rid));
            
            }
        case 3:   // inputNormal
        case 4:   // inputWakeup
            parse_sensor_report(bno, packet, len); 
            break;

    }

    DBG(printf("hdr: %02x %02x %02x %02x | pkt: %02x %02x %02x %02x\n",
    header[0], header[1], header[2], header[3],
    packet[0], packet[1], packet[2], packet[3]));



    return true;
}


int bno_parse_rot_vec(bno_dev_t* bno, uint8_t* packet, int startIndex){

    bno->rotation.simple_accuracy = 0b11 & packet[startIndex + 2];

    int16_t raw_i = (int16_t)(packet[startIndex + 4] | (packet[startIndex + 5] << 8));
    int16_t raw_j = (int16_t)(packet[startIndex + 6] | (packet[startIndex + 7] << 8));
    int16_t raw_k = (int16_t)(packet[startIndex + 8] | (packet[startIndex + 9] << 8));
    int16_t raw_r = (int16_t)(packet[startIndex + 10] | (packet[startIndex + 11] << 8));
    int16_t raw_acc = (int16_t)(packet[startIndex + 12] | (packet[startIndex + 13] << 8));

    bno->rotation.seq_num = packet[startIndex + 1];
    bno->rotation.quat_i = raw_i / ( (float) (1 << 14)); 
    bno->rotation.quat_j = raw_j / ( (float) (1 << 14)); 
    bno->rotation.quat_k = raw_k / ( (float) (1 << 14)); 
    bno->rotation.quat_r = raw_r / ( (float) (1 << 14)); 
    bno->rotation.accuracy = raw_acc / ( (float) (1 << 12)); 

    // printf("%f\n", bno->rotation->quat_r);



    return 14;

}

int bno_parse_game_rot_vec(bno_dev_t* bno, uint8_t* packet, int startIndex){

    bno->rotation.simple_accuracy = 0b11 & packet[startIndex + 2];

    int16_t raw_i = (int16_t)(packet[startIndex + 4] | (packet[startIndex + 5] << 8));
    int16_t raw_j = (int16_t)(packet[startIndex + 6] | (packet[startIndex + 7] << 8));
    int16_t raw_k = (int16_t)(packet[startIndex + 8] | (packet[startIndex + 9] << 8));
    int16_t raw_r = (int16_t)(packet[startIndex + 10] | (packet[startIndex + 11] << 8));

    bno->rotation.seq_num = packet[startIndex + 1];
    bno->rotation.quat_i = raw_i / ((float)(1 << 14));
    bno->rotation.quat_j = raw_j / ((float)(1 << 14));
    bno->rotation.quat_k = raw_k / ((float)(1 << 14));
    bno->rotation.quat_r = raw_r / ((float)(1 << 14));
    bno->rotation.accuracy = 0;   
    
    // printf("%f\n", bno->rotation->quat_r);


    return 12;   
}



int bno_parse_me_calibration(bno_dev_t* bno, uint8_t* packet, int startIndex){
    
    if(packet[startIndex + 2] != 0x07) {
        DBG(printf("0xF1 response, but not ME Cal (cmd=%x)\n", packet[startIndex + 2]));
        return 16; 
    }

    uint8_t status = packet[startIndex + 5];   // R0: 0 = success
    if(status != 0) {
        DBG(printf("ME Cal Get failed, status=%x\n", status));
        return 16;
    }

    bno->cal.accel_en = packet[startIndex + 6];   // R1
    bno->cal.gyro_en  = packet[startIndex + 7];   // R2
    bno->cal.mag_en   = packet[startIndex + 8];   // R3
    bno->cal.planar   = packet[startIndex + 9];   // R4
    bno->cal.on_table = packet[startIndex + 10];   // R4

    DBG(printf("ME Cal: accel=%d gyro=%d mag=%d planar=%d on_table=%d\n",
                      bno->cal.accel_en, bno->cal.gyro_en,
                      bno->cal.mag_en, bno->cal.planar, bno->cal.on_table));

    return 16;


}

int bno_parse_timestamp_ref(bno_dev_t* bno, uint8_t* packet, int startIndex){

    uint32_t raw = packet[startIndex + 1] + (packet[startIndex + 2] << 8) + (packet[startIndex + 3] << 16) +  (packet[startIndex + 4] << 24);
    int32_t base_delta = (int32_t) raw;
    DBG(printf("Base Delta: %d\n", base_delta));

    return 5;

}

int bno_parse_timestamp_rebase(bno_dev_t* bno, uint8_t* packet, int startIndex){
    int32_t rebase = (int32_t)((uint32_t)packet[startIndex+1] | ((uint32_t)packet[startIndex+2] << 8) | ((uint32_t)packet[startIndex+3] << 16) | ((uint32_t)packet[startIndex+4] << 24));
    DBG(printf("Rebase Delta: %d\n", rebase));
    return 5;
}

bool bno_soft_reset(bno_dev_t* bno){
    uint8_t packet[5];
    uint16_t len = sizeof(packet);

    packet[0] = len & 0xff;
    packet[1] = len >> 8;
    packet[2] = 0x01;          //channel 1: executable
    packet[3] = seq_num++;
    packet[4] = 0x01;          // command: reset

    return i2c_block_write(bno->dev, packet, sizeof(packet));
}


void print_rot_vector(bno_dev_t* bno){
    

    printf("--- Rotation Vector (idx %d) ---\n", bno->idx);
    printf("seq_num : %d\n", bno->rotation.seq_num);
    printf("quat_i  : %f\n", bno->rotation.quat_i);
    printf("quat_j  : %f\n", bno->rotation.quat_j);
    printf("quat_k  : %f\n", bno->rotation.quat_k);
    printf("quat_r  : %f\n", bno->rotation.quat_r);
    printf("accuracy: %f\n", bno->rotation.accuracy);

    float norm = bno->rotation.quat_i * bno->rotation.quat_i
               + bno->rotation.quat_j * bno->rotation.quat_j
               + bno->rotation.quat_k * bno->rotation.quat_k
               + bno->rotation.quat_r * bno->rotation.quat_r;
    printf("norm^2  : %f \n", norm);


    static const char* accuracy_str[] = {
        "Unreliable",
        "Low",
        "Medium",
        "High"
    };
    (void)accuracy_str;

    printf("simple_accuracy: %x (%s)\n", bno->rotation.simple_accuracy, accuracy_str[bno->rotation.simple_accuracy]);

}



void print_me_calibration(bno_dev_t* bno){

    static const char* enabled_str[] = {
        "Disabled",
        "Enabled"
    };
    (void)enabled_str;

    DBG(printf("--- ME Calibration (idx %d) ---\n", bno->idx));
    DBG(printf("accel    : %d (%s)\n", bno->cal.accel_en, enabled_str[bno->cal.accel_en ? 1 : 0]));
    DBG(printf("gyro     : %d (%s)\n", bno->cal.gyro_en,  enabled_str[bno->cal.gyro_en  ? 1 : 0]));
    DBG(printf("mag      : %d (%s)\n", bno->cal.mag_en, enabled_str[bno->cal.mag_en ? 1 : 0]));
    DBG(printf("planar   : %d (%s)\n", bno->cal.planar, enabled_str[bno->cal.planar ? 1 : 0]));
    DBG(printf("on_table : %d (%s)\n", bno->cal.on_table, enabled_str[bno->cal.on_table ? 1 : 0]));
}

quat_t quat_from_rot(rot_vec_t rot){

    quat_t quat = {0};
    quat.w = rot.quat_r;
    quat.x = rot.quat_i;
    quat.y = rot.quat_j;
    quat.z = rot.quat_k;

    return quat;
}
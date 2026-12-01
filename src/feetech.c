// This file packages the raw servo motor data from so101 and converts it into the correct format to send to the robot over UART


#include "uart.h"
#include "printf.h"
#include "gpio.h"
#include "timer.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>



// taken from documentation
#define STS_HEADER              0xFF
#define STS_BROADCAST_ID        0xFE

// Instruction bytes
#define STS_INST_PING           0x01
#define STS_INST_READ           0x02
#define STS_INST_WRITE          0x03
#define STS_INST_REG_WRITE      0x04
#define STS_INST_ACTION         0x05
#define STS_INST_SYNC_WRITE     0x83
#define STS_INST_SYNC_READ      0x82

// Important register addresses
#define STS_REG_MODEL_L         3
#define STS_REG_MODEL_H         4
#define STS_REG_ID              5
#define STS_REG_BAUD_RATE       6 // to match 1000000

#define STS_REG_TORQUE_ENABLE   40
#define STS_REG_ACC             41
#define STS_REG_GOAL_POS_L      42
#define STS_REG_GOAL_POS_H      43
#define STS_REG_GOAL_TIME_L     44
#define STS_REG_GOAL_TIME_H     45
#define STS_REG_GOAL_SPEED_L    46
#define STS_REG_GOAL_SPEED_H    47

#define STS_REG_PRESENT_POS_L   56
#define STS_REG_PRESENT_POS_H   57
#define STS_REG_PRESENT_SPEED_L 58
#define STS_REG_PRESENT_SPEED_H 59
#define STS_REG_PRESENT_VOLTAGE 62
#define STS_REG_PRESENT_TEMP    63
#define STS_REG_MOVING          66

// Common constants
#define STS_POS_MIN             0
#define STS_POS_CENTER          2048
#define STS_POS_MAX             4095

#define STS_DEFAULT_SPEED       300
#define STS_DEFAULT_ACC         20

#define STS_MAX_PARAMS         50 // 8 bytes per motor x 6 motors + 2 so we need min 50
#define STS_MAX_PACKET         64 // more bc we need heading and checksum etc. 


void uart_reinit_custom(int, int, gpio_id_t, gpio_id_t, unsigned int);


void flush_uart_input(void) {
    while (uart_haschar()) {
        uart_recv();
    }
}

void sts_motor_init(void) {
    uart_reinit_custom(0, 500000, GPIO_PB8, GPIO_PB9, GPIO_FN_ALT6);
    flush_uart_input();
}


// error checking (based on format of packets STS servo motor takes)
uint8_t checksum (const uint8_t *ptr, size_t length) {

    uint8_t total = 0;
    for (int i = 0; i < length; i++) {
        total += ptr[i];
    }
    return ~total; 
}


// source truth of packet that wraps it all before it gets sent (uart_send). Instruction can be sync_write and param
// can hold all the data for movement of each motor
// build packet in correct format (need IK to caclulate length)
size_t build_packet(uint8_t id, uint8_t instr, const uint8_t *params, size_t param_len, uint8_t *buf) {

    buf[0] = 0xFF; 
    buf[1] = 0xFF; 
    buf[2] = id; 
    buf[3] = param_len + 2;  // include checksum and instr
    buf[4] = instr; 
    for (int i = 0; i < param_len; i++) {
        buf[5 + i] = params[i];
    }
    buf[5+param_len] = checksum(&buf[2], param_len+3);  // includes id, length, instr, 

    return 6 + param_len; 
}


void send_packet(const uint8_t *packet, size_t len) {

    for (int i = 0; i < len; i++ ) {
        uart_send(packet[i]); 
    }
    return;
}

// limp or not (individual motor). Parameter format is simply register and 1/0
void set_torque(uint8_t id, bool status) {

    uint8_t param[2];
    param[0] = STS_REG_TORQUE_ENABLE;
    uint8_t packet[16]; 
    if (status == true) {
        param[1] = true; 
    } else {
        param[1] = false; 
    }

    size_t len = build_packet(id, STS_INST_WRITE, param, 2, packet);
    send_packet(packet, len);

}



bool read_packet_with_data(uint8_t id, uint8_t *out, size_t expected_len) {
    uint8_t first;
    uint8_t second;

    unsigned long start = timer_get_ticks();
    while (1) {
        unsigned long rn = timer_get_ticks();
        if (((rn - start) / TICKS_PER_USEC) > 100000) return false;
        if (!uart_haschar()) continue;
        first = uart_recv();
        if (first == 0xFF) {
            unsigned long start1 = timer_get_ticks();
            while (!uart_haschar()) {
                unsigned long rn1 = timer_get_ticks();
                if (((rn1 - start1) / TICKS_PER_USEC) > 100000) return false;
            }
            second = uart_recv();
            if (second == 0xFF) break;
        }
    }

    uint8_t real_id = uart_recv();
    uint8_t length = uart_recv();
    uint8_t error = uart_recv();

    size_t param_length = length - 2;
    uint8_t param[STS_MAX_PARAMS];

    for (int i = 0; i < param_length; i++) {
        param[i] = uart_recv();
    }

    uint8_t received_checksum = uart_recv();

    uint8_t buf[STS_MAX_PARAMS];
    buf[0] = real_id;
    buf[1] = length;
    buf[2] = error;
    for (int i = 0; i < param_length; i++) {
        buf[3 + i] = param[i];
    }

    uint8_t expected_checksum = checksum(buf, 3 + param_length);

    if (expected_checksum != received_checksum || real_id != id || error != 0) {
        return false;
    }

    // 
    if (out != NULL && expected_len > 0) {
        for (size_t i = 0; i < expected_len && i < param_length; i++) {
            out[i] = param[i];
        }
    }

    return true;
}

// 
bool read_packet(uint8_t id) {
    return read_packet_with_data(id, NULL, 0);
}

// 
bool read_position(uint8_t id, uint16_t *pos_out) {
    flush_uart_input();

    uint8_t params[2] = { STS_REG_PRESENT_POS_L, 2 };
    uint8_t packet[16];
    size_t len = build_packet(id, STS_INST_READ, params, 2, packet);
    send_packet(packet, len);

    uint8_t data[4];
    if (!read_packet_with_data(id, data, 2)) return false;
    *pos_out = data[0] | ((uint16_t)data[1] << 8);
    return true;
}


// make one motor move
void write_motor(uint8_t id, uint8_t accel, uint16_t pos, uint16_t speed) {

    uint8_t params[8];
    params[0] = STS_REG_ACC;
    params[1] = accel;
    params[2] = pos & 0xFF;
    params[3] = (pos >> 8) & 0xFF; // upper byte
    params[4] = 0;  // not using time
    params[5] = 0;
    params[6] = speed & 0xFF;
    params[7] = (speed >> 8) & 0xFF;

    uint8_t packet[16];

    size_t len = build_packet(id, STS_INST_WRITE, params, 8, packet);
    send_packet(packet, len);

}

// write to multiple motors at once

void write_sync_motor(uint8_t *id, const uint8_t *accel, const uint16_t *pos, const uint16_t *speed, size_t num_motors) {

    // printf("write_sync_motor: num_motors=%ld\n", num_motors);
    // for (size_t i = 0; i < num_motors; i++) {
    //     printf("  motor[%ld]: id=%d accel=%d pos=%d speed=%d\n",
    //         i, id[i], accel[i], pos[i], speed[i]);
    // }

    //basic error handling for weird input
    if (num_motors == 0 || num_motors > 6) {
        return;
    }

    uint8_t params[STS_MAX_PARAMS];

    params[0] = STS_REG_ACC;
    params[1] = 7; // data length per motor constant

    int num = 0; 
    for (int i = 0; i < num_motors; i++) {
        params[2+num++] = id[i];
        params[2+num++] = accel[i];
        params[2+num++] = pos[i] & 0xFF;
        params[2+num++] = (pos[i] >> 8) & 0xFF;
        params[2+num++] = 0;
        params[2+num++] = 0;
        params[2+num++] = speed[i] & 0xFF;
        params[2+num++] = (speed[i] >> 8) & 0xFF;
    }

    uint8_t packet[STS_MAX_PACKET];

    size_t len = build_packet(STS_BROADCAST_ID, STS_INST_SYNC_WRITE, params, num_motors * 8 + 2, packet);
    send_packet(packet, len);
 
}




// read function that is returned from ping


// ping function for one motor (look at param format)

bool ping(uint8_t id) {
    uint8_t packet[STS_MAX_PACKET]; // kinda a waste of space since only needs 1

    size_t len = build_packet(id, STS_INST_PING, NULL, 0, packet);
    send_packet(packet, len);

    return read_packet(id); 
}



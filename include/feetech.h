#ifndef FEETECH_H
#define FEETECH_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>


void sts_motor_init(void);

uint8_t checksum(const uint8_t *ptr, size_t length);
size_t build_packet(uint8_t id, uint8_t instr, const uint8_t *params, size_t param_len, uint8_t *buf);
void send_packet(const uint8_t *packet, size_t len);

void set_torque(uint8_t id, bool status);
void write_motor(uint8_t id, uint8_t accel, uint16_t pos, uint16_t speed);
void write_sync_motor(uint8_t *id, const uint8_t *accel,const uint16_t *pos, const uint16_t *speed, size_t num_motors);
bool read_packet(uint8_t id);
bool ping(uint8_t id);
bool read_position(uint8_t id, uint16_t *pos_out);

#endif
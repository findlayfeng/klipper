#ifndef __CANSERIAL_H__
#define __CANSERIAL_H__

#include <stdint.h> // uint32_t

#define CANBUS_ID_ADMIN 0x3f0
#define CANBUS_ID_ADMIN_RESP 0x3f1
// The bus's unicast admin channel: the same commands, addressed by node id in the
// frame's first data byte instead of by uuid - and `0xff` there names every device.
// The same two ids the serial mux's unicast channel has (mux.h), because a frame on
// one of these channels says what it says wherever it travels.
#define CANBUS_ID_ADMIN_UNICAST 0x3f2
#define CANBUS_ID_ADMIN_UNICAST_RESP 0x3f3

// canserial.c
void canserial_notify_tx(void);
struct canbus_msg;
void canserial_process_data(struct canbus_msg *msg);
void canserial_set_uuid(uint8_t *raw_uuid, uint32_t raw_uuid_len);

#endif // canserial.h

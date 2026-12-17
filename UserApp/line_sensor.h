#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdint.h>
#include "line_decode.h"

typedef enum {
    LF_WAITING, LF_OK, LF_BUS_LOW, LF_NO_ADDRESS_ACK,
    LF_NO_REGISTER_ACK, LF_NO_READ_ACK, LF_CLOCK_TIMEOUT
} LfStatus;

typedef struct {
    LfStatus status;
    Line line;
    uint8_t raw;         // Only valid when status == LF_OK
    uint32_t good;
    uint32_t errors;
    uint32_t last_good_ms;
} LfSample;

extern volatile LfSample lf[3]; // Watch lf[0] for J_LF1, etc.
void line_sensor_init(void);
void line_sensor_poll(uint32_t now_ms);

#endif

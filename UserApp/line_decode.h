#ifndef LINE_DECODE_H
#define LINE_DECODE_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { LINE_INVALID, LINE_LOST, LINE_TRACK, LINE_WIDE, LINE_SPLIT } LineState;
typedef struct {
    LineState state;
    uint8_t white_mask; // bit 7 is the leftmost sensor
    int8_t error;       // valid only for LINE_TRACK, positive to the right
} Line;

static inline Line line_decode(uint8_t raw, bool white_low, bool left_bit7)
{
    Line result = { .state = LINE_LOST };
    int sum = 0, count = 0, runs = 0;
    bool prev = false;
    for (int i = 0; i < 8; ++i) {
        int bit = left_bit7 ? 7 - i : i;
        bool white = ((raw >> bit) & 1U) != white_low;
        if (white) {
            result.white_mask |= 0x80U >> i;
            sum += 2 * i - 7;
            ++count;
            if (!prev) ++runs;
        }
        prev = white;
    }
    if (runs > 1) result.state = LINE_SPLIT;
    else if (count >= 5) result.state = LINE_WIDE; // provisional threshold
    else if (count) {
        result.state = LINE_TRACK;
        result.error = sum / count;
    }
    return result;
}
#endif

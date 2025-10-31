#include "calc_cycles.h"
#include <stddef.h>

int calc_cycles(int16_t *buffer, int length)
{
    if (buffer == NULL || length < 2) {
        return 0;
    }

    // Calculate the average 
    int32_t sum = 0;
    for (int i = 0; i < length; i++) {
        sum += buffer[i];
    }
    int16_t average = sum / length;

    // Count zero crossings (crossings through the average value)
    int zero_crossings = 0;
    int above_avg = (buffer[0] >= average) ? 1 : 0;

    for (int i = 1; i < length; i++) {
        int current_above = (buffer[i] >= average) ? 1 : 0;
        
        // Detect a crossing when the state changes
        if (current_above != above_avg) {
            zero_crossings++;
            above_avg = current_above;
        }
    }

    // Each complete cycle has 2 zero crossings (positive and negative)
    // Round to nearest integer by adding 1 before dividing by 2
    int cycles = (zero_crossings + 1) / 2;

    return cycles;
}
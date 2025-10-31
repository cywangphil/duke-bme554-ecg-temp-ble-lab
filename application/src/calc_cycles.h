
#ifndef CALC_CYCLES_H
#define CALC_CYCLES_H

#include <stdint.h>

/* Counting zero crossings (transitions through the average value)
    1. buffer Pointer to array of ADC samples (int16_t)
    2. length Number of samples in the buffer
    3. Return: Number of complete cycles (rounded to nearest integer)
 */
int calc_cycles(int16_t *buffer, int length);

#endif
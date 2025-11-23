#include "calc_cycles.h"
#include <stddef.h>

int calc_heart_rate(int16_t *buffer, int length, int sampling_rate_hz)
{
    // Input validation
    if (buffer == NULL || length < 3 || sampling_rate_hz <= 0) {
        return -1;
    }

    // Calculate signal statistics
    int32_t sum = 0;
    int16_t max_val = buffer[0];
    int16_t min_val = buffer[0];
    
    for (int i = 0; i < length; i++) {
        sum += buffer[i];
        if (buffer[i] > max_val) max_val = buffer[i];
        if (buffer[i] < min_val) min_val = buffer[i];
    }
    
    int16_t average = sum / length;
    int16_t amplitude = max_val - min_val;
    
    // Set threshold as 50% above the average (adaptive threshold)
    // To detect R-wave peaks 
    int16_t threshold = average + (amplitude / 4);
    
    // R-wave detection using peak detection
    int r_wave_count = 0;
    int in_peak = 0;  // Flag to prevent counting the same peak multiple times
    int min_samples_between_peaks = sampling_rate_hz / 4;  // ~250ms minimum (240 BPM max)
    int samples_since_last_peak = min_samples_between_peaks;  // Allow first peak immediately
    
    for (int i = 1; i < length - 1; i++) {
        samples_since_last_peak++;
        
        // Detect a peak: current sample is above threshold AND
        // higher than both neighbors (local maximum)
        if (buffer[i] > threshold && 
            buffer[i] > buffer[i-1] && 
            buffer[i] >= buffer[i+1] &&
            !in_peak &&
            samples_since_last_peak >= min_samples_between_peaks) {
            
            r_wave_count++;
            in_peak = 1;
            samples_since_last_peak = 0;
        }
        
        // Exit peak region when we drop below threshold
        if (in_peak && buffer[i] < threshold) {
            in_peak = 0;
        }
    }
    
    // Calculate heart rate
    if (r_wave_count < 1) {
        return 0;  // No heartbeats detected
    }
    
    // Calculate duration in seconds
    float duration_seconds = (float)length / (float)sampling_rate_hz;
    
    // Calculate BPM: (beats / seconds) * 60
    int heart_rate_bpm = (int)((r_wave_count * 60.0f) / duration_seconds + 0.5f);
    
    return heart_rate_bpm;
}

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
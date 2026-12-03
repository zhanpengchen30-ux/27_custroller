#include "limit_filter.h"

float Math_Clamp(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}

float Math_Ramp(float target, float current, float step_max) {
    float diff = target - current;
    if (diff > step_max)  return current + step_max;
    if (diff < -step_max) return current - step_max;
    return target;
}

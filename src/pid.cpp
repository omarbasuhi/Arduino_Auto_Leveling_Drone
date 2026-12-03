#include "pid.h"

static inline float clampf(float v, float limit) {
  if (v >  limit) return  limit;
  if (v < -limit) return -limit;
  return v;
}

float pid_update(PidController &c, float input, float setpoint) {
  const float error = input - setpoint;

  c.i_mem = clampf(c.i_mem + c.gains.i * error, c.gains.limit);

  const float out = c.gains.p * error + c.i_mem + c.gains.d * (error - c.last_error);
  c.output     = clampf(out, c.gains.limit);
  c.last_error = error;
  return c.output;
}

void pid_reset(PidController &c) {
  c.i_mem = 0;
  c.last_error = 0;
  c.output = 0;
}

void pid_reset_integral(PidController &c) {
  c.i_mem = 0;
}

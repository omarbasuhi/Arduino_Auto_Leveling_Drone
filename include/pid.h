#pragma once
#include "config.h"

struct PidController {
  PidGains gains;
  float i_mem;
  float last_error;
  float output;
};

float pid_update(PidController &c, float input, float setpoint);
void  pid_reset(PidController &c);
void  pid_reset_integral(PidController &c);

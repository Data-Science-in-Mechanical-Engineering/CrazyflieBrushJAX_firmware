#include <stdbool.h>
#include <stdint.h>

#include "controller.h"
#include "nn.h"

bool isInit = false;

static inline int16_t saturateUnsignedInt16(float in)
{
  // don't use INT16_MIN, because later we may negate it, which won't work for that value.
  if (in > UINT16_MAX)
    return UINT16_MAX;
  if (in < 0)
    return 0;
  else
    return (uint16_t) in;
}


void controllerNNInit(const float updateDt)
{
  if(isInit)
    return;

  isInit = true;
}

bool controllerNNTest()
{
  return isInit;
}

void controllerNN(control_t *control, 
                 const setpoint_t *setpoint,
                 const sensorData_t *sensors,
                 const state_t *state,
                 const stabilizerStep_t stabilizerStep)
{
    float input[13];
    // position
    input[0] = state->position.x - setpoint->position.x;
    input[1] = state->position.y - setpoint->position.y;
    input[2] = state->position.z - setpoint->position.z + 1;

    // velocity
    input[3] = state->velocity.x;
    input[4] = state->velocity.y;
    input[5] = state->velocity.z; 
    
    // quaternions
    input[6] = state->attitudeQuaternion.w;
    input[7] = state->attitudeQuaternion.x;
    input[8] = state->attitudeQuaternion.y;
    input[9] = state->attitudeQuaternion.z;

    // gyro
    input[10] = sensors->gyro.x * 3.1415926535f / 180.0f; // Convert to radians
    input[11] = sensors->gyro.y * 3.1415926535f / 180.0f;
    input[12] = sensors->gyro.z * 3.1415926535f / 180.0f;

    // Call the neural network inference function (to be implemented)
    float output[4];

    forward(input, output);

    control->controlMode = controlModeDirect;
    control->motor_pwm.m1 = saturateUnsignedInt16(output[0] * 100000);
    control->motor_pwm.m2 = saturateUnsignedInt16(output[1] * 100000);
    control->motor_pwm.m3 = saturateUnsignedInt16(output[2] * 100000);
    control->motor_pwm.m4 = saturateUnsignedInt16(output[3] * 100000);
}

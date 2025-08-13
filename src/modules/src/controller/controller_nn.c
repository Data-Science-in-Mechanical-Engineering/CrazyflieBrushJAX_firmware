#include <stdbool.h>
#include <stdint.h>
#include <string.h> // memcpy

#include "pm.h"

#include "controller.h"
#include "nn.h"
#include "param.h"

static bool isInit = false;
static int counter = 0;
static float input_1[4];
static float input_2[4];

static uint16_t param_m4_ = 20000; // Default value for motor 4 PWM

static control_t current_control;

// Low pass on the BatteryVoltage
static float b = 0.01f; // 0.2f = Convergence (95%) in ~10 steps = ~20ms
static float supplyVoltage = 4.2;

#define NUM_NN_INPUTS (15 * 6 + 10 * 4 + 3 + 1)
static float input[NUM_NN_INPUTS] = {0.0f};
static float input_normalized[NUM_NN_INPUTS] = {0.0f};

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
  // control->controlMode = controlModeDirect;
  // control->motor_pwm.m1 = 0;
  // control->motor_pwm.m2 = 0;
  // control->motor_pwm.m3 = 0;
  // control->motor_pwm.m4 = param_m4_;
  // return;
  if (counter == 0) {
    // rotate the input buffer - use signed int to avoid infinite loop
    for (int16_t i = 5 * 15 - 1; i >= 0; i--) {
      input[i+15] = input[i];
    }

    // position
    input[0] = state->position.x;
    input[1] = state->position.y;
    input[2] = state->position.z;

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

    input[13* 6 + 0] = setpoint->position.x;
    input[13* 6 + 1] = setpoint->position.y;
    input[13* 6 + 2] = setpoint->position.z;

    supplyVoltage = supplyVoltage + b*(pmGetBatteryVoltage() - supplyVoltage);
    input[13* 6 + 3] = 4.2f / supplyVoltage;

    for (int i = 0; i < NUM_NN_INPUTS; i++) {
      input_normalized[i] = (input[i] - input_mean[i]) / input_std[i];
    }

    // input[13] = input_1[0];
    // input[14] = input_1[1];
    // input[15] = input_1[2];
    // input[16] = input_1[3];

    // input[17] = input_2[0];
    // input[18] = input_2[1];
    // input[19] = input_2[2];
    // input[20] = input_2[3];

    // Call the neural network inference function
    float output[16];  // The network outputs 16 values from the final layer

    forward(input_normalized, output);

    control->controlMode = controlModeDirect;
    control->motor_pwm.m1 = saturateUnsignedInt16(((output[0] + 1) / 2.0f) * UINT16_MAX);
    control->motor_pwm.m2 = saturateUnsignedInt16(((output[1] + 1) / 2.0f) * UINT16_MAX);
    control->motor_pwm.m3 = saturateUnsignedInt16(((output[2] + 1) / 2.0f) * UINT16_MAX);
    control->motor_pwm.m4 = saturateUnsignedInt16(((output[3] + 1) / 2.0f) * UINT16_MAX);

    for (int16_t i = 6 * 15 + 10*4 - 1; i>= 6 * 15; i--) {
      input[i+4] = input[i];
    }

    input[6 * 15 + 0] = ((output[0] + 1) / 2.0f);
    input[6 * 15 + 1] = ((output[1] + 1) / 2.0f);
    input[6 * 15 + 2] = ((output[2] + 1) / 2.0f);
    input[6 * 15 + 3] = ((output[3] + 1) / 2.0f);

    memcpy(&current_control, control, sizeof(control_t));
  } else {
    memcpy(control, &current_control, sizeof(control_t));
  }
  counter++;
  counter %= 4;
}

PARAM_GROUP_START(pwm)
/**
 * @brief Proportional gain for the PID roll controller
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, pwm_m4, &param_m4_)

PARAM_GROUP_STOP(pwm)

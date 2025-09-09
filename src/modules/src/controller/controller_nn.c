#include <stdbool.h>
#include <stdint.h>
#include <string.h> // memcpy
#include <math.h>

#include "pm.h"

#include "controller.h"
#include "nn.h"
#include "param.h"

static bool isInit = false;
static int counter = 0;
static int real_counter = 0;

static uint16_t param_m4_ = 20000; // Default value for motor 4 PWM
static uint16_t maneuver = 0; // Default value for maneuver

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

#define SIMPLE_CONTROLLER 1


void controllerNNInit(const float updateDt)
{
  real_counter = 0;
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
                 const stabilizerStep_t stabilizerStep) {

  supplyVoltage = supplyVoltage + b*(pmGetBatteryVoltage() - supplyVoltage);
  
  if (maneuver == 1) {
    if (real_counter >= 900 && real_counter < 1100) {
      control->controlMode = controlModeDirect;
      control->motor_pwm.m2 = saturateUnsignedInt16((0.5f + cosf(real_counter / 1000.0f * 2 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m3 = saturateUnsignedInt16((0.5f - cosf(real_counter / 1000.0f * 1 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m4 = saturateUnsignedInt16((0.5f + cosf(real_counter / 1000.0f * 4 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m1 = saturateUnsignedInt16((0.5f - cosf(real_counter / 1000.0f * 3 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      real_counter++;
      return;
    } else {
      if (real_counter >= 1000) {
        real_counter = -3000;
        return;
      }
    }
  }

  if (maneuver == 2) {
    if (real_counter >= 900 && real_counter < 1100) {
      control->controlMode = controlModeDirect;
      control->motor_pwm.m1 = saturateUnsignedInt16((0.5f + cosf(real_counter / 1000.0f * 2 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m2 = saturateUnsignedInt16((0.5f - cosf(real_counter / 1000.0f * 1 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m3 = saturateUnsignedInt16((0.5f + cosf(real_counter / 1000.0f * 4 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      control->motor_pwm.m4 = saturateUnsignedInt16((0.5f - cosf(real_counter / 1000.0f * 3 * 3.14159f * 1) * 0.2f) * UINT16_MAX);
      real_counter++;
      return;
    } else {
      if (real_counter >= 1000) {
        real_counter = -3000;
        return;
      }
    }
  }

  if (maneuver == 3) {
    if (real_counter >= 900 && real_counter < 1300) {
      control->controlMode = controlModeDirect;
      control->motor_pwm.m1 = 60000;
      control->motor_pwm.m2 = 20000;
      control->motor_pwm.m3 = 60000;
      control->motor_pwm.m4 = 20000;
      real_counter++;
      return;
    } else {
      if (real_counter >= 1000) {
        real_counter = -3000;
        return;
      }
    }
  }

  if (counter == 0) {
    // rotate the input buffer - use signed int to avoid infinite loop
    for (int16_t i = 5 * 15 - 1; i >= 0; i--) {
      input[i+15] = input[i];
    }

    // position
    #if SIMPLE_CONTROLLER
      input[0] = state->position.x - setpoint->position.x;
      input[1] = state->position.y - setpoint->position.y;
      input[2] = state->position.z - (setpoint->position.z - 1.0f);
    #else
      input[0] = state->position.x;
      input[1] = state->position.y;
      input[2] = state->position.z;
    #endif

    // velocity
    input[3] = state->velocity.x;
    input[4] = state->velocity.y;
    input[5] = state->velocity.z; 
    
    // quaternions
    // Convert quaternions to rotation matrix elements
    float w = state->attitudeQuaternion.w;
    float x = state->attitudeQuaternion.x;
    float y = state->attitudeQuaternion.y;
    float z = state->attitudeQuaternion.z;

    // First two columns of rotation matrix (3x3 matrix)
    input[6] = 1.0f - 2.0f * (y * y + z * z);  // R11 (column 1, row 1)
    input[7] = 2.0f * (x * y - w * z);         // R12 (column 2, row 1)
    input[8] = 2.0f * (x * y + z * w);         // R21 (column 1, row 2)
    input[9] = 1.0f - 2.0f * (x * x + z * z); // R22 (column 2, row 2)
    input[10] = 2.0f * (x * z - w * y);         // R31 (column 1, row 3)
    input[11] = 2.0f * (y * z + w * x);        // R32 (column 2, row 3)

    // gyro
    input[12] = sensors->gyro.x * 3.1415926535f / 180.0f; // Convert to radians
    input[13] = sensors->gyro.y * 3.1415926535f / 180.0f;
    input[14] = sensors->gyro.z * 3.1415926535f / 180.0f;

    #if SIMPLE_CONTROLLER
      input[NUM_NN_INPUTS-4] = 0.0f;
      input[NUM_NN_INPUTS-3] = 0.0f;
      input[NUM_NN_INPUTS-2] = 1.0f;
    #else
      input[NUM_NN_INPUTS-4] = setpoint->position.x;
      input[NUM_NN_INPUTS-3] = setpoint->position.y;
      input[NUM_NN_INPUTS-2] = setpoint->position.z;
    #endif

    input[NUM_NN_INPUTS-1] = 4.2f / supplyVoltage; // 4.2f / supplyVoltage;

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

    forward_(input_normalized, output);

    control->controlMode = controlModeDirect;
    control->motor_pwm.m1 = saturateUnsignedInt16(((output[0] + 1) / 2.0f + cosf(real_counter / 1000.0f * 2 * 3.14159f * 3) * 0.0f) * UINT16_MAX); // Add some variation to the output
    control->motor_pwm.m2 = saturateUnsignedInt16(((output[1] + 1) / 2.0f - cosf(real_counter / 1000.0f * 2 * 3.14159f * 3) * 0.0f) * UINT16_MAX);
    control->motor_pwm.m3 = saturateUnsignedInt16(((output[2] + 1) / 2.0f) * UINT16_MAX);
    control->motor_pwm.m4 = saturateUnsignedInt16(((output[3] + 1) / 2.0f) * UINT16_MAX);

    for (int16_t i = 6 * 15 + 9*4 - 1; i>= 6 * 15; i--) {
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
  real_counter++;
  counter %= 4;
}

PARAM_GROUP_START(pwm)
/**
 * @brief Proportional gain for the PID roll controller
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, pwm_m4, &param_m4_)

PARAM_GROUP_STOP(pwm)


PARAM_GROUP_START(maneuver)
/**
 * @brief Proportional gain for the PID roll controller
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, maneuver, &maneuver)

PARAM_GROUP_STOP(maneuver)

#include <stdbool.h>
#include <stdint.h>
#include <string.h> // memcpy
#include <math.h>

#include "pm.h"

#include "controller.h"
#include "stabilizer.h"
#include "nn_flip.h"
#include "param.h"
#include "log.h"


#define DEG_TO_RAD(X) ((X) * 3.1415926535f / 180.0f)

static bool isInit = false;
static int counter = 0;
static int current_time = 0;

static control_t current_control;


// Low pass on the BatteryVoltage
static float b = 0.01f; // 0.2f = Convergence (95%) in ~10 steps = ~20ms
static float supplyVoltage = 4.2;

#define NUM_NN_FLIP_INPUTS (15 * 6 + 10 * 4 + 1 + 1 + 1)
static float input[NUM_NN_FLIP_INPUTS] = {0.0f};
static float input_normalized[NUM_NN_FLIP_INPUTS] = {0.0f};

float pitch_rate = -360.0f; // deg/s
float target_vel = 0.65f; // m/s
float current_target_pitch_rate; // deg/s
float current_target_vel = 0.0f; // m/s
uint16_t switching_point1 = 300;
uint16_t switching_point2 = 200;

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


void controllerNNFlipInit(const float updateDt)
{
  current_time = 0;
  current_target_pitch_rate = pitch_rate;
  current_target_vel = target_vel;
  if(isInit)
    return;

  isInit = true;
}

bool controllerNNFlipTest()
{
  return isInit;
}

void controllerNNFlip(control_t *control, 
                 const setpoint_t *setpoint,
                 const sensorData_t *sensors,
                 const state_t *state,
                 const stabilizerStep_t stabilizerStep)
{
  // after 1 sec, set controller type back to NN to catch drone
  if (current_time > switching_point1) {
    current_target_pitch_rate = 0.0f;
    current_target_vel = 0.0f;
  }
  if (current_time > switching_point2 + switching_point1) {
      controllerSetType(ControllerTypeNN);
  }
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

    input[NUM_NN_FLIP_INPUTS-3] = DEG_TO_RAD(current_target_pitch_rate);
    input[NUM_NN_FLIP_INPUTS-2] = current_target_vel;

    supplyVoltage = supplyVoltage + b*(pmGetBatteryVoltage() - supplyVoltage);
    input[NUM_NN_FLIP_INPUTS-1] = 4.2f / supplyVoltage; // 4.2f / supplyVoltage;

    for (int i = 0; i < NUM_NN_FLIP_INPUTS; i++) {
      input_normalized[i] = (input[i] - input_mean_flip[i]) / input_std_flip[i];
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

    forward_flip(input_normalized, output);

    control->controlMode = controlModeDirect;
    control->motor_pwm.m1 = saturateUnsignedInt16(((output[0] + 1) / 2.0f) * UINT16_MAX);
    control->motor_pwm.m2 = saturateUnsignedInt16(((output[1] + 1) / 2.0f) * UINT16_MAX);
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
  current_time++;
  counter %= 4;
}



PARAM_GROUP_START(flip)

/**
 * @brief pitch rate in deg/s
 */
PARAM_ADD(PARAM_FLOAT | PARAM_PERSISTENT, pitch_rate, &pitch_rate)

/**
 * @brief target velocity in m/s
 */
PARAM_ADD(PARAM_FLOAT | PARAM_PERSISTENT, target_vel, &target_vel)

/**
 * @brief switch from pitch rate to zero pitch rate (duration of pitch rate in ms)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, switching_point1, &switching_point1)

/**
 * @brief switch from zero pitch rate to stabilizing controller (duration of catch in ms)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, switching_point2, &switching_point2)

PARAM_GROUP_STOP(flip)


LOG_GROUP_START(flip)

/**
 * @brief target pitch rate in deg/s
 */
LOG_ADD_CORE(LOG_FLOAT, pitch_rate, &pitch_rate)

/**
 * @brief target velocity in m/s
 */
LOG_ADD_CORE(LOG_FLOAT, target_vel, &target_vel)

LOG_GROUP_STOP(flip)



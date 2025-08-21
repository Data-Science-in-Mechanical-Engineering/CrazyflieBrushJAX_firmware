#ifndef CONTROLLER_NN_FLIP_H
#define CONTROLLER_NN_FLIP_H

#include <stdint.h>
#include "controller.h"


void controllerNNFlipInit();

bool controllerNNFlipTest();

void controllerNNFlip(control_t *control, 
                 const setpoint_t *setpoint,
                 const sensorData_t *sensors,
                 const state_t *state,
                 const stabilizerStep_t stabilizerStep);

#endif // CONTROLLER_NN_FLIP_H

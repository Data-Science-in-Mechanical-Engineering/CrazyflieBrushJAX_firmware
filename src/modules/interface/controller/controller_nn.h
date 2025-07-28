#ifndef CONTROLLER_NN_H
#define CONTROLLER_NN_H

#include <stdint.h>
#include "controller.h"


void controllerNNInit(const float updateDt);

bool controllerNNTest();

void controllerNN(control_t *control, 
                 const setpoint_t *setpoint,
                 const sensorData_t *sensors,
                 const state_t *state,
                 const stabilizerStep_t stabilizerStep);

#endif // CONTROLLER_NN_H

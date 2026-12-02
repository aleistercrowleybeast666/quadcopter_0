#ifndef __FLIGHT_PROFILE_H
#define __FLIGHT_PROFILE_H

#include "flight_control.h"

typedef struct {
    AttitudeConfig attitude;
    ImuCalibration imu;
    FlightControlConfig control;
} FlightProfile;

/* Synthetic plant only. Board commissioning must supply measured parameters. */
const FlightProfile *FlightProfile_GetSimulation(void);

#endif

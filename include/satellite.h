#ifndef SATELLITE_H
#define SATELLITE_H

#include "vector_math.h"
#include "scenerio.h"
#include <math.h>


/**
 * STRUCTS
 */

typedef union AttitudeState_t{
  struct {
    Vector3 mrp;
    Vector3 B__omega;
  };
  double x[6];
} AttitudeState; // Attitude of s/c in Body frame rel inertial frame

typedef union OrbitalState_t{
  struct {
    Vector3 r;
    Vector3 r_dot;
  };
  double x[6];
} OrbitalState; // Position of s/c relative to inertial frame

typedef struct Satellite_t {
  const OrbitalParam *orbit_param; // Orbital parameters do not change in this example
  AttitudeState *state;            // Using pointer, so that integrator is easier
  OrbitalState *orbital_state;     // TODO: Include this init etc.
} Satellite; // Satellite


/**
 * CONSTANTS
 */

extern const AttitudeState LMO_INITIAL_ATTITUDE; // TODO: This probably should live somewhere else

/**
 * FUNCTIONS
 */
Satellite satellite__init(const OrbitalParam *params, AttitudeState *initial_state, OrbitalState *temp);

void satellite__set_attitude_state(Satellite *sat, AttitudeState *state);

void satellite__set_orbital_state(Satellite *sat, double time__s);

#endif

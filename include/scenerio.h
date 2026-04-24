#ifndef SCENERIO_H
#define SCENERIO_H

#include "vector_math.h"
#include <math.h>

#define DEG2RAD(theta_deg) (theta_deg * (M_PI / 180.0))


//#define THETA_DOT(orbital_radius) (sqrt(MARS_MU / (pow(orbital_radius, 3))))
// Computed manually:
//#define LMO_THETA_DOT 0.000884796725766710
//#define GMO_THETA_DOT 0.000070900261374957
#define LMO_THETA_DOT 0.0008847863961261384
#define GMO_THETA_DOT 7.089943364334884e-05

#define LMO_I11 10.0 // m // #define LMO_I11 1.0e-5 // KM
#define LMO_I22  5.0      // #define LMO_I22 5.0e-6
#define LMO_I33  7.5      // #define LMO_I33 7.5e-6

/**
 * STRUCTS
 */

typedef struct OrbitalParam_t {
  double right_ascension;       // [rad]
  double inclination;           // [rad]
  double initial_true_latitude; // [rad]
  double d_dt_true_latitude;    // [rad*s-1]
  double orbital_radius;        // [km]
} OrbitalParam;


/**
 * CONSTANTS
 */

/* Mars-specific constants */
extern const double MARS_MU;          // Mars gravitational constant; [km3*s-2]
extern const double MARS_RADIUS;      // Radius of Mars; [km]

/* Physical parameters of LMO Satellite */
extern const Matrix33 B__LMO_I;     // LMO Spacecraft inertia tensor; [kg*km2]
extern const Matrix33 B__LMO_INV_I; // Inverse of LMO Spacecraft inertia tensor; [kg*km2]

/* Orbital parameters for each Satellite */
extern const OrbitalParam LMO_PARAM;  // LMO Parameters
extern const OrbitalParam GMO_PARAM;  // GMO Parameters

/**
 * FUNCTIONS
 */
double true_latitude_at_time_(double time__s, OrbitalParam *param);


#endif

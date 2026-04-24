#ifndef ATTITUDE_DYNAMICS_CTRL_H
#define ATTITUDE_DYNAMICS_CTRL_H

#include "vector_math.h"
#include "satellite.h"
#include <math.h>
#include <stdbool.h>


/**
 * STRUCTS
 */

typedef struct Satellite_t Satellite;
// NOTE: Adding this term allows referencing struct without
// creating a circular dependency on satellite.h

typedef enum PointingState_t{
    INVALID_POINT = -1, // Not a recognized state; no state
    NADIR_POINT   =  0, // Conducting science; the standard state
    GMO_POINT     =  1, // Radio comms state
    SUN_POINT     =  2  // Charging State
} PointingState;


/**
 * CONSTANTS
 */
extern const double GAIN_P;
extern const double GAIN_K;


/**
 * FUNCTIONS
 */

// TODO: NOTE Review all function defs;
// Only specify const in cases where passing by ref.
// Specifying for const for PBV is redundant.

void mrp2shadow_set(Vector3 *mrp_ptr);

bool gmo_visible(Vector3 *lmo_position, Vector3 *gmo_position);

bool lmo_in_sun(Vector3 *lmo_position);

PointingState evaluate_pointing_state(Satellite *lmo_satellite, Satellite *gmo_satellite);

PointingState lmo_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

PointingState point_sun_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

PointingState point_nadir_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

PointingState point_gmo_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

PointingState zero_u_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

PointingState fixed_u_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input);

void get_tracking_error(Satellite *sat, AttitudeState *target_state, AttitudeState *tracking_error);

void mrp__pointing_error(Satellite *sat, Vector3 *target_point, Vector3 *pointing_error);

void body__rate_error(Satellite *sat, Vector3 *B__target_rate, Vector3 *B__rate_error);

void current_dcm_BN(Satellite *sat, Matrix33 *dcm_BN);

void lmo_control_law(Satellite *lmo_satellite, AttitudeState *target_state, Vector3 *control_input);

int select_target(PointingState desired_state, double time__s, Satellite *lmo_sat,  Satellite *gmo_sat, AttitudeState *target_state);

void set_target(Satellite *lmo_sat, const Matrix33 *dcm, const Vector3 *inertial__omega_r_relN, AttitudeState *target_state);

void set_target_nadir(double time__s, Satellite *lmo_sat, AttitudeState *target_state);

void set_target_gmo(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, AttitudeState *target_state);

void set_target_sun(double time__s, Satellite *lmo_sat, AttitudeState *target_state);

void dcm2mrp(const Matrix33 *dcm, Vector3 *mrp);

Vector3 compute_mrp_dot(AttitudeState *state_ptr);

Vector3 compute_omega_dot(AttitudeState *state_ptr, Vector3 *control_input);

void body__angular_momentum(Satellite *sat, Vector3 *B__H);

double __kinetic_energy(Satellite *sat);

#endif

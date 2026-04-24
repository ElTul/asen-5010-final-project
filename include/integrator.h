#ifndef INTEGRATOR_H
#define INTEGRATOR_H

#include "satellite.h"
#include "vector_math.h"
#include "attitude_dynamics_ctrl.h"


/**
 * STRUCTS
 */


/**
 * CONSTANTS
 */


/**
 * FUNCTIONS
 */

double integrate_fixed_step(Satellite *lmo_satellite, Satellite *gmo_satellite, PointingState ctrl_func(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input), double dt, double t_max, char *out_file);

AttitudeState lmo_state_propagator(AttitudeState *state_ptr, double time, Vector3 *control_input);

void rk4_integrator(AttitudeState integ_func(AttitudeState *state_ptr, double time, Vector3 *control_input), double t_n, double dt, Vector3 *control_input, AttitudeState *state_n, AttitudeState *state_n_prime);

void _dt_mul_state(double dt, AttitudeState *dxdt, AttitudeState *dx);

AttitudeState* _sum_states(AttitudeState *dxdt0, double scale, AttitudeState *dxdt1, AttitudeState *dxdtr);

#endif

#include "integrator.h"
#include "attitude_dynamics_ctrl.h"
#include "satellite.h"
#include "scenerio.h"

#include <math.h>
#include <stdio.h>


double integrate_fixed_step(Satellite *lmo_satellite, Satellite *gmo_satellite, PointingState ctrl_func(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input), double dt, double t_max, char *out_file) {
  // Pass ctrl_func; nominally would be lmo_controller()
  
  FILE *F_PTR = fopen(out_file, "w");
  if (F_PTR == NULL) {
    printf("Failed to create validation file");
    return -1.0;
  }

  fprintf(F_PTR, "epoch [~], time [s], mrp1_b/n [~], mrp2_b/n [~], mrp3_b/n [~], omega1_b/n [rad/s], omega2_b/n [rad/s], omega3_b/n [rad/s], mrp1_b/r [~], mrp2_b/r [~], mrp3_b/r [~], omega1_b/r [rad/s], omega2_b/r [rad/s], omega3_b/r [rad/s], u1, u2, u3, commanded_point_state [~], n2 [km], delta_theta [rad]\n");


  *(lmo_satellite->state) = LMO_INITIAL_ATTITUDE;
  mrp2shadow_set(&(lmo_satellite->state->mrp));


  Vector3 control_input;
  double t_n;
  int n = 0;

  PointingState commanded_state;
  AttitudeState target_state;
  AttitudeState tracking_error;

  while (true) {
    t_n = n*dt;

    fprintf(F_PTR, "%d, %.12f, ", n++, t_n);


    satellite__set_orbital_state(gmo_satellite, t_n);
    satellite__set_orbital_state(lmo_satellite, t_n);
    
    for (int idx = 0; idx < 6; idx++)
      fprintf(F_PTR, "%.12f, ", lmo_satellite->state->x[idx]);


    select_target(commanded_state, t_n, lmo_satellite, gmo_satellite, &target_state);
    get_tracking_error(lmo_satellite, &target_state, &tracking_error);

    for (int idx = 0; idx < 6; idx++)
      fprintf(F_PTR, "%.12f, ", tracking_error.x[idx]);

    
    commanded_state = ctrl_func(t_n, lmo_satellite, gmo_satellite, &control_input);

    for (int idx = 0; idx < 3; idx++)
      fprintf(F_PTR, "%.12f, ", control_input.d[idx]);

    double r_lmo_dot_r_gmo = vec3_dot(&(lmo_satellite->orbital_state->r), &(gmo_satellite->orbital_state->r));
    double norm_r_lmo = vec3_2norm(&(lmo_satellite->orbital_state->r));
    double norm_r_gmo = vec3_2norm(&(gmo_satellite->orbital_state->r));

    double cos_theta_lmo_gmo = r_lmo_dot_r_gmo / (norm_r_lmo*norm_r_gmo);


    fprintf(F_PTR, "%d, %.12f, %.12f\n", commanded_state, lmo_satellite->orbital_state->r.v20, acos(cos_theta_lmo_gmo));

    // ^^^ RETREVING CURRENT STATE ^^^


    if (t_n >= t_max) // Check if integration is complete
      break;


    // VVV PROPIGATION STEP VVV

    rk4_integrator(lmo_state_propagator, t_n, dt, &control_input, (lmo_satellite->state), (lmo_satellite->state)); // Updating state in place

    // Correcting mrp if necessary; cannot be added to rk4_integrator
    // b/c will mess with integration
    mrp2shadow_set(&(lmo_satellite->state->mrp));
  }

  fclose(F_PTR);

  return t_n;
}


AttitudeState lmo_state_propagator(AttitudeState *state_ptr, double time, Vector3 *control_input) {
  // Mimicing call order of ode45
  // time input is not strictly necessary

  AttitudeState dxdt = {
    .mrp      = compute_mrp_dot(state_ptr),
    .B__omega = compute_omega_dot(state_ptr, control_input),
  };
  return dxdt;
}


void rk4_integrator(AttitudeState integ_func(AttitudeState *state_ptr, double time, Vector3 *control_input), double t_n, double dt, Vector3 *control_input, AttitudeState *state_n, AttitudeState *state_n_prime) {
  // Used to determine how to pass a function as a paramerter. https://stackoverflow.com/questions/9410/how-do-you-pass-a-function-as-a-parameter-in-c
  // TODO: Consider modying integ func to pass by ref. state_n, state_n_prime

  AttitudeState state_n_prime_local; // Note that I also use this vector for interem calculations.

  double dt_2 = 0.5 * dt;
  double div_six = 1.0 / 6.0;


  AttitudeState k1 = integ_func(state_n, t_n, control_input);
  _dt_mul_state(dt, &k1, &k1);


  AttitudeState k2 = integ_func((_sum_states(state_n, 0.5, &k1, &state_n_prime_local)), (t_n + dt_2), control_input);
  _dt_mul_state(dt, &k2, &k2);


  AttitudeState k3 = integ_func((_sum_states(state_n, 0.5, &k2, &state_n_prime_local)), (t_n + dt_2), control_input);
  _dt_mul_state(dt, &k3, &k3);


  AttitudeState k4 = integ_func((_sum_states(state_n, 1.0, &k3, &state_n_prime_local)), (t_n + dt), control_input);
  _dt_mul_state(dt, &k4, &k4);


  for (int idx=0; idx < 6; idx++)
    state_n_prime_local.x[idx] = state_n->x[idx] + div_six*(k1.x[idx] + 2*(k2.x[idx] + k3.x[idx]) + k4.x[idx]);

  *state_n_prime = state_n_prime_local;
}


void _dt_mul_state(double dt, AttitudeState *dxdt, AttitudeState *dx) {
  for (int idx=0; idx < 6; idx++)
    dx->x[idx] = dt*dxdt->x[idx];
}


AttitudeState* _sum_states(AttitudeState *dxdt0, double scale, AttitudeState *dxdt1, AttitudeState *dxdtr) {
  for (int idx=0; idx < 6; idx++)
    dxdtr->x[idx] = dxdt0->x[idx] + scale*dxdt1->x[idx];

  return dxdtr;
}

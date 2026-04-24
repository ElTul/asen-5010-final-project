#include "attitude_dynamics_ctrl.h"
#include "vector_math.h"
#include "satellite.h"
#include "dcm_definitions.h"

#include <math.h>
#include <stdbool.h>


const double GAIN_P = 1.0 / 6.0;
const double GAIN_K = 1.0 / 180.0;


void mrp2shadow_set(Vector3 *mrp_ptr) {
  // NOTE: Using x2y for mapping function names
  double mrp_norm_sqrd = vec3_dot(mrp_ptr, mrp_ptr);


  // NOTE: techincially should be checking norm(mrp) > 1.
  // HOWEVER, norm(mrp)^2 > 1 yields the same result

  // Consider ternary operator here?
  if (mrp_norm_sqrd > 1) {

    // Passing in the initial mrp, and multiplying by shadow mapping value.
    // NOTE: Division by zero is not an issue in this case.
    vec3_divs(mrp_ptr, (-mrp_norm_sqrd), mrp_ptr);
  }
}


bool gmo_visible(Vector3 *lmo_position, Vector3 *gmo_position) {
  // Project document states that position vectors must have an angular difference
  //   of less than 35 degrees for communication to be established.
  // This can be accompilished using the dot product.
  double THRESHOLD = cos(DEG2RAD(35));

  double r_lmo_dot_r_gmo = vec3_dot(lmo_position, gmo_position);
  double norm_r_lmo = vec3_2norm(lmo_position);
  double norm_r_gmo = vec3_2norm(gmo_position);

  double cos_theta_lmo_gmo = r_lmo_dot_r_gmo / (norm_r_lmo*norm_r_gmo);

  // IF cosine is greater than the threshold,
  // this means the s/c are within 35 degrees
  // of each other.

  return (cos_theta_lmo_gmo > THRESHOLD);
}


bool lmo_in_sun(Vector3 *lmo_position) {
  // LMO is in sun IF it is in front of mars OR
  // norm of n1 and n3 components > radius of mars.

  //return (lmo_position->v20 >= 0 || sqrt(lmo_position->v10*lmo_position->v10 + lmo_position->v30*lmo_position->v30) > MARS_RADIUS);

  // NOTE project assignment states only to consider if n_2 is positive
  return (lmo_position->v20 >= 0);
}


PointingState evaluate_pointing_state(Satellite *lmo_satellite, Satellite *gmo_satellite) {
  // TODO: Consider implementing the following global flags:
  // bool in_eclipse_flag
  // bool gmo_visible_flag


  bool in_sun_flag = lmo_in_sun(&(lmo_satellite->orbital_state->r));

  if (in_sun_flag)
    return SUN_POINT;


  bool gmo_visible_flag = gmo_visible(&(lmo_satellite->orbital_state->r), &(gmo_satellite->orbital_state->r));

  if (gmo_visible_flag) {
    return GMO_POINT;
  } else {
    return NADIR_POINT;
  }
}


PointingState lmo_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  PointingState desired_state = evaluate_pointing_state(lmo_satellite, gmo_satellite);

  AttitudeState target_state;
  select_target(desired_state, times__s, lmo_satellite,  gmo_satellite, &target_state);

  lmo_control_law(lmo_satellite, &target_state, control_input);
  return desired_state;
}


PointingState point_sun_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  AttitudeState target_state;
  select_target(SUN_POINT, times__s, lmo_satellite,  gmo_satellite, &target_state);

  lmo_control_law(lmo_satellite, &target_state, control_input);
  return SUN_POINT;
};


PointingState point_nadir_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  AttitudeState target_state;
  select_target(NADIR_POINT, times__s, lmo_satellite,  gmo_satellite, &target_state);

  lmo_control_law(lmo_satellite, &target_state, control_input);
  return NADIR_POINT;
};


PointingState point_gmo_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  AttitudeState target_state;
  select_target(GMO_POINT, times__s, lmo_satellite,  gmo_satellite, &target_state);

  lmo_control_law(lmo_satellite, &target_state, control_input);
  return GMO_POINT;
};


PointingState zero_u_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  //*control_input = ZERO_VEC;
  vec3_copy(&ZERO_VEC, control_input);
  return INVALID_POINT;
}

  
PointingState fixed_u_controller(double times__s, Satellite *lmo_satellite, Satellite *gmo_satellite, Vector3 *control_input) {
  Vector3 u_vec = {
    .d = {0.01, -0.01, 0.02}
  };

  //*control_input = u_vec;
  vec3_copy(&u_vec, control_input);
  return INVALID_POINT;
}


void get_tracking_error(Satellite *sat, AttitudeState *target_state, AttitudeState *tracking_error) {
  //AttitudeState tracking_error; // sigma B/R and B omega B/R
  // Passing by ref

  mrp__pointing_error(sat, &(target_state->mrp), &(tracking_error->mrp));
  body__rate_error(sat, &(target_state->B__omega), &(tracking_error->B__omega));
}


void mrp__pointing_error(Satellite *sat, Vector3 *target_point, Vector3 *pointing_error) {
  // Equation 3.158
  Vector3 *current_point = &(sat->state->mrp);

  double bn_dot_bn = vec3_dot(current_point, current_point);
  double rn_dot_rn = vec3_dot(target_point, target_point);
  double rn_dot_bn = vec3_dot(target_point, current_point);

  double denominator = 1.0 + bn_dot_bn * rn_dot_rn + 2.0 * rn_dot_bn;

  Vector3 neumerator1;
  vec3_muls(current_point, (1.0 - rn_dot_rn), &neumerator1);

  Vector3 neumerator2;
  vec3_muls(target_point, (bn_dot_bn - 1.0), &neumerator2);

  Vector3 neumerator3;
  vec3_cross(current_point, target_point, &neumerator3);
  vec3_muls(&neumerator3, 2.0, &neumerator3);


  vec3_addv(&neumerator1, &neumerator2, pointing_error);
  vec3_addv(&neumerator3, pointing_error, pointing_error);

  vec3_divs(pointing_error, denominator, pointing_error);

  mrp2shadow_set(pointing_error);
}


void body__rate_error(Satellite *sat, Vector3 *B__target_rate, Vector3 *B__rate_error) {
  Vector3 B__current_rate = sat->state->B__omega;
  vec3_subv(&B__current_rate, B__target_rate, B__rate_error);
}


void current_dcm_BN(Satellite *sat, Matrix33 *dcm_BN) {
  // Developing this based on equation 3.152 in the book.
  Vector3 *sat_mrp = &(sat->state->mrp);

  double mrp_sqrd = vec3_dot(sat_mrp, sat_mrp);

  Matrix33 mrp_ssm = {
    .d = {
        0.0          , -(sat_mrp->v30),  (sat_mrp->v20),
       (sat_mrp->v30),   0.0          , -(sat_mrp->v10),
      -(sat_mrp->v20),  (sat_mrp->v10),   0.0
    }
  };

  Matrix33 mrp_ssm_sqrd;
  mat3_mulm(&mrp_ssm, &mrp_ssm, &mrp_ssm_sqrd);
  mat3_muls(&mrp_ssm_sqrd, 8.0, &mrp_ssm_sqrd); // Scaling by 8

  mat3_muls(&mrp_ssm, (4 - 4*mrp_sqrd), &mrp_ssm); // Scaling by 4(1-\omega^2)

  mat3_subm(&mrp_ssm_sqrd, &mrp_ssm, dcm_BN);
  mat3_divs(dcm_BN, (1 + 2*mrp_sqrd + mrp_sqrd*mrp_sqrd), dcm_BN);
  mat3_addm(dcm_BN, &EYE33, dcm_BN);
}


void lmo_control_law(Satellite *lmo_satellite, AttitudeState *target_state, Vector3 *control_input) {
  AttitudeState tracking_error;
  get_tracking_error(lmo_satellite, target_state, &tracking_error); // Retreving sigma_b/r and omega_b/r
  // From the project document, B__u = -K sigma_b/r - P * B__omega_b/r

  Vector3 point_contribution;
  vec3_muls(&(tracking_error.mrp), (-GAIN_K), &point_contribution);

  Vector3 rate_contribution;
  vec3_muls(&(tracking_error.B__omega), (-GAIN_P), &rate_contribution);

  vec3_addv(&point_contribution, &rate_contribution, control_input); // TODO: considering removing vec3_subv to avoid confusion
}


int select_target(PointingState desired_state, double time__s, Satellite *lmo_sat,  Satellite *gmo_sat, AttitudeState *target_state) {
  switch(desired_state) {
    case NADIR_POINT:
      set_target_nadir(time__s, lmo_sat, target_state);
      return 0;
      break;

    case GMO_POINT:
      set_target_gmo(time__s, lmo_sat, gmo_sat, target_state);
      return 0;
      break;

    case SUN_POINT:
      set_target_sun(time__s, lmo_sat, target_state);
      return 0;
      break;

    default:
      // ERROR: Unknown desired_state; setting to sun point
      set_target_sun(time__s, lmo_sat, target_state);
      return 1;
      break;
  }
}


void set_target(Satellite *lmo_sat, const Matrix33 *dcm, const Vector3 *inertial__omega_r_relN, AttitudeState *target_state) {
  dcm2mrp(dcm, &(target_state->mrp));

  Matrix33 dcm_BN;
  current_dcm_BN(lmo_sat, &dcm_BN); // NOTE -- TIME MUST BE UPDATED OR THIS FAILS

  Vector3 B__target_rate;
  mat3_mulv(&dcm_BN, inertial__omega_r_relN, &B__target_rate);

  vec3_copy(&B__target_rate, &(target_state->B__omega));
}


void set_target_nadir(double time__s, Satellite *lmo_sat, AttitudeState *target_state) {
  Matrix33 target_dcm_RnN;
  Vector3 N__target_omega_Rn_relN;

  dcm_RnN_at_time_(time__s, lmo_sat, &target_dcm_RnN);
  inertial__omega_Rn_relN_at_time_(time__s, lmo_sat, &N__target_omega_Rn_relN);

  set_target(lmo_sat, &target_dcm_RnN, &N__target_omega_Rn_relN, target_state);
}


void set_target_gmo(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, AttitudeState *target_state) {
  Matrix33 target_dcm_RcN;
  Vector3 N__target_omega_Rc_relN;

  dcm_RcN_at_time_(time__s, lmo_sat, gmo_sat, &target_dcm_RcN);
  inertial__omega_Rc_relN_at_time_(time__s, lmo_sat, gmo_sat, &N__target_omega_Rc_relN);

  set_target(lmo_sat, &target_dcm_RcN, &N__target_omega_Rc_relN, target_state);
}


void set_target_sun(double time__s, Satellite *lmo_sat, AttitudeState *target_state) {
  Matrix33 target_dcm_RsN;
  Vector3 N__target_omega_Rs_relN;

  mat3_copy(&DCM_RsN, &target_dcm_RsN);
  vec3_copy(&ZERO_VEC, &N__target_omega_Rs_relN);

  set_target(lmo_sat, &target_dcm_RsN, &N__target_omega_Rs_relN, target_state);
}


/*void dcm2mrp(const Matrix33 *dcm, Vector3 *mrp) {

  double val = mat3_trace(dcm) + 1.0;
  double zeta = sqrt(val > 0.0 ? val : 0.0);

  if (val > 1e-12) {
    // 3.154 in textbook
    double zeta = sqrt(val > 0.0 ? val : 0.0);
    Vector3 vector_component = {
      .d = {
        (dcm->m23 - dcm->m32),
        (dcm->m31 - dcm->m13),
        (dcm->m12 - dcm->m21)
      }
    };
    vec3_divs(&vector_component, (zeta*(zeta + 2)), mrp);
  } else { // If there is a 0/0 singularity, solve using Sheppard's method

  }


  // Correct mrp, if necessary
  mrp2shadow_set(mrp_ptr)
} */


void dcm2mrp(const Matrix33 *dcm, Vector3 *mrp) {
  // Applying shepard's method to solve for quaternions
  // Then, converting quarternions to mrp

  double trace = mat3_trace(dcm);

  double q[4];

  double q_sq[4];
  q_sq[0] = 0.25*(1 + trace);
  q_sq[1] = 0.25*(1 + 2*dcm->m11 - trace);
  q_sq[2] = 0.25*(1 + 2*dcm->m22 - trace);
  q_sq[3] = 0.25*(1 + 2*dcm->m33 - trace);

  int idx_q_max = 0;

  for (int idx = 0; idx < 4; idx++) {
    if (q_sq[idx] > q_sq[idx_q_max])
      idx_q_max = idx;
  }

  q[idx_q_max] = sqrt(q_sq[idx_q_max]);

  double div_4_q_max = 1.0 / (4.0 * q[idx_q_max]);

  switch(idx_q_max) {
    case 0:
      // q0 is max
      q[1] = (dcm->m23 - dcm->m32) * div_4_q_max;
      q[2] = (dcm->m31 - dcm->m13) * div_4_q_max;
      q[3] = (dcm->m12 - dcm->m21) * div_4_q_max;
      break;

    case 1:
      q[0] = (dcm->m23 - dcm->m32) * div_4_q_max;
      // q1 is max
      q[2] = (dcm->m12 + dcm->m21) * div_4_q_max;
      q[3] = (dcm->m31 + dcm->m13) * div_4_q_max;
      break;

    case 2:
      q[0] = (dcm->m31 - dcm->m13) * div_4_q_max;
      q[1] = (dcm->m12 + dcm->m21) * div_4_q_max;
      // q2 is max
      q[3] = (dcm->m23 + dcm->m32) * div_4_q_max;
      break;

    case 3:
      q[0] = (dcm->m12 - dcm->m21) * div_4_q_max;
      q[1] = (dcm->m31 + dcm->m13) * div_4_q_max;
      q[2] = (dcm->m23 + dcm->m32) * div_4_q_max;
      // q3 is max
      break;
  }

  // Next convert to mrp

  // Selecting q set such that q0 > 0.
  // If this is not done, could result in
  //   division by zero.
  if (q[0] < 0) {
    for (int idx = 0; idx < 4; idx++)
      q[idx] = -q[idx];
  }

  // Given q0 is guarenteed to be positive,
  //   the resulting mrp will always correspond
  //   to the short rotation (ang < 180).
  mrp->v10 = q[1] / (1 + q[0]);
  mrp->v20 = q[2] / (1 + q[0]);
  mrp->v30 = q[3] / (1 + q[0]);

  // Correct mrp, if necessary
  //mrp2shadow_set(mrp);
}


Vector3 compute_mrp_dot(AttitudeState *state_ptr) {
  // Applying equation 3.159 in the textbook
  Vector3 mrp = state_ptr->mrp;

  double mrp_sqrd = vec3_dot(&mrp, &mrp);

  double two_mrp1 = 2*mrp.v10;
  double two_mrp2 = 2*mrp.v20;
  double two_mrp3 = 2*mrp.v30;

  double two_mrp11 = two_mrp1*mrp.v10;
  double two_mrp12 = two_mrp1*mrp.v20;
  double two_mrp13 = two_mrp1*mrp.v30;

  double two_mrp22 = two_mrp2*mrp.v20;
  double two_mrp23 = two_mrp2*mrp.v30;

  double two_mrp33 = two_mrp3*mrp.v30;

  Matrix33 mrp_matrix = {
    .d = {
    1 - mrp_sqrd + two_mrp11, two_mrp12 - two_mrp3    , two_mrp13 + two_mrp2    ,
    two_mrp12 + two_mrp3    , 1 - mrp_sqrd + two_mrp22, two_mrp23 - two_mrp1    ,
    two_mrp13 - two_mrp2    , two_mrp23 + two_mrp1    , 1 - mrp_sqrd + two_mrp33
    }
  };

  Vector3 mrp_dot;
  mat3_mulv(&mrp_matrix, &(state_ptr->B__omega), &mrp_dot);
  vec3_muls(&mrp_dot, 0.25, &mrp_dot);

  return mrp_dot;
}


/*Vector3 compute_omega_dot(AttitudeState *state_ptr, Vector3 *control_input) {
  // From the project document, EOM is ...
  // [I]*\dot{omega} = [\tilde{omega}]*[I]*omega + u
  //
  // Given [I] is a square matrix, we can write in terms of inv_I...
  // \dot{omega} = [inv_I]*([\tilde{omega}]*[I]*omega + u)

  Vector3 omega = state_ptr->B__omega;
  Vector3 omega_dot;

  mat3_mulv(&B__LMO_I, &omega, &omega_dot);
  vec3_cross(&omega, &omega_dot, &omega_dot);

  vec3_addv(control_input, &omega_dot, &omega_dot);

  mat3_mulv(&B__LMO_INV_I, &omega_dot, &omega_dot);

  return omega_dot;
}*/

Vector3 compute_omega_dot(AttitudeState *state_ptr, Vector3 *control_input) {
  // From the project document, EOM is ...
  // [I]*\dot{omega} = [\tilde{omega}]*[I]*omega + u
  //
  // Given [I] is a square matrix, we can write in terms of inv_I...
  // \dot{omega} = [inv_I]*([\tilde{omega}]*[I]*omega + u)
  Vector3 omega = state_ptr->B__omega;
  Vector3 omega_dot;

  Vector3 B__H;
  mat3_mulv(&B__LMO_I, &omega, &B__H);
  vec3_cross(&B__H, &omega, &omega_dot);

  vec3_addv(control_input, &omega_dot, &omega_dot);

  mat3_mulv(&B__LMO_INV_I, &omega_dot, &omega_dot);

  return omega_dot;
}

void body__angular_momentum(Satellite *sat, Vector3 *B__H) {
  mat3_mulv(&B__LMO_I, &(sat->state->B__omega), B__H);
}

double __kinetic_energy(Satellite *sat) {
  Vector3 B__H;
  body__angular_momentum(sat, &B__H);

  return 0.5*vec3_dot(&(sat->state->B__omega), &B__H);
}

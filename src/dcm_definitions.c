#include "dcm_definitions.h"
#include "vector_math.h"
#include "satellite.h"


/* Based on hand calcs, DCMs are as follows: */
const Matrix33 DCM_RnH = {
  .d = {
 -1.0, 0.0,  0.0,
  0.0, 1.0,  0.0,
  0.0, 0.0, -1.0
  }
};

const Matrix33 DCM_RsN = {
  .d = {
 -1.0, 0.0, 0.0,
  0.0, 0.0, 1.0,
  0.0, 1.0, 0.0
  }
};


void dcm_RnN_at_time_(double time__s, Satellite *sat, Matrix33 *dcm_RnN) {
  // [RnN] can be rewritten as [RnH]*[HN]
  Matrix33 dcm_HN;

  dcm_HN_at_time_(time__s, sat, &dcm_HN);

  mat3_mulm(&DCM_RnH, &dcm_HN, dcm_RnN);
}


void inertial__omega_Rn_relN_at_time_(double time__s, Satellite *sat, Vector3 *N__omega_Rn_relN) {
  /*
  Matrix33 dcm_NRn;
  dcm_RnN_at_time_(time__s, sat, &dcm_NRn);
  mat3_T(&dcm_NRn, &dcm_NRn);

  Vector3 H__omega_Rn_relN = {
    .d = {0.0, 0.0, sat->orbit_param->d_dt_true_latitude}
  };

  mat3_mulv(&dcm_NRn, &H__omega_Rn_relN, N__omega_Rn_relN);*/

  // Note that the Rn frame is static relative to H
  // omega_Rn/N = omega_Rn/H + omega_H/N = 0 + omega_H/N
  // So, this velocity is best described in the Hill frame.

  Matrix33 dcm_NH;
  dcm_HN_at_time_(time__s, sat, &dcm_NH);
  mat3_T(&dcm_NH, &dcm_NH);

  Vector3 H__omega_Rn_relN = {
    .d = {0.0, 0.0, sat->orbit_param->d_dt_true_latitude}
  };

  mat3_mulv(&dcm_NH, &H__omega_Rn_relN, N__omega_Rn_relN);
}


void dcm_HN_at_time_(double time__s, Satellite *sat, Matrix33 *dcm_HN) {
  OrbitalParam *param = sat->orbit_param;

  const double c1 = cos(param->right_ascension);
  const double s1 = sin(param->right_ascension);

  const double c2 = cos(param->inclination);
  const double s2 = sin(param->inclination);
  
  double true_latitude = true_latitude_at_time_(time__s, param);

  double c3 = cos(true_latitude);
  double s3 = sin(true_latitude);

  // Filling matrix by column
  dcm_HN->d[0] =  c3*c1 - s3*c2*s1;
  dcm_HN->d[3] = -s3*c1 - c3*c2*s1;
  dcm_HN->d[6] =  s2*s1;

  dcm_HN->d[1] =  c3*s1 + s3*c2*c1;
  dcm_HN->d[4] = -s3*s1 + c3*c2*c1;
  dcm_HN->d[7] = -s2*c1;

  dcm_HN->d[2] = s3*s2;
  dcm_HN->d[5] = c3*s2;
  dcm_HN->d[8] = c2;
}


void dcm_RcN_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN) {
  satellite__set_orbital_state(gmo_sat, time__s);
  satellite__set_orbital_state(lmo_sat, time__s);

  current_dcm_RcN(lmo_sat, gmo_sat, dcm_RcN);
}


/*void inertial__omega_Rc_relN_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Vector3 *N__omega_Rc_relN) {
  // Function solves for omega Rc_relN numarically instead of analytically using:
  // [\tilde{omega}] = [\dot{C}][C]^T
  // [\dot{C}] euiv to ([C(t+dt) - [C(t)])/dt
  double dt = 1e-6;

  Matrix33 dcm_RcN_at_t_dt;
  dcm_RcN_at_time_((time__s + dt), lmo_sat, gmo_sat, &dcm_RcN_at_t_dt);

  Matrix33 dcm_RcN_at_t;
  dcm_RcN_at_time_(time__s, lmo_sat, gmo_sat, &dcm_RcN_at_t);


  // Given [\tilde{omega}] = -[\dot{C}][C]^T
  // and [\dot{C}] ~ ([C(t+dt) - [C(t)])/dt
  // [\tilde{omega}] ~ (1/dt) * ([C(t)][C]^T - [C(t+dt)][C]^T)
  // [\tilde{omega}] ~ (1/dt) * (I - [C(t+dt)][C]^T)
  // Since I don't care about the diagonal, I can calculate:
  //
  // [\tilde{omega}] + I ~ ([C(t+dt)][C]^T) / (-dt)

  Matrix33 tilde_omega_I_times_dt; // plus I times dt
  mat3_mulm(&dcm_RcN_at_t_dt, mat3_T(&dcm_RcN_at_t, &dcm_RcN_at_t), &tilde_omega_I_times_dt);

  // TODO: Is there a better way to implement this?
  // Review https://en.wikipedia.org/wiki/Numerical_differentiation


  N__omega_Rc_relN->v10 = -tilde_omega_I_times_dt.m23 / (-dt);
  N__omega_Rc_relN->v20 =  tilde_omega_I_times_dt.m13 / (-dt);
  N__omega_Rc_relN->v30 = -tilde_omega_I_times_dt.m12 / (-dt); // NOTE THIS MAY STILL BE IN B FRAME, WE WANT N
}*/


void current_dcm_RcN(Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN) {
  // Calculates RcN for current time
  //DBG
  //#include <stdio.h>
  //END DBG

  Vector3 delta_r;
  //printf("gmo pos  : [%.8f, %.8f, %.8f]\n", gmo_sat->orbital_state->r.d[0], gmo_sat->orbital_state->r.d[1], gmo_sat->orbital_state->r.d[2]);
  //printf("lmo pos  : [%.8f, %.8f, %.8f]\n", lmo_sat->orbital_state->r.d[0], lmo_sat->orbital_state->r.d[1], lmo_sat->orbital_state->r.d[2]);

  vec3_subv(&(gmo_sat->orbital_state->r), &(lmo_sat->orbital_state->r), &delta_r);
  //printf("delta vector  : [%.8f, %.8f, %.8f]\n", delta_r.d[0], delta_r.d[1], delta_r.d[2]);

  double r = vec3_2norm(&delta_r);

  double r1 = delta_r.v10;
  double r2 = delta_r.v20;
  double r3 = delta_r.v30;

  double a = sqrt(r1*r1 + r2*r2);

  // Filling matrix by column
  dcm_RcN->d[0] = -r1 / r;
  dcm_RcN->d[3] =  r2 / a;
  dcm_RcN->d[6] = -r1 * r3 / (a * r);

  dcm_RcN->d[1] = -r2 / r;
  dcm_RcN->d[4] = -r1 / a;
  dcm_RcN->d[7] = -r2 * r3 / (a * r);

  dcm_RcN->d[2] = -r3 / r;
  dcm_RcN->d[5] =  0.0;
  dcm_RcN->d[8] =  a / r;
}


void dcm_RcN_dot_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN_dot) {
  satellite__set_orbital_state(gmo_sat, time__s);
  satellite__set_orbital_state(lmo_sat, time__s);

  current_dcm_RcN_dot(lmo_sat, gmo_sat, dcm_RcN_dot);
}


void current_dcm_RcN_dot(Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN_dot) {
  
  Vector3 delta_r;

  vec3_subv(&(gmo_sat->orbital_state->r), &(lmo_sat->orbital_state->r), &delta_r);

  double r = vec3_2norm(&delta_r);

  double r1 = delta_r.v10;
  double r2 = delta_r.v20;
  double r3 = delta_r.v30;


  Vector3 delta_r_dot;

  vec3_subv(&(gmo_sat->orbital_state->r_dot), &(lmo_sat->orbital_state->r_dot), &delta_r_dot);

  //double r_dot = vec3_2norm(&delta_r_dot); THIS IS WRONG

  double r1_dot = delta_r_dot.v10;
  double r2_dot = delta_r_dot.v20;
  double r3_dot = delta_r_dot.v30;


  double r_dot = (r1*r1_dot + r2*r2_dot + r3*r3_dot) / r;

  double a = sqrt(r1*r1 + r2*r2);

  double a_dot = (r1*r1_dot + r2*r2_dot) / a;

  dcm_RcN_dot->m11 = (r1*r_dot - r1_dot*r) / (r*r);
  dcm_RcN_dot->m12 = (r2*r_dot - r2_dot*r) / (r*r);
  dcm_RcN_dot->m13 = (r3*r_dot - r3_dot*r) / (r*r);

  dcm_RcN_dot->m21 = (a*r2_dot - a_dot*r2) / (a*a);
  dcm_RcN_dot->m22 = (r1*a_dot - r1_dot*a) / (a*a);
  dcm_RcN_dot->m23 = 0.0;

  dcm_RcN_dot->m31 = (r1*r3*(a*r_dot + a_dot*r) - (r1*r3_dot + r1_dot*r3)*a*r) / (a*a*r*r);
  dcm_RcN_dot->m32 = (r2*r3*(a*r_dot + a_dot*r) - (r2*r3_dot + r2_dot*r3)*a*r) / (a*a*r*r);
  dcm_RcN_dot->m33 = (a_dot*r - r_dot*a) / (r*r);
}


void inertial__omega_Rc_relN_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Vector3 *N__omega_Rc_relN) {
  // -[\tilde{\omega}][C]        = [\dot{C}]
  // -[\tilde{\omega}][C][C]^{T} = [\dot{C}][C]^{T}
  // -[\tilde{\omega}][I]        = [\dot{C}][C]^{T}
  // -[\tilde{\omega}]           = [\dot{C}][C]^{T}

  Matrix33 dcm_RcN_dot;
  dcm_RcN_dot_at_time_(time__s, lmo_sat, gmo_sat, &dcm_RcN_dot);

  Matrix33 dcm_RcN;
  dcm_RcN_at_time_(time__s, lmo_sat, gmo_sat, &dcm_RcN); // TODO: Consider combining to single function

  Matrix33 dcm_RcN_tpose;
  mat3_T(&dcm_RcN, &dcm_RcN_tpose);

  Matrix33 neg_omega_ssm_relB; // Negative skew symmetric matrix for Omega
  mat3_mulm(&dcm_RcN_dot, &dcm_RcN_tpose, &neg_omega_ssm_relB);

  // NOTE that SSM signs are inversed b/c function returned -[\tilde{\omega}]
  N__omega_Rc_relN->v10 =  neg_omega_ssm_relB.m23;
  N__omega_Rc_relN->v20 = -neg_omega_ssm_relB.m13;
  N__omega_Rc_relN->v30 =  neg_omega_ssm_relB.m12;


  // Note that omega is currently expressed in the body frame.
  // so we need to convert it to the inertial frame before returning.
  // We can use dcm_RcN_tpose to accomplish this.
  mat3_mulv(&dcm_RcN_tpose, N__omega_Rc_relN, N__omega_Rc_relN);
}

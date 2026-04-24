#include "attitude_dynamics_ctrl.h"
#include "dcm_definitions.h"
#include "satellite.h"
#include "scenerio.h"
#include "vector_math.h"
#include "integrator.h"

#include <stdio.h>
#include <math.h>


void generate_validation_file(char *filename, double arr[], int length) {
  printf("\033[0;34mSaving %s... \033[0m", filename);
  FILE *F_PTR = fopen(filename, "w");
  if (F_PTR == NULL) {
      printf("\033[0;31mFAILED to create validation file.\033[0m\n");
      return;
  }

  for (int i = 0; i < length; i++) {
    fprintf(F_PTR, "%.10f ", arr[i]);
  }
  fprintf(F_PTR, "\n");

  fclose(F_PTR);
  printf("\033[0;32mDone!\033[0m\n");
}

void print_vector(char *vec_name, Vector3 *vector) {
  printf("%s: [%.6f, %.6f, %.6f]\n", vec_name, vector->d[0], vector->d[1], vector->d[2]);
}


int main() {
  // Task01
  printf("LMO Inertial Position and Velocity at 450s\n");

  OrbitalParam LMO_temp;
  AttitudeState lmo_initial_state = LMO_INITIAL_ATTITUDE; // Creating copy of struct
  
  Satellite lmo_satellite = satellite__init(&LMO_PARAM, &lmo_initial_state, &LMO_temp);

  satellite__set_orbital_state(&lmo_satellite, 450.0);

  Vector3 r = lmo_satellite.orbital_state->r;
  Vector3 r_dot = lmo_satellite.orbital_state->r_dot;

  print_vector("r_expN", &r);
  print_vector("r_dot_expN", &r_dot);
  generate_validation_file("task01_lmo_position_450s.txt", r.d, 3);
  generate_validation_file("task01_lmo_velocity_450s.txt", r_dot.d, 3);
  printf("---\n\n");






  printf("GMO Inertial Position and Velocity at 1150s\n");


  OrbitalParam GMO_temp;
  AttitudeState gmo_initial_state = {
    .x = {NAN, NAN, NAN, NAN, NAN, NAN},
  }; // Not tracking gmo attitude for this problem

  Satellite gmo_satellite = satellite__init(&GMO_PARAM, &gmo_initial_state, &GMO_temp);

  satellite__set_orbital_state(&gmo_satellite, 1150.0);

  r = gmo_satellite.orbital_state->r;
  r_dot = gmo_satellite.orbital_state->r_dot;

  print_vector("r_expN", &r);
  print_vector("r_dot_expN", &r_dot);
  generate_validation_file("task01_gmo_position_1150s.txt", r.d, 3);
  generate_validation_file("task01_gmo_velocity_1150s.txt", r_dot.d, 3);
  printf("---\n\n");





  // Task02
  printf("HN DCM at 300s\n");

  Matrix33 dcm_HN;
  dcm_HN_at_time_(300.0, &lmo_satellite, &dcm_HN);

  for (int i = 0; i < 9; i+=3) {
    printf("[ %8.4f  %8.4f  %8.4f ]\n", dcm_HN.d[i], dcm_HN.d[i+1], dcm_HN.d[i+2]);
  }
  generate_validation_file("task02_hn_dcm_300s.txt", dcm_HN.d, 9);
  printf("---\n\n");




  // Task03
  printf("RsN DCM at 0s\n");
  for (int i = 0; i < 9; i+=3) {
    printf("[ %8.4f  %8.4f  %8.4f ]\n", DCM_RsN.d[i], DCM_RsN.d[i+1], DCM_RsN.d[i+2]);
  }
  generate_validation_file("task03_rsn_dcm_0s.txt", dcm_HN.d, 9);
  printf("---\n\n");


  // Task04
  printf("RnN DCM at 330s\n");
  Matrix33 dcm_RnN;
  dcm_RnN_at_time_(330.0, &lmo_satellite, &dcm_RnN);
  for (int i = 0; i < 9; i+=3) {
    printf("[ %8.4f  %8.4f  %8.4f ]\n", dcm_RnN.d[i], dcm_RnN.d[i+1], dcm_RnN.d[i+2]);
  }
  generate_validation_file("task04_rnn_dcm_330s.txt", dcm_RnN.d, 9);

  printf("Inertial omega_Rn/N at 330s\n");
  Vector3 N__omega_Rn_relN;
  inertial__omega_Rn_relN_at_time_(330.0, &lmo_satellite, &N__omega_Rn_relN);
  print_vector("N__omega_Rn_relN", &N__omega_Rn_relN);
  generate_validation_file("task04_rn_rel_n_omega_330s.txt", N__omega_Rn_relN.d, 3);




  // Task05
  printf("RcN DCM at 330s\n");
  Matrix33 dcm_RcN;
  dcm_RcN_at_time_(330.0, &lmo_satellite, &gmo_satellite, &dcm_RcN);
  for (int i = 0; i < 9; i+=3) {
    printf("[ %8.4f  %8.4f  %8.4f ]\n", dcm_RcN.d[i], dcm_RcN.d[i+1], dcm_RcN.d[i+2]);
  }
  generate_validation_file("task05_rcn_dcm_330s.txt", dcm_RcN.d, 9);

  printf("Inertial omega_Rc/N at 330s\n");
  Vector3 N__omega_Rc_relN;
  inertial__omega_Rc_relN_at_time_(330.0, &lmo_satellite, &gmo_satellite, &N__omega_Rc_relN);
  print_vector("N__omega_Rc_relN", &N__omega_Rc_relN);
  generate_validation_file("task05_rn_rel_n_omega_330s.txt", N__omega_Rc_relN.d, 3);

  printf("---\n");


  // Task06

  AttitudeState tracking_error;
  AttitudeState target_state;


  // TARGET NADIR
  printf("\nTARGET NADIR\n");

  satellite__set_orbital_state(&lmo_satellite, 0.0); // NOTE must set orbital state to zero
  satellite__set_orbital_state(&gmo_satellite, 0.0); //   Other functions depend on this

  select_target(NADIR_POINT, 0.0, &lmo_satellite,  &gmo_satellite, &target_state);

  print_vector("target_point", &(target_state.mrp));
  print_vector("target_velocity", &(target_state.B__omega));

  get_tracking_error(&lmo_satellite, &target_state, &tracking_error);
  print_vector("sigma_b_rel_rn", &(tracking_error.mrp));
  generate_validation_file("task06_sigma_b_rel_rn_0s.txt", tracking_error.mrp.d, 3);

  print_vector("omega_b_rel_rn", &(tracking_error.B__omega));
  generate_validation_file("task06_omega_b_rel_rn_0s.txt", tracking_error.B__omega.d, 3);


  // TARGET SUN
  printf("\nTARGET SUN\n");

  select_target(SUN_POINT, 0.0, &lmo_satellite,  &gmo_satellite, &target_state);

  print_vector("target_point", &(target_state.mrp));
  print_vector("target_velocity", &(target_state.B__omega));

  get_tracking_error(&lmo_satellite, &target_state, &tracking_error);
  print_vector("sigma_b_rel_rs", &(tracking_error.mrp));
  generate_validation_file("task06_sigma_b_rel_rs_0s.txt", tracking_error.mrp.d, 3);

  print_vector("omega_b_rel_rs", &(tracking_error.B__omega));
  generate_validation_file("task06_omega_b_rel_rs_0s.txt", tracking_error.B__omega.d, 3);


  // TARGET GMO
  printf("\nTARGET GMO\n");

  select_target(GMO_POINT, 0.0, &lmo_satellite,  &gmo_satellite, &target_state);

  print_vector("target_point", &(target_state.mrp));
  print_vector("target_velocity", &(target_state.B__omega));

  get_tracking_error(&lmo_satellite, &target_state, &tracking_error);
  print_vector("sigma_b_rel_rc", &(tracking_error.mrp));
  generate_validation_file("task06_sigma_b_rel_rc_0s.txt", tracking_error.mrp.d, 3);

  print_vector("omega_b_rel_rc", &(tracking_error.B__omega));
  generate_validation_file("task06_omega_b_rel_rc_0s.txt", tracking_error.B__omega.d, 3);






  // Task07
  printf("\n500s INTEGRATON WITH u = [0.0, 0.0, 0.0]\n");
  double end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, zero_u_controller, 1.0, 500.0, "integration__500s__u_0_0_0.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);


  printf("Calculating B__H = B__I * B__omega_b/n\n");
  Vector3 B__H;
  body__angular_momentum(&lmo_satellite, &B__H);

  print_vector("B__H", &B__H);
  generate_validation_file("task07_B__H_500s.txt", B__H.d, 3);


  printf("Calculating N__H = [NB]*B__H\n");
  Vector3 N__H;
  Matrix33 dcm_NB;
  current_dcm_BN(&lmo_satellite, &dcm_NB);
  mat3_T(&dcm_NB, &dcm_NB);
  mat3_mulv(&dcm_NB, &B__H, &N__H);

  print_vector("N__H", &N__H);
  generate_validation_file("task07_N__H_500s.txt", N__H.d, 3);


  printf("Calculating Kinetic energy\n");
  printf("Kinetic energy is :  %.6f\n", __kinetic_energy(&lmo_satellite));
  double ke[1];
  ke[0] = __kinetic_energy(&lmo_satellite);
  generate_validation_file("task07_KE_500s.txt", ke, 1);

  generate_validation_file("task07_mrp_500s.txt", lmo_satellite.state->mrp.d, 3);



  printf("\n100s INTEGRATON WITH u = [0.01, -0.01, 0.02]\n");
  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, fixed_u_controller, 1.0, 100.0, "integration__100s__u_1e-2_-1e-2_2e-2.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);

  generate_validation_file("task07_mrp_with_ctrl_100s.txt", lmo_satellite.state->mrp.d, 3);



  // Task08 - Sunpoint controller
  printf("\n500s INTEGRATON pointing at sun\n");

  printf("Gain values: P = %.6f; K = %.6f\n", GAIN_P, GAIN_K);
  double gain_vals[] = {GAIN_P, GAIN_K};
  generate_validation_file("task08_gain_P_K.txt", gain_vals, 2);

  printf("Starting integrator... ");
  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, point_sun_controller, 1.0, 500.0, "integration__500s__point_sun.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);
  printf("ACTION: Run extract_tests.sh to generate mrp files from csv.\n");



  // Task09 - nadir point controller
  printf("\n500s INTEGRATON pointing at nadir\n");
  printf("Starting integrator... ");
  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, point_nadir_controller, 1.0, 500.0, "integration__500s__point_nadir.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);
  printf("ACTION: Run extract_tests.sh to generate mrp files from csv.\n");


  // Task10 - gmo point controller
  printf("\n500s INTEGRATON pointing at gmo\n");
  printf("Starting integrator... ");
  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, point_gmo_controller, 1.0, 500.0, "integration__500s__point_gmo.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);
  printf("ACTION: Run extract_tests.sh to generate mrp files from csv.\n");


  // Task11 - Full integration
  printf("\n6500s INTEGRATON full pointing scenerio\n");
  printf("Starting integrator... ");
  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, lmo_controller, 1.0, 6500.0, "integration__6500s__final.csv");
  printf("Integration complete!\n");
  printf("Final time step was %.6fs\n", end_time);
  printf("ACTION: Run extract_tests.sh to generate mrp files from csv.\n");

  end_time = integrate_fixed_step(&lmo_satellite, &gmo_satellite, lmo_controller, 1.0, 100000.0, "integration__1e5s__final.csv");

  return 0;
}

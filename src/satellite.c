#include "satellite.h"
#include "vector_math.h"

#include "dcm_definitions.h"
#include <math.h>

const AttitudeState LMO_INITIAL_ATTITUDE = {
  .mrp = {
    .d = {
      0.3,
     -0.4,
      0.5
    }
  },
  .B__omega = {
    .d = {
      DEG2RAD(1.00),
      DEG2RAD(1.75),
      DEG2RAD(-2.20)
    }
  }
};

Satellite satellite__init(const OrbitalParam *params, AttitudeState *initial_state, OrbitalState *temp) {
    Satellite sat = {
      .orbit_param   = params,
      .state         = initial_state, // NOTE: assigning pointer in this way could cause issues
      .orbital_state = temp,
    };
    //satellite__set_orbital_state(&sat, 0.0); TODO consider dynamic allocation. For now, pass separate pointers!

    return sat;
}


void satellite__set_attitude_state(Satellite *sat, AttitudeState *state) {
  sat->state = state; // THIS WILL BREAK
}

// NOTE: In future, consider including position and attitude as single state setting function.
// However given the assumptions of this assignment, orbital state is known for all time.
void satellite__set_orbital_state(Satellite *sat, double time__s) {
  const OrbitalParam param = *(sat->orbit_param);

  Matrix33 dcm_NH;
  dcm_HN_at_time_(time__s, sat, &dcm_NH);
  mat3_T(&dcm_NH, &dcm_NH);

  Vector3 r     = {param.orbital_radius, 0.0, 0.0};
  Vector3 r_dot = {0.0, (param.orbital_radius*param.d_dt_true_latitude), 0.0};

  mat3_mulv(&dcm_NH, &r, &(sat->orbital_state->r));
  mat3_mulv(&dcm_NH, &r_dot, &(sat->orbital_state->r_dot));
}

#include "scenerio.h"
#include "vector_math.h"
#include "satellite.h"

const double MARS_MU = 42828.3;     
const double MARS_RADIUS = 3396.19; 


const Matrix33 B__LMO_I = {
  .d = {
  (LMO_I11), 0.0      , 0.0      ,
  0.0      , (LMO_I22), 0.0      ,
  0.0      , 0.0      , (LMO_I33)
  }
};

const Matrix33 B__LMO_INV_I = {
  .d = {
  (1.0 / (LMO_I11)),  0.0             ,  0.0             ,
   0.0             , (1.0 / (LMO_I22)),  0.0             ,
   0.0             ,  0.0             , (1.0 / (LMO_I33))
  }
}; // Note that the inverse of a symmetric matrix is just 1/n for each term.


const OrbitalParam LMO_PARAM = {
  .right_ascension        = DEG2RAD(20),
  .inclination            = DEG2RAD(30),
  .initial_true_latitude  = DEG2RAD(60),
  .d_dt_true_latitude     = (LMO_THETA_DOT), //THETA_DOT(3796.19),
  .orbital_radius         = 3796.19,
};

const OrbitalParam GMO_PARAM = {
  .right_ascension        = DEG2RAD(0),
  .inclination            = DEG2RAD(0),
  .initial_true_latitude  = DEG2RAD(250),
  .d_dt_true_latitude     = (GMO_THETA_DOT),//THETA_DOT(20424.2),
  .orbital_radius         = 20424.2,
};


double true_latitude_at_time_(double time__s, OrbitalParam *param) {
  return param->initial_true_latitude + (param->d_dt_true_latitude * time__s);
}

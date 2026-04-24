#ifndef DCM_DEFINITIONS_H
#define DCM_DEFINITIONS_H


#include "vector_math.h"
#include "satellite.h"

/**
 * STRUCTS
 */


/**
 * CONSTANTS
 */

/* Static DCMs */
extern const Matrix33 DCM_RnH;  // DCM mapping Hill frame to Nadar pointing frame
extern const Matrix33 DCM_RsN;  // DCM mapping Inertial frame to sun pointing frame


/**
 * FUNCTIONS
 */
void dcm_RnN_at_time_(double time__s, Satellite *sat, Matrix33 *dcm_RnN);

void inertial__omega_Rn_relN_at_time_(double time__s, Satellite *sat, Vector3 *N__omega_Rn_relN);

void dcm_HN_at_time_(double time__s, Satellite *sat, Matrix33 *dcm_HN);

void dcm_RcN_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN);

void current_dcm_RcN(Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN);

void dcm_RcN_dot_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN_dot);

void current_dcm_RcN_dot(Satellite *lmo_sat, Satellite *gmo_sat, Matrix33 *dcm_RcN_dot);

void inertial__omega_Rc_relN_at_time_(double time__s, Satellite *lmo_sat, Satellite *gmo_sat, Vector3 *N__omega_Rc_relN);

#endif

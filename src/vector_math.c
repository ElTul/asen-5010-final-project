/**
 * Code modified from personal project; esp32 autopilot.
 *
 */

#include "vector_math.h"
#include <math.h>


const Vector3 I_HAT = {1.0, 0.0, 0.0};
const Vector3 J_HAT = {0.0, 1.0, 0.0};
const Vector3 K_HAT = {0.0, 0.0, 1.0};
const Vector3 ZERO_VEC = {0.0, 0.0, 0.0};

const Matrix33 EYE33 = {
  .d = {
    1.0, 0.0, 0.0,
    0.0, 1.0, 0.0,
    0.0, 0.0, 1.0
  }
};


Vector3* vec3_copy(const Vector3* v0, Vector3* vr) {
  *vr = *v0;
  return vr;
}

Matrix33* mat3_copy(const Matrix33* m0, Matrix33* mr) {
  *mr = *m0;
  return mr;
}

Vector3* vec3_unit_vector(Vector3* v0, Vector3* vr) {
  double mag = vec3_2norm(v0);

  //mag = (mag > b) ? mag : b;

  if (mag > 0.0) { // TODO: compare to zero or small number?
    vec3_divs(v0, mag, vr);
  } else {
    vr->d[0] = vr->d[1] = vr->d[2] = 0.0;
  }

  return vr;
}

double vec3_2norm(const Vector3* v0) {
  return sqrt(v0->d[0] * v0->d[0] + v0->d[1] * v0->d[1] + v0->d[2] * v0->d[2]);
}

Vector3* vec3_cross(Vector3* v0, Vector3* v1, Vector3* vr) {
  Vector3 temp; // Ensures vr does not overwrite v0 or v1

  temp.d[0] = v0->d[1] * v1->d[2] - v0->d[2] * v1->d[1];
  temp.d[1] = v0->d[2] * v1->d[0] - v0->d[0] * v1->d[2];
  temp.d[2] = v0->d[0] * v1->d[1] - v0->d[1] * v1->d[0];

  vec3_copy(&temp, vr);

  return vr;
}

double vec3_dot(const Vector3* v0, const Vector3* v1) {
  return v0->d[0]*v1->d[0] + v0->d[1]*v1->d[1] + v0->d[2]*v1->d[2];
}

Vector3* vec3_addv(Vector3* v0, Vector3* v1, Vector3* vr) {
  Vector3 temp;
  temp.d[0] = v0->d[0] + v1->d[0];
  temp.d[1] = v0->d[1] + v1->d[1];
  temp.d[2] = v0->d[2] + v1->d[2];

  vec3_copy(&temp, vr); // TODO: may not be necessary.
  //                        Could add directly
  return vr;
}

Vector3* vec3_adds(Vector3* v0, double s0, Vector3* vr) {
  vr->d[0] = v0->d[0] + s0;
  vr->d[1] = v0->d[1] + s0;
  vr->d[2] = v0->d[2] + s0;
  return vr;
}

Vector3* vec3_subv(Vector3* v0, Vector3* v1, Vector3* vr) {
  vr->d[0] = v0->d[0] - v1->d[0];
  vr->d[1] = v0->d[1] - v1->d[1];
  vr->d[2] = v0->d[2] - v1->d[2];
  return vr;
}

Vector3* vec3_subs(Vector3* v0, double s0, Vector3* vr) {
  return vec3_adds(v0, -s0, vr);
}

Matrix33* mat3_T(Matrix33* m0, Matrix33* mr) {
  Matrix33 temp;

  temp.m11 = m0->m11;
  temp.m12 = m0->m21;
  temp.m13 = m0->m31;
  temp.m21 = m0->m12;
  temp.m22 = m0->m22;
  temp.m23 = m0->m32;
  temp.m31 = m0->m13;
  temp.m32 = m0->m23;
  temp.m33 = m0->m33;

  mat3_copy(&temp, mr);

  return mr;
}

Vector3* vec3_muls(Vector3* v0, double s0, Vector3* vr) {
  vr->d[0] = v0->d[0] * s0;
  vr->d[1] = v0->d[1] * s0;
  vr->d[2] = v0->d[2] * s0;
  return vr;
}

Vector3* vec3_divs(Vector3* v0, double s0, Vector3* vr) {
  double inv = 1.0 / s0;
  return vec3_muls(v0, inv, vr);
} // TODO: FIX DIV BY ZERO

Vector3* mat3_mulv(Matrix33* m0, Vector3* v0, Vector3* vr) {
  double v0_1 = v0->v10;
  double v0_2 = v0->v20;
  double v0_3 = v0->v30;

  vr->v10 = m0->m11 * v0_1 + m0->m12 * v0_2 + m0->m13 * v0_3;
  vr->v20 = m0->m21 * v0_1 + m0->m22 * v0_2 + m0->m23 * v0_3;
  vr->v30 = m0->m31 * v0_1 + m0->m32 * v0_2 + m0->m33 * v0_3;

  return vr;
}

Matrix33* mat3_mulm(Matrix33* m0, Matrix33* m1, Matrix33* mr) {

  Matrix33 temp;

  temp.m11 = m0->m11 * m1->m11 + m0->m12 * m1->m21 + m0->m13 * m1->m31;
  temp.m12 = m0->m11 * m1->m12 + m0->m12 * m1->m22 + m0->m13 * m1->m32;
  temp.m13 = m0->m11 * m1->m13 + m0->m12 * m1->m23 + m0->m13 * m1->m33;

  temp.m21 = m0->m21 * m1->m11 + m0->m22 * m1->m21 + m0->m23 * m1->m31;
  temp.m22 = m0->m21 * m1->m12 + m0->m22 * m1->m22 + m0->m23 * m1->m32;
  temp.m23 = m0->m21 * m1->m13 + m0->m22 * m1->m23 + m0->m23 * m1->m33;

  temp.m31 = m0->m31 * m1->m11 + m0->m32 * m1->m21 + m0->m33 * m1->m31;
  temp.m32 = m0->m31 * m1->m12 + m0->m32 * m1->m22 + m0->m33 * m1->m32;
  temp.m33 = m0->m31 * m1->m13 + m0->m32 * m1->m23 + m0->m33 * m1->m33;

  mat3_copy(&temp, mr);

  return mr;
}


double mat3_trace(const Matrix33* m0) {
  return m0->m11 + m0->m22 + m0->m33;
}

Matrix33* mat3_muls(Matrix33* m0, double s0, Matrix33* mr) {
  for (int idx = 0; idx < 9; idx++)
    mr->d[idx] = s0*m0->d[idx];

  return mr;
}

Matrix33* mat3_divs(Matrix33* m0, double s0, Matrix33* mr) {
  // TODO: Check for zero div error!
  return mat3_muls(m0, (1.0 / s0), mr);
}

Matrix33* mat3_subm(Matrix33* m0, const Matrix33* m1, Matrix33* mr) {
  for (int idx = 0; idx < 9; idx++)
    mr->d[idx] = m0->d[idx] - m1->d[idx];

  return mr;
}

Matrix33* mat3_addm(Matrix33* m0, const Matrix33* m1, Matrix33* mr) {
    for (int idx = 0; idx < 9; idx++)
    mr->d[idx] = m0->d[idx] + m1->d[idx];

  return mr;
}

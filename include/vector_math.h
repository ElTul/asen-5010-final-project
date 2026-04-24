#ifndef VECTOR_MATH_H
#define VECTOR_MATH_H


/**
 * Code modified from personal project; esp32 autopilot.
 */



/**
 * STRUCTS
 */

typedef union Matrix33_t {
  struct {
    double m11, m12, m13,
           m21, m22, m23,
           m31, m32, m33;
  };
  double d[9]; //data
} Matrix33;

typedef union Vector3_t {
  struct {
    double v10,
           v20,
           v30;
      };
  double d[3]; //data
} Vector3;


/**
 * CONSTANTS
 */

/* Common Vectors */
extern const Vector3 I_HAT;
extern const Vector3 J_HAT;
extern const Vector3 K_HAT;
extern const Vector3 ZERO_VEC;

/*Common Matricies */
extern const Matrix33 EYE33;


/**
 * FUNCTIONS
 */

/* Vector Functions */
Vector3* vec3_copy(const Vector3* v0, Vector3* vr);

double vec3_2norm(const Vector3* v0);

Vector3* vec3_unit_vector(Vector3* v0, Vector3* vr);


double vec3_dot(const Vector3* v0, const Vector3* v1);

Vector3* vec3_cross(Vector3* v0, Vector3* v1, Vector3* vr); // TODO make intermediate (2nd) vector/matrix always static?

Vector3* vec3_addv(Vector3* v0, Vector3* v1, Vector3* vr);

Vector3* vec3_subv(Vector3* v0, Vector3* v1, Vector3* vr);


Vector3* vec3_muls(Vector3* v0, double s0, Vector3* vr);

Vector3* vec3_divs(Vector3* v0, double s0, Vector3* vr);

Vector3* vec3_adds(Vector3* v0, double s0, Vector3* vr);

Vector3* vec3_subs(Vector3* v0, double s0, Vector3* vr);

/* Matrix Functions */
Matrix33* mat3_copy(const Matrix33* m0, Matrix33* mr);

Matrix33* mat3_T(Matrix33* m0, Matrix33* mr);

Vector3* mat3_mulv(Matrix33* m0, Vector3* v0, Vector3* vr);

Matrix33* mat3_mulm(Matrix33* m0, Matrix33* m1, Matrix33* mr);


double mat3_trace(const Matrix33* m0);

Matrix33* mat3_muls(Matrix33* m0, double s0, Matrix33* mr);

Matrix33* mat3_subm(Matrix33* m0, const Matrix33* m1, Matrix33* mr);

Matrix33* mat3_divs(Matrix33* m0, double s0, Matrix33* mr);

Matrix33* mat3_addm(Matrix33* m0, const Matrix33* m1, Matrix33* mr);

#endif

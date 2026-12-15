#ifndef MATH_CONSTANTS_H
#define MATH_CONSTANTS_H

#include <math.h>

/* M_PI is not exposed by picolibc when building with -std=c11 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#endif // MATH_CONSTANTS_H

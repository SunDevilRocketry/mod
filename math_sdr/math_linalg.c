/**
  ******************************************************************************
  * @file   math_linalg.c
  * @brief  Contains linear algebra functions for SDR code.
  ******************************************************************************
  * @copyright
  *
  * Copyright (c) 2025 Sun Devil Rocketry.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is covered under the
  * BSD-3-Clause.
  *
  * https://opensource.org/license/bsd-3-clause
  *
  ******************************************************************************
  */

/* Standard Includes ---------------------------------------------------------*/
#include <math.h>

/* Project Includes ----------------------------------------------------------*/
#include "math_sdr.h"

/* API Functions -------------------------------------------------------------*/

/**
 * @brief Determines whether every vector component is finite.
 */
bool math_vector_is_finite
    (
    VECTOR_3F vector
    )
{
return
    (
    isfinite(vector.x)
    && isfinite(vector.y)
    && isfinite(vector.z)
    );

} /* math_vector_is_finite */

/**
 * @brief Calculates the magnitude of a three-dimensional vector.
 */
float math_vector_magnitude
    (
    VECTOR_3F vector
    )
{
return sqrtf
    (
    vector.x * vector.x +
    vector.y * vector.y +
    vector.z * vector.z
    );

} /* math_vector_magnitude */

/**
 * @brief Normalizes a three-dimensional vector in place.
 */
bool math_vector_normalize
    (
    VECTOR_3F *vector
    )
{
float magnitude;

if ( vector == NULL )
    {
    return false;
    }

if ( !math_vector_is_finite(*vector) )
    {
    return false;
    }

magnitude = math_vector_magnitude(*vector);

if ( magnitude <= 0.0f || !isfinite(magnitude) )
    {
    return false;
    }

vector->x /= magnitude;
vector->y /= magnitude;
vector->z /= magnitude;

return true;

} /* math_vector_normalize */


/**
 * @brief Calculates the cross product of two three-dimensional vectors.
 */
VECTOR_3F math_vector_cross
    (
    VECTOR_3F a,
    VECTOR_3F b
    )
{
VECTOR_3F result;

result.x = a.y * b.z - a.z * b.y;
result.y = a.z * b.x - a.x * b.z;
result.z = a.x * b.y - a.y * b.x;

return result;

} /* math_vector_cross */


/**
 * @brief Adds two three-dimensional vectors.
 */
VECTOR_3F math_vector_add
    (
    VECTOR_3F a,
    VECTOR_3F b
    )
{
VECTOR_3F result;

result.x = a.x + b.x;
result.y = a.y + b.y;
result.z = a.z + b.z;

return result;

} /* math_vector_add */


/**
 * @brief Scales a three-dimensional vector by a scalar.
 */
VECTOR_3F math_vector_scale
    (
    VECTOR_3F vector,
    float scalar
    )
{
VECTOR_3F result;

result.x = vector.x * scalar;
result.y = vector.y * scalar;
result.z = vector.z * scalar;

return result;

} /* math_vector_scale */


/**
 * @brief Multiples a 3x1 vector by a 3x3 matrix.
 * 
 * @param mat 3x3 matrix.
 * @param vec 3x1 vector.
 * 
 * @return A 3x1 vector product @p mat * @p vec.
 */
VECTOR_3F math_mat_vec_mult
    (
    MAT_33F mat,
    VECTOR_3F vec
    )
{
float result[3] = { 0 };

for ( uint8_t i = 0; i < 3; i++ )
    {
    result[i] = mat[i][0] * vec.x + mat[i][1] * vec.y + mat[i][2] * vec.z;
    }

VECTOR_3F out = { result[0], result[1], result[2] };
return out;

} /* math_mat_vec_mult */


/*******************************************************************************
* END OF FILE                                                                  *
*******************************************************************************/
/**
  ******************************************************************************
  * @file   nav_utl.c
  * @brief  Navigation & sensor fusion component utilities.
  ******************************************************************************
  * @copyright
  *
  * Copyright (c) 2026 Sun Devil Rocketry.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE
  * file in the root directory of this software component.
  * If no LICENSE file comes with this software, it is covered under the
  * BSD-3-Clause.
  *
  * https://opensource.org/license/bsd-3-clause
  *
  ******************************************************************************
  */


/*------------------------------------------------------------------------------
 Standard Includes                                                                     
------------------------------------------------------------------------------*/
#include <string.h>
#include <stdbool.h>
#include <math.h>

/*------------------------------------------------------------------------------
 Project Includes                                                                     
------------------------------------------------------------------------------*/
#include "math_sdr.h"

#include "nav.h"
#include "nav_prv.h"

/*------------------------------------------------------------------------------
 API Functions 
------------------------------------------------------------------------------*/

/**
  * @brief Resets accumulated velocity values to prevent drift.
  * 
  * @param nav_state The nav library state
  * 
  * @return The status of this operation.
  */
NAV_STATUS nav_reset_velo
	(
	NAV_PUBLIC_STATE* nav_state
	)
{
nav_nullchk( nav_state );

/* Local Variables */
NAV_PRIVATE_STATE* prv_state = nav_state_to_prv( nav_state );
NAV_STATUS status = NAV_OK;

/* Reset Velocity */
if( nav_reserve_state( nav_state ) == NAV_OK )
    {
    status = _nav_reset_velo( prv_state );

    if( nav_release_state( nav_state ) != NAV_OK )
        {
        status = NAV_FAIL;
        }
    }
else
    {
    status = NAV_BUSY;
    }

return( status );

} /* nav_reset_velo */


/**
  * @brief Constructs a default configuration structure for nav.
  * 
  * @param[out] cfg_buffer The generated configs
  * 
  * @return The status of this operation.
  */
NAV_STATUS nav_get_default_config
	(
	NAV_CONFIG* cfg_buffer
	)
{
nav_nullchk( cfg_buffer );

memset( cfg_buffer, 0, sizeof( NAV_CONFIG ) );
*cfg_buffer = (NAV_CONFIG){
    /* POF Configuration */
    .launch_detect_accel_enabled = true,
    .launch_detect_accel_counts = 4,
    .launch_detect_accel_threshold = 7.0f,
    .launch_detect_baro_enabled = false,
    .launch_detect_baro_counts = 4,
    .launch_detect_baro_threshold = 300.0f,
    .coast_detect_threshold = 0.75f,
    .coast_detect_counts = 5,
    .apogee_decreasing_counts = 7,

    /* Sensor Fusion Configuration */
    .accel_enabled = true,
    .gyro_enabled = true,
    .baro_enabled = true,
    .mag_enabled = false,
    .gps_enabled = false,
    
    /* Filter Configuration */
    .mahony_kp = 1.0f,
    .mahony_ki = 0.0f,
    .baro_ema_pres_alpha = 0.7f,
    .baro_ema_temp_alpha = 0.7f
    };

return( NAV_OK );

} /* nav_get_default_config */

/*------------------------------------------------------------------------------
 Private Functions 
------------------------------------------------------------------------------*/

/**
  * @brief Resets accumulated velocity values to prevent drift.
  * 
  * @param prv_state The nav library private state
  * 
  * @return The status of this operation.
  */
NAV_STATUS _nav_reset_velo
	(
	NAV_PRIVATE_STATE* prv_state
	)
{
/* Reset Velocity */
memset( &(prv_state->velocity), 0, sizeof( VECTOR_3F ) );

return( NAV_OK );

} /* _nav_reset_velo */


/**
 * @brief Calculate an attitude quaternion from an acceleration vector.
 * 
 * @param attitude Starting attitude (for yaw)
 * @param accel Acceleration vector
 * 
 * @return A quaternion representing the attitude derived from acceleration
 */
QUAT _nav_quat_grav_attitude
	(
    QUAT attitude,
    VECTOR_3F accel
	)
{
/* Compute pitch/roll from accelerometer */
float grav_pitch = atan2f(accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z));
float grav_roll  = atan2f(accel.y, accel.z);

float yaw = _nav_quat_to_yaw(attitude);

return math_eul_to_quat(yaw, grav_pitch, grav_roll);

} /* _nav_quat_grav_attitude */


/**
 * @brief Calculate the yaw angle from an attitude quaternion.
 * 
 * @param q An attitude quaternion.
 * 
 * @return The yaw angle.
 */
float _nav_quat_to_yaw
	(
	QUAT q
	)
{
float y = 2.0f * (q.w * q.z + q.x * q.y);
float x = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);

return atan2f(y, x);

} /* _nav_quat_to_yaw */


/**
  * @brief Calculates velocity from converted accelerometer measurements.
  * @note Assumes state reserved by the caller.
  * @note Requires attitude estimate to already be updated.
  * 
  * @param[in,out] prv_state The private nav library state.
  * @param[in] sensors Input data to nav
  * @param[in,out] outputs Fused data
  * @param tdelta The delta between measurements
  * 
  * @return The status of the operation
  */
NAV_STATUS _nav_imu_velo
	(
	NAV_PRIVATE_STATE* prv_state,
    const NAV_SENSORS* sensors,
    NAV_OUTPUTS* outputs,
    float tdelta
	)
{
float velo_x, velo_y, velo_z, velocity;

/*
 * The world frame uses North-East-Down (NED) coordinates,
 * so gravity points in the world-frame +Z direction.
 */
const QUAT gravity_world =
    {
    .w = 0.0f,
    .x = 0.0f,
    .y = 0.0f,
    .z = -GRAVITY
    };

/*
 * The attitude quaternion is body-to-world, so rotate world gravity
 * into the body frame before subtracting it from the accelerometer.
 */
QUAT gravity_body = math_quat_rotate_world_to_body
    (
    outputs->orientation,
    gravity_world
    );

QUAT linear_accel_body =
    {
    .w = 0.0f,
    .x = sensors->accel.x - gravity_body.x,
    .y = sensors->accel.y - gravity_body.y,
    .z = sensors->accel.z - gravity_body.z,
    };

/*
 * Rotate gravity-compensated acceleration into the world frame so the
 * integrated velocity components remain in a fixed coordinate frame.
 */
QUAT linear_accel_world = math_quat_rotate_body_to_world
    (
    outputs->orientation,
    linear_accel_body
    );

float accel_world_x = linear_accel_world.x;
float accel_world_y = linear_accel_world.y;
float accel_world_z = linear_accel_world.z;

// Calculate 3 velocity vectors using motion equations
velo_x = prv_state->velocity.x + accel_world_x * tdelta;
velo_y = prv_state->velocity.y + accel_world_y * tdelta;
velo_z = prv_state->velocity.z + accel_world_z * tdelta;

// Calculate the velocity scalar
velocity = sqrtf
    (
    velo_x * velo_x +
    velo_y * velo_y +
    velo_z * velo_z
    );

/* Update state estimations*/
outputs->velocity.x = velo_x;
outputs->velocity.y = velo_y;
outputs->velocity.z = velo_z;

outputs->velo_mag = velocity;

// Save current velocity for next computation
prv_state->velocity.x = velo_x;
prv_state->velocity.y = velo_y;
prv_state->velocity.z = velo_z;

return NAV_OK;

} /* _nav_imu_velo */


/**
  * @brief Updates the barometer exponential moving average (EMA) with the latest sensor readings.
  * @param[in,out] prv_state Pointer to the nav library state
  * @param[in,out] sensors Pointer to the sensor inputs
  * 
  * @return Nav library status
  */
NAV_STATUS _nav_baro_ema
	(
	NAV_PRIVATE_STATE* prv_state,
    NAV_SENSORS* sensors
	)
{
if ( prv_state->baro_state.pres_ema_state == INFINITY || prv_state->baro_state.temp_ema_state == INFINITY )
	{
	prv_state->baro_state.pres_ema_state = sensors->baro_pres;
	prv_state->baro_state.temp_ema_state = sensors->baro_temp;
	return NAV_OK;
	}

prv_state->baro_state.pres_ema_state = 
    ( prv_state->saved_configs.baro_ema_pres_alpha * sensors->baro_pres ) 
    + ( (1-prv_state->saved_configs.baro_ema_pres_alpha) * prv_state->baro_state.pres_ema_state );
prv_state->baro_state.temp_ema_state = 
    ( prv_state->saved_configs.baro_ema_temp_alpha * sensors->baro_temp ) 
    + ( (1-prv_state->saved_configs.baro_ema_temp_alpha) * prv_state->baro_state.temp_ema_state );

sensors->baro_pres = prv_state->baro_state.pres_ema_state;
sensors->baro_temp = prv_state->baro_state.temp_ema_state;

return NAV_OK;

} /* _nav_baro_ema */

/**
 * @brief Applies soft and hard iron correction to magnetometer.
 * 
 * @param mag Magnetometer vector m to be corrected.
 * @param hard_iron_correction Vector b to subtract hard iron effects.
 * @param soft_iron_correction 3x3 matrix A to correct soft iron effects.
 * 
 * \latexonly
 * \begin{equation} 
 *   \mathbf{m_c} = A \cdot (\mathbf{\tilde{m}} - \mathbf{b}) 
 * \end{equation}
 * \endlatexonly
 * 
 * @return Corrected magnetometer vector.
 */
VECTOR_3F _nav_apply_mag_correction
    (
    VECTOR_3F mag,
    VECTOR_3F hard_iron_correction,
    MAT_33F soft_iron_correction
    )
{
VECTOR_3F hard_corrected = math_vector_add( mag, math_vector_scale(hard_iron_correction, -1.0f) );
return math_mat_vec_mult(soft_iron_correction, hard_corrected);

} /* _nav_apply_mag_correction */

/**
  * END OF FILE
  */
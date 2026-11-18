/**
  ******************************************************************************
  * @file   nav_prv.h
  * @brief  Navigation component private header.
  ******************************************************************************
  * @copyright
  *
  * Copyright (c) 2026 Sun Devil Rocketry.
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
  @verbatim
  ==============================================================================
              ##### DO NOT INCLUDE THIS HEADER OUTSIDE OF NAV #####
  ==============================================================================
  @endverbatim
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef NAV_PRV_H
#define NAV_PRV_H

#ifdef __cplusplus
extern "C"
{
#endif

/* Standard Includes ---------------------------------------------------------*/
#include <assert.h>
#include <stdbool.h>

/* Project Includes ----------------------------------------------------------*/
#include "nav.h"
#include "nav_contract.h"

#ifdef NAV_ENABLE_DEBUG
#include "debug_sdr.h"
#endif

/* Public Constants ----------------------------------------------------------*/


/* Typedefs ------------------------------------------------------------------*/

/**
 * @brief State and gains for a Mahony attitude filter.
 */
typedef struct _NAV_MAHONY_FILTER
    {
    /** Body-to-world attitude quaternion. */
    QUAT attitude;

    /** Accumulated attitude error used for integral gyro-bias correction. */
    VECTOR_3F integral_error;

    float proportional_gain;
    float integral_gain;

    } NAV_MAHONY_FILTER;
_Static_assert( sizeof( NAV_MAHONY_FILTER ) == 9 * 4u );

/**
 * @brief Phase-of-flight subsystem internal state
 */
typedef struct _NAV_POF_STATE
    {
    uint16_t ld_accel_counts;
    uint16_t ld_baro_counts;
    uint16_t apogee_decreasing_counts;
    uint16_t coast_detect_counts;
    float apogee_last_sample;
    } NAV_POF_STATE;

/**
 * @brief Baro filter internal state
 */
typedef struct _NAV_BARO_FILTER_STATE
    {
    float pres_ema_state;
    float temp_ema_state;
    } NAV_BARO_FILTER_STATE;

/* Top-Level Defines */

/**
 * @brief The private state of the navigation library.
 */
typedef struct _NAV_PRIVATE_STATE
    {
    NAV_CONFIG saved_configs;       /* 36B: Internal configs    */
    NAV_MAHONY_FILTER mahony_state; /* 36B: Mahony filter state */
    NAV_POF_STATE pof_state;        /* 12B: POF state           */
    NAV_SENSORS cal_data;           /* 60B: Calibration data    */
    VECTOR_3F velocity;             /* 12B: Velocity data       */
    NAV_BARO_FILTER_STATE baro_state;
                                    /* 8B: Baro filter state    */
    float last_update_time;         /* 4B: Float                */
    float curr_update_time;         /* 4B: Float                */
    NAV_POF pof;                    /* 4B: Phase of Flight      */
    } NAV_PRIVATE_STATE;
_Static_assert( sizeof( NAV_PRIVATE_STATE ) == sizeof( NAV_PUBLIC_STATE ),
                "There is a mismatch between the public and private NAV state types." );

/* Internal Macros -----------------------------------------------------------*/
#define __STRINGIFY_INTERNAL( s ) #s
#define __STRINGIFY( s ) __STRINGIFY_INTERNAL( s )
#ifdef NAV_ENABLE_DEBUG
#define _nav_debug_error( msg ) debug_log_assert( false, "[NAV] at " __FILE__":"__STRINGIFY(__LINE__)" - " msg, LOG_LVL_ERROR )
#else
#define _nav_debug_error( msg ) ( (void)0 ) /* safely do nothing */
#endif
#define nav_state_to_prv( state ) ( (NAV_PRIVATE_STATE*)state )
#define nav_nullchk( state ) do { \
        if ( (state) == NULL ) \
            { \
            _nav_debug_error( "Null NAV state" );\
            return NAV_NULLPTR; \
            } \
        } while(0)
#define _nav_in_air( prv_state_p ) ( !( prv_state->pof == NAV_ON_GROUND || prv_state->pof == NAV_LANDED ) )

/* Function Prototypes -------------------------------------------------------*/

/* nav_isa.c */

/**
  * @brief Calculates altitude (relative to sea level).
  * @param baro_pres Barometric pressure in Pa.
  * @param baro_temp Barometric temperature in C.
  * @details
  * \latexonly
  * \begin{equation}
  *   h = \frac{T_{0}}{\lambda}[1-\frac{P}{P_{0}}^{\frac{R\lambda}{g_{0}}}]
  * \end{equation}
  * \endlatexonly
  * 
  * @return Calculated ISA altitude above sea level.
  */
float _nav_isa_get_altitude_qnh
    (
    float baro_pres, 
    float baro_temp
    );

/**
  * @brief Calculates altitude (relative to ground).
  * @param curr_pres Barometric pressure in Pa.
  * @param curr_temp Barometric temperature in C.
  * @param reference_pres Calibrated reference barometric pressure in Pa.
  * @param reference_temp Calibrated reference barometric temperature in C.
  * 
  * @return Calculated ISA altitude above ground reference.
  */
float _nav_isa_get_altitude_qfe
    (
    float curr_pres, 
    float curr_temp,
    float reference_pres,
    float reference_temp
    );

/**
  * @brief Calculate the ISA temperature at the given barometric pressure.
  * 
  * @param baro_pres The barometric pressure
  * @return The ISA temperature
  */
float _nav_isa_get_temp
    (
    float baro_pres
    );

/* nav_mahony.c */

NAV_STATUS _nav_mahony_init
    (
    NAV_PRIVATE_STATE* state
    );

/**
 * @brief Propagates attitude using body-frame gyroscope measurements.
 * @note Assumes state reserved by the caller.
 *
 * @details
 * Verify the filter, gyro, and timestep are valid.
 * Convert the body-frame angular velocity into a pure quaternion.
 * Use the quaternion differential equation to calculate how quickly the
 * body-to-world attitude is changing. Multiply that derivative by the
 * timestep, add it to the current attitude, and normalize the result.
 *
 * @param filter Initialized filter instance.
 * @param gyro_body_rad_s Body-frame angular velocity in radians per second.
 * @param delta_time_s Elapsed time in seconds.
 *
 * @return NAV_OK when succeeds; otherwise a Mahony status
           code describing the failure.
 */
NAV_STATUS _nav_mahony_update_gyro
    (
    NAV_MAHONY_FILTER *filter,
    VECTOR_3F gyro_body_rad_s,
    float delta_time_s
    );

/**
 * @brief Updates attitude using gyroscope propagation and accelerometer
 *        proportional feedback.
 * @note Assumes state reserved by the caller.
 * 
 * @details
 * The gyroscope must be expressed in the body frame in radians per second.
 * The accelerometer must be expressed in the body frame. Its magnitude is
 * removed internally because the filter uses only its measured direction.
 *
 * Accelerometer feedback is applied only when the caller enables it and the
 * measured acceleration magnitude falls within the configured validity range.
 * Invalid accelerometer samples are ignored while gyro propagation continues.
 *
 * @param filter Initialized filter instance.
 * @param gyro_body_rad_s Body-frame angular velocity in radians per second.
 * @param accel_body Body-frame accelerometer measurement.
 * @param delta_time_s Elapsed time in seconds.
 * @param use_accel Whether accelerometer feedback should be applied.
 *
 * @return NAV_OK when the attitude was updated; otherwise a Mahony status
        code describing the failure.
 */
NAV_STATUS _nav_mahony_update_imu
    (
    NAV_MAHONY_FILTER *filter,
    VECTOR_3F gyro_body_rad_s,
    VECTOR_3F accel_body,
    float delta_time_s,
    bool use_accel
    );

/* nav_pof.c */

/**
 * @brief Initialize the phase of flight module
 * 
 * @param prv_state The nav library state
 * @return NAV_STATUS 
 */
NAV_STATUS _nav_pof_init
    (
    NAV_PRIVATE_STATE* prv_state
    );

/**
 * @brief Update the POF state.
 * 
 * @param prv_state The navigation library state
 * @param sensors The inputs to the library
 * @param outputs The library's computed outputs so far
 * @return The status of the navigation library
 */
NAV_STATUS _nav_pof_update
    (
    NAV_PRIVATE_STATE* prv_state,
    const NAV_SENSORS* sensors,
    NAV_OUTPUTS* outputs
    );

/* nav_utl.c */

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
	);

QUAT _nav_quat_grav_attitude
	(
    QUAT attitude,
    VECTOR_3F accel
	);

float _nav_quat_to_yaw
	(
	QUAT q
	);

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
	);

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
	);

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
    );

#ifdef __cplusplus
}
#endif

#endif /* NAV_PRV_H */

/*******************************************************************************
 * END OF FILE
 ******************************************************************************/
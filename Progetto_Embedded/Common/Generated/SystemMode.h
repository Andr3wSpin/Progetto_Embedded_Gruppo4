/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: SystemMode.h
 *
 * Code generated for Simulink model 'RoverTypeSmokeTestV4'.
 *
 * Model version                  : 1.2
 * Simulink Coder version         : 26.1 (R2026a) 20-Nov-2025
 * C/C++ source code generated on : Fri Dec 18 16:03:48 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef SystemMode_h_
#define SystemMode_h_
#include "rtwtypes.h"

/* Operating mode declared by a supervisor */
typedef uint8_T SystemMode;

/* enum SystemMode */
#define SystemMode_INITIALIZING        ((SystemMode)1U)
#define SystemMode_NOMINAL             ((SystemMode)2U)
#define SystemMode_DEGRADED            ((SystemMode)3U)
#define SystemMode_SAFE_STOP           ((SystemMode)4U)
#define SystemMode_UNKNOWN             ((SystemMode)0U)          /* Default value */
#endif                                 /* SystemMode_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */

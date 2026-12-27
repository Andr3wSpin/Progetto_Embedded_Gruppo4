/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: FaultFlags.h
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

#ifndef FaultFlags_h_
#define FaultFlags_h_
#include "rtwtypes.h"

/* Exported data define */

/* Definition for custom storage class: Define */
#define FAULT_DOUBLE_ACTUATOR          8U                        /* Referenced by: '<Root>/Constant_FAULT_DOUBLE_ACTUATOR' */
#define FAULT_DOUBLE_BOARD             2U                        /* Referenced by: '<Root>/Constant_FAULT_DOUBLE_BOARD' */
#define FAULT_IMU                      32U                       /* Referenced by: '<Root>/Constant_FAULT_IMU' */
#define FAULT_MOTOR_STALL              128U                      /* Referenced by: '<Root>/Constant_FAULT_MOTOR_STALL' */
#define FAULT_NONE                     0U                        /* Referenced by: '<Root>/Constant_FAULT_NONE' */
#define FAULT_ODOMETRY                 16U                       /* Referenced by: '<Root>/Constant_FAULT_ODOMETRY' */
#define FAULT_REMOTE_CONTROL           64U                       /* Referenced by: '<Root>/Constant_FAULT_REMOTE_CONTROL' */
#define FAULT_SINGLE_ACTUATOR          4U                        /* Referenced by: '<Root>/Constant_FAULT_SINGLE_ACTUATOR' */
#define FAULT_SINGLE_BOARD             1U                        /* Referenced by: '<Root>/Constant_FAULT_SINGLE_BOARD' */
#define FAULT_THERMAL                  256U                      /* Referenced by: '<Root>/Constant_FAULT_THERMAL' */

/* Bitmask of the nine specified malfunction cases */
typedef uint16_T FaultFlags;
typedef cuint16_T cFaultFlags;

#endif                                 /* FaultFlags_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */

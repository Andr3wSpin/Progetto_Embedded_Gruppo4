/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: PeerReportedHealth.h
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

#ifndef PeerReportedHealth_h_
#define PeerReportedHealth_h_
#include "rtwtypes.h"

/* Health status declared by the source board */
typedef uint8_T PeerReportedHealth;

/* enum PeerReportedHealth */
#define PeerReportedHealth_HEALTHY     ((PeerReportedHealth)1U)  /* No local malfunction detected */
#define PeerReportedHealth_DEGRADED    ((PeerReportedHealth)2U)  /* Local functionality partially impaired */
#define PeerReportedHealth_FAILED      ((PeerReportedHealth)3U)  /* Locally diagnosed failure */
#define PeerReportedHealth_UNKNOWN     ((PeerReportedHealth)0U)  /* Health not yet determined (default value) */
#endif                                 /* PeerReportedHealth_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */

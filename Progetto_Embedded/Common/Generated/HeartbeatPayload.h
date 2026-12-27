/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: HeartbeatPayload.h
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

#ifndef HeartbeatPayload_h_
#define HeartbeatPayload_h_
#include "SystemMode.h"
#include "PeerReportedHealth.h"
#include "FaultFlags.h"

/* Declared supervisor heartbeat information */
typedef struct {
  SystemMode reportedMode;
  PeerReportedHealth reportedHealth;
  FaultFlags assessedFaults;
  FaultFlags suspectedFaults;
  FaultFlags confirmedFaults;
} HeartbeatPayload;

#endif                                 /* HeartbeatPayload_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */

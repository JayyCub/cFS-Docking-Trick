/* SPDX-License-Identifier: Apache-2.0 */
#ifndef GNC_APP_EVENTIDS_H
#define GNC_APP_EVENTIDS_H

/*
** GNC_APP event IDs.
**
** Event IDs are part of the ground interface: the event log (DS fdr_evs
** files), the ground console and docs/OPERATIONS.md refer to them by number.
** Never renumber or reuse one; retire it with a comment instead.
*/

#define GNC_APP_INIT_INF_EID      1
#define GNC_APP_WAKEUP_INF_EID    2
#define GNC_APP_PIPE_ERR_EID      3
#define GNC_APP_SUB_ERR_EID       4
/* 5-10 retired, do not reuse (GNC owns no sockets or child tasks) */
#define GNC_APP_PHASE_INF_EID     11  /* GNC phase transition                      */
#define GNC_APP_NOOP_INF_EID      12  /* NOOP command accepted                      */
#define GNC_APP_RST_INF_EID       13  /* RESET_COUNTERS command accepted            */
#define GNC_APP_HOLD_INF_EID      14  /* HOLD command accepted                      */
#define GNC_APP_GO_INF_EID        15  /* GO command accepted                        */
#define GNC_APP_ABORT_INF_EID     16  /* ABORT command accepted (CRITICAL severity) */
#define GNC_APP_CMD_LEN_ERR_EID   17  /* command rejected — wrong packet length     */
#define GNC_APP_CMD_CODE_ERR_EID  18  /* command rejected — unknown function code   */
#define GNC_APP_TBL_UPD_INF_EID   19  /* parameter table successfully reloaded      */
#define GNC_APP_TBL_ERR_EID       20  /* parameter table load or access error       */
#define GNC_APP_HOLDPT1_INF_EID   21  /* autonomous hold point 1 reached            */
#define GNC_APP_HOLDPT2_INF_EID   22  /* autonomous hold point 2 reached            */
#define GNC_APP_TBL_VAL_ERR_EID   23  /* parameter table failed load-time validation */
#define GNC_APP_BAD_CTRL_EID      24  /* non-finite control output sanitized to coast */
/* 25, 26 retired, do not reuse: link-loss abort and the actuator anomaly are
** LC actionpoints (LC emits the event, SC responds). */
#define GNC_APP_BAD_DT_EID        27  /* SIM_STATE CycleDt_s out of range — cycle skipped */
#define GNC_APP_LINK_INF_EID      28  /* sim link restored after a stale period            */
#define GNC_APP_MANUAL_INF_EID    29  /* crew hand-controller takeover                     */
#define GNC_APP_NAV_INF_EID       30  /* NAV relative solution lost / restored             */
#define GNC_APP_CAM_INF_EID       31  /* collision-avoidance manoeuvre started / complete   */
#define GNC_APP_UNDOCK_INF_EID    32  /* undocking armed, started, or a step reached       */
#define GNC_APP_UNDOCK_ERR_EID    33  /* undocking refused, timed out or given up          */
#define GNC_APP_HOLDPT0_INF_EID   34  /* autonomous hold point 0 (long approaches) reached */

#endif /* GNC_APP_EVENTIDS_H */

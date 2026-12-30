/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_EVENTIDS_H
#define NAV_EVENTIDS_H

/*
** NAV event IDs.
**
** Event IDs are part of the ground interface: the event log (DS fdr_evs
** files), the ground console and docs/OPERATIONS.md refer to them by number.
** Never renumber or reuse one; retire it with a comment instead.
*/

#define NAV_INIT_INF_EID      1
#define NAV_PIPE_ERR_EID      2
#define NAV_TBL_ERR_EID       3
#define NAV_TBL_VAL_ERR_EID   4
#define NAV_NOOP_INF_EID      5
#define NAV_RESET_INF_EID     6
#define NAV_CMD_ERR_EID       7
#define NAV_MSG_ERR_EID       8
#define NAV_FILTER_INF_EID    9  /* filter initialised from the LIDAR               */
#define NAV_FILTER_ERR_EID    10 /* divergence recovery / non-finite state reset    */
#define NAV_RELNAV_INF_EID    11 /* relative nav became valid / invalid             */
#define NAV_ATT_INF_EID       12 /* attitude became valid / invalid                 */
#define NAV_RPS_INF_EID       13 /* LIDAR acquired / lost the target                */
#define NAV_SENSOR_ERR_EID    14 /* malformed sensor reading discarded              */
#define NAV_BAD_DT_EID        15 /* SIM_STATE CycleDt_s out of range                */
#define NAV_ATT_FILTER_INF_EID 16 /* attitude filter initialised                    */
#define NAV_ATT_FILTER_ERR_EID 17 /* attitude filter divergence recovery / reset    */
#define NAV_ISS_ATT_LIM_EID   18 /* ISS attitude correction held at its limit        */
#define NAV_RELEASE_INF_EID   19 /* capture switch cleared: translation filter restarted */
#define NAV_CAM_INF_EID       20 /* relative nav went over to the docking camera, or back */

#endif /* NAV_EVENTIDS_H */

/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RCS_EVENTIDS_H
#define RCS_EVENTIDS_H

/*
** RCS event IDs.
**
** Event IDs are part of the ground interface: the event log (DS fdr_evs
** files), the ground console and docs/OPERATIONS.md refer to them by number.
** Never renumber or reuse one; retire it with a comment instead.
*/

#define RCS_INIT_INF_EID    1
#define RCS_PIPE_ERR_EID    2
#define RCS_TBL_ERR_EID     3
#define RCS_TBL_VAL_ERR_EID 4
#define RCS_NOOP_INF_EID    5
#define RCS_RESET_INF_EID   6
#define RCS_CMD_ERR_EID     7
#define RCS_REQ_ERR_EID     8
#define RCS_PROP_EID        9 /* propellant use above the limit (ERROR) / back below it */
#define RCS_THR_USE_EID     10 /* thruster taken out of use or returned (INFO), or refused (ERROR) */
#define RCS_THR_WEAK_EID    11 /* thruster found weak (ERROR), or delivering its thrust again (INFO) */
#define RCS_THR_OPEN_EID    12 /* thruster firing without being commanded (ERROR), or shut again (INFO) */
#define RCS_THR_ISOL_EID    13 /* isolation valve closed by RCS (ERROR) or by command, opened (INFO), or refused (ERROR) */

#endif /* RCS_EVENTIDS_H */

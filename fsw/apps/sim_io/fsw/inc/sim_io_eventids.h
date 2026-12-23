/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIM_IO_EVENTIDS_H
#define SIM_IO_EVENTIDS_H

/*
** SIM_IO event IDs.
**
** Event IDs are part of the ground interface: the event log (DS fdr_evs
** files), the ground console and docs/OPERATIONS.md refer to them by number.
** Never renumber or reuse one; retire it with a comment instead.
*/

#define SIM_IO_INIT_INF_EID     1
#define SIM_IO_PIPE_ERR_EID     2
#define SIM_IO_TBL_ERR_EID      3
#define SIM_IO_SOCKET_ERR_EID   4
#define SIM_IO_RX_READY_INF_EID 5
#define SIM_IO_RX_FRAME_ERR_EID 6
#define SIM_IO_RX_SEQ_INF_EID   7
#define SIM_IO_TX_ERR_EID       8
#define SIM_IO_NOOP_INF_EID     9
#define SIM_IO_RESET_INF_EID    10
#define SIM_IO_CMD_ERR_EID      11
#define SIM_IO_TBL_VAL_ERR_EID  12
#define SIM_IO_TASK_ERR_EID     13

#endif /* SIM_IO_EVENTIDS_H */

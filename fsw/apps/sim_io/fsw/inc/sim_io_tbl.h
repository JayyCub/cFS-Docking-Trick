/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIM_IO_TBL_H
#define SIM_IO_TBL_H

#include "common_types.h"

#define SIM_IO_CFG_TBL_NAME "CfgTbl"
#define SIM_IO_CFG_TBL_FILE "/cf/sim_io_cfg_tbl.tbl"

#define SIM_IO_HOST_NAME_LEN 64

/*
** SIM_IO link configuration. Copied once at init, when the sockets are
** opened. A table loaded later is validated and activated by the table
** service but does not move the open sockets; it is used once the app is
** restarted and reloads its table file.
*/
typedef struct
{
    uint16 ListenPort;                     /* UDP port the sim sends SIM_STATE to */
    uint16 DestPort;                       /* UDP port the sim takes commands on  */
    char   DestHost[SIM_IO_HOST_NAME_LEN]; /* sim host name or dotted-quad        */
} SIM_IO_CfgTbl_t;

#endif /* SIM_IO_TBL_H */

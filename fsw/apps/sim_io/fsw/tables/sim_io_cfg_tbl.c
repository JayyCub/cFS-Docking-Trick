/* SPDX-License-Identifier: Apache-2.0 */
#include "cfe_tbl_filedef.h"
#include "sim_io_tbl.h"

/*
** Default SIM_IO link configuration, matching the container port mapping in
** scripts/cfs-dev.sh: the simulation sends SIM_STATE to port 5005 in the container,
** and SIM_IO sends THRUSTER_CMD to the simulation at host.docker.internal:5006.
*/
SIM_IO_CfgTbl_t SIM_IO_CfgTbl = {
    .ListenPort = 5005,
    .DestPort   = 5006,
    .DestHost   = "host.docker.internal",
};

CFE_TBL_FILEDEF(SIM_IO_CfgTbl, SIM_IO.CfgTbl, SIM_IO link configuration, sim_io_cfg_tbl.tbl)

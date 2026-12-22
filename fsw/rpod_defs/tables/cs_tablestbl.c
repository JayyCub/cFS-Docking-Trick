/************************************************************************
 * NASA Docket No. GSC-19,200-1, and identified as "cFS Draco"
 *
 * Copyright (c) 2023 United States Government as represented by the
 * Administrator of the National Aeronautics and Space Administration.
 * All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License. You may obtain
 * a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 ************************************************************************/

/**
 * @file
 *  The CFS Checksum (CS) Application Default Tables Table Definition
 *
 *  RPOD mission: CS checksums every table that defines the vehicle's
 *  behaviour, in the background at CS_BACKGROUND_CYCLE (sch_lab_table.c).
 *  The first full pass after a table is loaded sets the reference; any
 *  later change is a miscompare (CS error event, TablesCSErrCounter),
 *  which LC WP 9 / AP 6 report to the ground.
 *
 *  Only tables that change by a ground load are listed. Tables their
 *  owner rewrites in flight are not: MD dwell tables (jam commands) and
 *  SC ATS buffers. After loading any listed table, send CS "Recompute
 *  Table" for it, or the new contents will miscompare against the old
 *  reference.
 */

/************************************************************************
** Includes
*************************************************************************/
#include "cfe.h"
#include "cfe_tbl_filedef.h"
#include "cs_msgdefs.h"
#include "cs_platform_cfg.h"
#include "cs_tbldefs.h"

CS_Def_Tables_Table_Entry_t CS_TablesTable[CS_MAX_NUM_TABLES_TABLE_ENTRIES] = {
    /* docking mission: guidance, navigation, thruster geometry, sim link */
    /*  0 */ { .State = CS_ChecksumState_ENABLED, .Name = "GNC_APP.ParamTbl"       },
    /*  1 */ { .State = CS_ChecksumState_ENABLED, .Name = "NAV.CfgTbl"             },
    /*  2 */ { .State = CS_ChecksumState_ENABLED, .Name = "RCS.ThrTbl"             },
    /*  3 */ { .State = CS_ChecksumState_ENABLED, .Name = "SIM_IO.CfgTbl"          },
    /* fault protection: watchpoints, actionpoints, response sequences */
    /*  4 */ { .State = CS_ChecksumState_ENABLED, .Name = "LC.LC_WDT"              },
    /*  5 */ { .State = CS_ChecksumState_ENABLED, .Name = "LC.LC_ADT"              },
    /*  6 */ { .State = CS_ChecksumState_ENABLED, .Name = "SC.RTS_TBL001"          },
    /*  7 */ { .State = CS_ChecksumState_ENABLED, .Name = "SC.RTS_TBL002"          },
    /*  8 */ { .State = CS_ChecksumState_ENABLED, .Name = "SC.RTS_TBL003"          },
    /*  9 */ { .State = CS_ChecksumState_ENABLED, .Name = "SC.RTS_TBL004"          },
    /* health and safety monitor */
    /* 10 */ { .State = CS_ChecksumState_ENABLED, .Name = "HS.AppMon_Tbl"          },
    /* 11 */ { .State = CS_ChecksumState_ENABLED, .Name = "HS.EventMon_Tbl"        },
    /* 12 */ { .State = CS_ChecksumState_ENABLED, .Name = "HS.MsgActs_Tbl"         },
    /* flight data recorder */
    /* 13 */ { .State = CS_ChecksumState_ENABLED, .Name = "DS.FILE_TBL"            },
    /* 14 */ { .State = CS_ChecksumState_ENABLED, .Name = "DS.FILTER_TBL"          },
    /* scheduler and telemetry routing */
    /* 15 */ { .State = CS_ChecksumState_ENABLED, .Name = "SCH_LAB.Schedule"       },
    /* 16 */ { .State = CS_ChecksumState_ENABLED, .Name = "TO_LAB.Subscriptions"   },
    /* file transfer, file manager, housekeeping */
    /* 17 */ { .State = CS_ChecksumState_ENABLED, .Name = "CF.config_table"        },
    /* 18 */ { .State = CS_ChecksumState_ENABLED, .Name = "FM.Monitor"             },
    /* 19 */ { .State = CS_ChecksumState_ENABLED, .Name = "HK.CopyTable"           },
    /* spare */
    /* 20 */ { .State = CS_ChecksumState_EMPTY,   .Name = ""                       },
    /* 21 */ { .State = CS_ChecksumState_EMPTY,   .Name = ""                       },
    /* 22 */ { .State = CS_ChecksumState_EMPTY,   .Name = ""                       },
    /* 23 */ { .State = CS_ChecksumState_EMPTY,   .Name = ""                       }
};

/*
** Table file header
*/
CFE_TBL_FILEDEF(CS_TablesTable, CS.DefTablesTbl, CS Tables Tbl, cs_tablestbl.tbl)

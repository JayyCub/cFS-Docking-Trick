/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DOCK_FDIR_H
#define DOCK_FDIR_H

/*
** Definitions shared by the docking-mission FDIR tables: the LC actionpoints
** (lc_def_adt.c) and the SC relative time sequences that respond to them
** (sc_rts001.c .. sc_rts004.c).
*/

/*
** SC RTS numbers. Each number is also the table file: RTS n is sc_rts00n.c.
** The ground console's "Re-arm FDIR" command starts DOCK_RTS_REARM by number,
** so don't renumber these.
*/
#define DOCK_RTS_POWER_ON 1 /* SC starts it at power-on: LC ACTIVE, RTS 2-4 enabled  */
#define DOCK_RTS_ABORT    2 /* GNC ABORT — link loss, NAV, corridor, attitude lost   */
#define DOCK_RTS_HOLD     3 /* GNC HOLD — under-delivery, LIDAR rejects, overspeed   */
#define DOCK_RTS_REARM    4 /* every LC actionpoint ACTIVE again (operator-started)  */

/* LC actionpoint that only reports (PASSIVE by design; RTS 4 restores it) */
#define DOCK_AP_TABLE_CHECKSUM 6 /* CS table miscompare (lc_def_adt.c AP 6) */

/*
** CCSDS command checksum for a command stored in an RTS: the XOR of every
** byte of the packet must be 0xFF. SC validates it before sending (header
** update is off), so it is computed here at compile time from the exact
** header bytes.
**   Primary header: MID (2), sequence {0xC0, 0x00}, length-7 (2)
**   Secondary header: function code, checksum
**   pxor: XOR of all payload bytes (0 for a command with no payload;
**         DOCK_U16_XOR for each uint16 payload field)
*/
#define DOCK_CKSUM(mid, size, fc, pxor)                                                          \
    (0xFF ^ (((mid) >> 8) & 0xFF) ^ ((mid)&0xFF) ^ 0xC0 ^ ((((size)-7) >> 8) & 0xFF) ^           \
     (((size)-7) & 0xFF) ^ ((fc)&0xFF) ^ ((pxor)&0xFF))
#define DOCK_U16_XOR(v) (((v)&0xFF) ^ (((v) >> 8) & 0xFF))

#endif /* DOCK_FDIR_H */

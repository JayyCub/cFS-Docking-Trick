/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_STATUS_H
#define NAV_STATUS_H

/*
** NAV status bits, carried in the solution and HK packets (nav_msg.h). Kept in
** their own header, free of cFE includes, so the estimation core
** (nav_filter.c), which has no cFE dependencies, can use them.
*/
#define NAV_STATUS_ATT_VALID    0x01u /* attitude filter initialised and its sigma within MaxAttSigma_rad   */
#define NAV_STATUS_RATE_VALID   0x02u /* body rate measured by the gyro this cycle                         */
#define NAV_STATUS_RELNAV_VALID 0x04u /* relative position + velocity good enough to steer on              */
#define NAV_STATUS_FILTER_INIT  0x08u /* translation filter initialised                                    */
#define NAV_STATUS_RPS_USED     0x10u /* LIDAR fix accepted this cycle                                     */
#define NAV_STATUS_RPS_REJECTED 0x20u /* LIDAR fix failed the innovation gate this cycle                   */
#define NAV_STATUS_DV_VALID     0x40u /* DeltaV_B is a measurement (IMU valid) this cycle                  */
#define NAV_STATUS_ST_USED      0x80u /* star tracker fix accepted by the attitude filter this cycle       */
#define NAV_STATUS_POSE_USED    0x100u /* LIDAR pose (relative attitude) accepted this cycle               */
#define NAV_STATUS_ATT_REJECTED 0x200u /* an attitude fix failed the innovation gate this cycle            */
#define NAV_STATUS_LVLH_VALID   0x400u /* ISS state vector held and fresh enough: LVLH frame known        */
#define NAV_STATUS_GPS_USED     0x800u /* relative-GPS position fix accepted this cycle                    */
#define NAV_STATUS_CAM_USED     0x1000u /* docking camera fix accepted this cycle                  */
#define NAV_STATUS_CAM_REJECTED 0x2000u /* docking camera fix failed the innovation gate this cycle */

#endif /* NAV_STATUS_H */

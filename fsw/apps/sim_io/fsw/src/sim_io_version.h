/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIM_IO_VERSION_H
#define SIM_IO_VERSION_H

/*
** SIM_IO version, reported in the NOOP event.
**
** MAJOR: incompatible change to a command, telemetry packet or table layout.
** MINOR: new capability, interfaces backward compatible.
** REVISION: bug fix or tuning with no interface change.
*/

#define SIM_IO_MAJOR_VERSION 1
#define SIM_IO_MINOR_VERSION 0
#define SIM_IO_REVISION      0

#endif /* SIM_IO_VERSION_H */

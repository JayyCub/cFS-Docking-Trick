# SIM_IO: vehicle device interface

SIM_IO is the only docking app that talks to anything outside the Software Bus.
On a flight vehicle this layer would be the device drivers (1553, SpaceWire,
UART). Here the "hardware" is the Trick/JEOD simulation, reached over the
SimLink UDP protocol (`fsw/inc/simlink_icd.h`). Everything downstream sees plain
SB messages, so NAV, GNC and RCS do not know whether they fly a simulation or
real avionics.

```
Trick --UDP SIM_STATE--> SIM_IO --SIM_STATE--> NAV --> GNC --> RCS --THRUSTER_CMD--> SIM_IO --UDP--> Trick
```

The chain runs lock-step. Each SIM_STATE frame is one control cycle, and the
simulation waits for the THRUSTER_CMD that echoes its `Seq` before it steps.

## Tasks

| Task | Does |
|---|---|
| main (`SIM_IO_Main`) | SB pipe: THRUSTER_CMD from RCS (sent to the simulation over UDP), SEND_HK, ground commands |
| `SIM_IO_RX` child | Blocks on the UDP socket, checks each SimLink frame (sync, version, type, length, CRC-16) and publishes it as SIM_STATE |

The rx task reopens its socket after an error and retries a failed bind every
second. A bad frame is reported once per run of bad frames; HK counts each one.

## Interfaces

| MID | Name | Direction |
|---|---|---|
| `0x1896` | `SIM_IO_CMD_MID` | ground commands in |
| `0x1897` | `SIM_IO_SEND_HK_MID` | SCH_LAB 1 Hz HK request in |
| `0x0898` | `SIM_IO_THRUSTER_CMD_MID` | from RCS: valve on-times plus achieved impulse, sent to the simulation |
| `0x0896` | `SIM_IO_HK_TLM_MID` | HK telemetry out (`SIM_IO_HkTlm_t`) |
| `0x0897` | `SIM_IO_SIM_STATE_MID` | one per simulation cycle out; it is also NAV's wakeup |

Commands (`fsw/inc/sim_io_msg.h`): `NOOP` (0, reports the version and SimLink
version), `RESET_COUNTERS` (1, also re-arms the EVS filters).

HK reports frame counters (good, bad frame, bad CRC, Seq gaps, Seq restarts),
tx counters (sent, errors, commands answering an older Seq) and the last `Seq` /
sim time received.

## Table

`SIM_IO.CfgTbl` (`fsw/tables/sim_io_cfg_tbl.c`, `fsw/inc/sim_io_tbl.h`) holds
the UDP listen port, the destination port and the destination host. SIM_IO copies
it at init, when it opens the sockets, and does not hold the table. A table
loaded later is validated and activated, but the open sockets only move when the
app restarts and reloads its table file.

## Events

IDs are in `fsw/inc/sim_io_eventids.h`. `SIM_IO_SOCKET_ERR_EID` and
`SIM_IO_TX_ERR_EID` are binary-filtered: the first 8 are sent, and
`RESET_COUNTERS` re-arms them.

## Files

| File | Contents |
|---|---|
| `fsw/src/sim_io.c` | app main loop, init, commands, HK |
| `fsw/src/sim_io_link.c` | rx task, frame validation, tx socket, THRUSTER_CMD encoding |
| `fsw/inc/simlink_icd.h` | the SimLink wire format, shared with the simulation's bridge |
| `fsw/src/sim_io_version.h` | app version (reported by NOOP) |

SIM_IO is tested first by `tools/simlink_smoke.py`, a Python stand-in for the
simulation that speaks SimLink to the real cFS executable.

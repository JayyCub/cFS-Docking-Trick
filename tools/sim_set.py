#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Set (or read) a variable in the running Trick simulation through its variable
server, e.g. to inject a fault mid-run:

    tools/sim_set.py hw.sensors.imu_fail 1        # IMU stops reporting
    tools/sim_set.py hw.sensors.rps_fail 1        # LIDAR blind
    tools/sim_set.py hw.rcs.enabled[5] 0          # Draco T05 fails closed
    tools/sim_set.py docking.mech.mode            # read a value

Port: RPOD_VS_PORT (default 7777).
"""

import argparse
import os
import socket
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("var", help="Trick variable, e.g. hw.sensors.imu_fail")
    ap.add_argument("value", nargs="?", help="value to set (omit to read)")
    a = ap.parse_args()
    var = a.var
    port = int(os.environ.get("RPOD_VS_PORT", "7777"))
    try:
        s = socket.create_connection(("127.0.0.1", port), timeout=3)
    except OSError as e:
        print("cannot reach the sim's variable server on port %d: %s" % (port, e))
        return 1
    with s:
        if a.value is not None:
            s.sendall(('trick.var_set("%s", %s)\n' % (var, a.value)).encode())
            time.sleep(0.2)
        s.sendall(('trick.var_pause()\ntrick.var_ascii()\ntrick.var_add("%s")\ntrick.var_send()\n' % var).encode())
        reply = s.recv(4096).decode(errors="replace").strip().split("\t")
    value = reply[1] if len(reply) > 1 else "?"
    print("%s = %s" % (var, value))
    return 0 if value != "BAD_REF" else 1


if __name__ == "__main__":
    sys.exit(main())

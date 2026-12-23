# SPDX-License-Identifier: Apache-2.0
# Nominal run with Trick's per-job frame logging on (profiling).
exec(compile(open("RUN_nominal/input.py", "rb").read(), "RUN_nominal/input.py", "exec"))
trick.frame_log_on()

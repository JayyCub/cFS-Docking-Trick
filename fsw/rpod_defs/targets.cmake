######################################################################
#
# RPOD mission: target and application selection for the cFE build
#
# One flight computer (cpu1) running the docking mission apps, the NASA
# lab apps for the ground link and scheduler, and the NASA mission apps
# that provide fault protection, recording, health and file services.
#
# The NASA template this file started from (nasa/cFS sample_defs) documents
# every variable used here; see cfe/cmake/sample_defs/targets.cmake.
#
######################################################################

# Compiled into the build data and used to filter git tags for the version string
SET(MISSION_NAME "RPOD")

# Compiled into the build data structure; the PSP may use it
SET(SPACECRAFT_ID 0x42)

# NASA mission apps, built as loadable modules and started by
# generate_startup.cmake:
#   lc  Limit Checker        - decides when a measurement is a fault
#   sc  Stored Command       - runs the HOLD / ABORT / re-arm sequences
#   ds  Data Storage         - onboard flight data recorder
#   hs  Health and Safety    - app monitor, CPU and event watch
#   cs  Checksum             - background integrity checks of tables and code
#   cf  CFDP                 - file downlink
#   fm  File Manager         - onboard file commands
#   hk  Housekeeping         - combined telemetry packets
#   md  Memory Dwell         - dwell telemetry on memory addresses
#   mm  Memory Manager       - memory peek / poke / dump / load
LIST(APPEND MISSION_GLOBAL_APPLIST lc sc ds hs cs cf fm hk md mm)

SET(MISSION_CPUNAMES cpu1)

# cpu1: the flight computer. Docking mission apps (this repository):
#   sim_io   device I/O to the vehicle hardware (SimLink)
#   nav      navigation filters
#   gnc_app  guidance, phase logic and control
#   rcs      thruster selection and pulse widths
SET(cpu1_PROCESSORID 1)
SET(cpu1_APPLIST ci_lab to_lab sch_lab sim_io nav rcs gnc_app)

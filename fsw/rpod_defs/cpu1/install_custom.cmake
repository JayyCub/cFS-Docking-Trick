# cpu1 install customisation: table include paths and the startup script.

# For the native builds, include a wrapper script to start cFS on the container.
if (${SIMULATION} MATCHES "^native")
    install(PROGRAMS ${CMAKE_CURRENT_LIST_DIR}/container-start DESTINATION cpu1)
endif()

# Tables that route, schedule, watch or record other apps' messages need those
# apps' public headers (message IDs, command codes, packet layouts):
#   to_lab + sch_lab   telemetry routing and the scheduler
#   lc + sc            fault protection (watchpoints, actionpoints, RTSs)
#   ds + hs            flight data recorder and the app monitor
#   hk                 the vehicle summary packet, built from all of the above
#   md                 memory dwell on GNC internals: also GNC's private header
set(APP_INCLUDE_TABLE_LIST
    $<TARGET_PROPERTY:ci_lab,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:to_lab,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:sch_lab,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:hs,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:cf,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:md,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:mm,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:cs,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:fm,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:lc,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:sc,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:ds,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:hk,INCLUDE_DIRECTORIES>
    # docking mission apps
    $<TARGET_PROPERTY:gnc_app,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:sim_io,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:rcs,INCLUDE_DIRECTORIES>
    $<TARGET_PROPERTY:nav,INCLUDE_DIRECTORIES>
)

foreach(TBL_APP to_lab sch_lab lc sc ds hs hk md)
    target_include_directories(${TBL_APP}.table INTERFACE ${APP_INCLUDE_TABLE_LIST})
endforeach()
target_include_directories(md.table INTERFACE $<TARGET_PROPERTY:gnc_app,SOURCE_DIR>/fsw/src)

# This executes the startup script generator
install(SCRIPT ${MISSION_DEFS}/generate_startup.cmake)
install(CODE "generate_cfs_startup_script(\"${TGTNAME}/${INSTALL_SUBDIR}\" ${${TGTNAME}_APPLIST})")

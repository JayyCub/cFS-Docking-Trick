# Writes cfe_es_startup.scr for a CPU: the apps ES loads at power-on, in order.
#
# Columns: type, module, entry point, app name, priority, stack, (unused), exception action.
# Lower priority numbers run first. The device and GNC apps sit above the
# NASA services so the lock-step cycle is never starved by background work
# (CS checksumming, CF file transfer, HK packet building).
function (generate_cfs_startup_script CFS_INSTALL_DIR)
    set (STARTUP_FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/${CFS_INSTALL_DIR}/cfe_es_startup.scr")

    file (WRITE ${STARTUP_FILE}
        "CFE_APP, sch_lab,     SCH_LAB_AppMain,    SCH_LAB,      35,   32768, 0x0, 0;\n"
        "CFE_APP, ci_lab,      CI_LAB_AppMain,     CI_LAB,       40,   32768, 0x0, 0;\n"
        "CFE_APP, to_lab,      TO_LAB_AppMain,     TO_LAB,       45,   32768, 0x0, 0;\n"
        "CFE_APP, sim_io,      SIM_IO_Main,        SIM_IO,       54,   32768, 0x0, 0;\n"
        "CFE_APP, rcs,         RCS_Main,           RCS,          54,   32768, 0x0, 0;\n"
        "CFE_APP, nav,         NAV_Main,           NAV,          55,   32768, 0x0, 0;\n"
        "CFE_APP, gnc_app,     GNC_APP_Main,       GNC_APP,      55,   32768, 0x0, 0;\n"
    )

    # NASA mission apps, if this CPU's build includes them
    set(CFS_APP_STARTUP_ORDER lc cf ds fm hk hs mm sc md cs)
    foreach(APP ${CFS_APP_STARTUP_ORDER})
        list(FIND ARGN ${APP} SHOULD_START)
        if (SHOULD_START GREATER -1)
            string(TOUPPER "${APP}" APP_UPPER)
            file (APPEND ${STARTUP_FILE}
                "CFE_APP, ${APP},  ${APP_UPPER}_AppMain, ${APP_UPPER}, 70,  131072, 0x0, 0;\n"
            )
        endif()
    endforeach()

endfunction(generate_cfs_startup_script)

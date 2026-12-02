exec(compile(open("RUN_nominal/input.py","rb").read(),"RUN_nominal/input.py","exec"))
dr = trick.DRAscii("dbg")
dr.set_freq(trick.DR_Always)
dr.set_cycle(0.005)
for v in ["docking.mech.ring_load_N","docking.mech.mode","contact.contact.active",
          "contact.ring_surface.contact_force[0]","contact.ring_surface.contact_force[1]","contact.ring_surface.contact_force[2]",
          "docking.mech.ring_disp[0]","docking.mech.ring_disp[1]","docking.mech.ring_disp[2]",
          "docking.mech.ring_force[2]","contact.iss_surface.contact_force[0]","contact.dragon_surface.contact_force[2]"]:
    dr.add_variable(v)
trick.add_data_record_group(dr, trick.DR_Buffer)
trick.exec_set_terminate_time(1.0)

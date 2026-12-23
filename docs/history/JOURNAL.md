# Project Journal

Progress snapshots as the project developed, kept as written. The current system is described in [ARCHITECTURE.md](../ARCHITECTURE.md).

**Unity scene with Crew Dragon and ISS models**

![Unity scene — front view](img/Unity_Scene_img1.png)

![Unity scene — approach view](img/Unity_Scene_img2.png)

**Blender shading work on the vehicle models**
I was able to import Kerbal Space Program models into Blender instead of creating 3D models from scratch. However, there was plenty of issues to still fix. For example, it took a while to figure out why part of the ship was completely chrome. Turns out a value in the shading configuration was set to max.

![Blender shading](img/Blender_Shading_Struggles.png)
Also next I need to figure out why my shading and surfaces didn't transfer to Unity.

**June 8th Update**
I think I finally fixed my git history and am now using Git LFS for large files.

The scene in Unity looks a lot better now with materials and textures (mostly) correctly added in

![Unity scene — close view](img/Unity_Scene_img3.png)

![Unity scene — far view](img/Unity_Scene_img4.png)

**June 23rd Update: RCS Plumes and Multi-Camera System**

I was getting tired of math and deep issues with GNC so I just went for two big visual and usability improvements.

First, proper RCS thruster plumes. Each of the 16 Draco thrusters now emits a particle-based exhaust plume driven live from the throttle state, plus a mesh-based glow cone that fades in and out smoothly when a thruster fires or cuts off. The thruster model was also updated to be physically accurate — Draco thrusters are binary (on/off at full thrust), so the pseudo-inverse allocator now snaps outputs to either full power or zero rather than fractional levels. Torque cancellation that was previously handled by proportional throttles is now left to the rate damping controller, which is more representative of how real Dragon GNC works.

Second, a multi-camera system. The sim now has four switchable cameras: the original nose/docking cam (key `1`), two manually-placed ISS robotic cameras that can pan and zoom (keys `2` and `3`), and a third-person chase cam that smoothly follows Dragon from behind (key `4`). A small HUD in the corner always shows which camera is active. The screenshot below is the ISS approach camera looking out at Dragon on final approach with plumes firing.

![ISS approach camera — Dragon on approach with RCS plumes](img/Unity_Scene_img5.png)

**July 21st Update: Dual-Mode Stream/Utility UI**

Replaced the old IMGUI debug overlay with a proper Canvas-based HUD with two modes. Stream mode is the compact overlay meant for recording — just the essentials plus a thruster-firing ring. Utility mode is for actually debugging a run: three collapsible slide-out panels (positional/attitude data with per-axis roll/pitch/yaw gauges, a detailed thruster-firing diagram, and a raw command/condition debug panel), each tucked out of the way behind a pull-tab when you don't need it.

CORRECT phase, 25.82 m out, station-keeping axially while killing lateral drift:

![Utility UI — CORRECT phase, 25.82m range](img/Utility_UI_Correct_Phase.png)

APPROACH phase, 5.34 m out, corridor confirmed:

![Utility UI — APPROACH phase, 5.34m range](img/Utility_UI_Approach_5m.png)

APPROACH phase, 2.91 m out, final closure with attitude gauges in frame:

![Utility UI — APPROACH phase, 2.91m range](img/Utility_UI_Approach_3m.png)

DOCKED:

![Utility UI — DOCKED](img/Utility_UI_Docked.png)

**August 29th Update: UI Toolkit Rewrite**

Spent today ripping out the Canvas-based HUD from the July 21st update and rebuilding it on Unity's UI Toolkit (UXML/USS) instead of hand-built RectTransform hierarchies constructed line-by-line in C#. Layout, colors, and spacing now live in stylesheet files that can be tweaked directly — including live in the Editor's UI Builder — without touching C# or recompiling. Also simplified the dual-mode Stream/Utility toggle down to a single always-visible layout, swapped the attitude gauges for plain roll/pitch/yaw + rate-of-change readouts, and moved the debug panel's show/hide from an on-screen tab to a keyboard shortcut (F3) after its position kept fighting the slide-out animation.

Also landed a scripted docking-alignment funnel (`DockingContactConstraint.cs`) that replaces real mesh contact between the chaser petals and the station port during final approach — removes the "glitching away" instability from convex-hull-vs-concave-mesh contact while still camming a slightly misaligned ship into alignment as it seats.

APPROACH phase, 2.99 m out, looking through the docking ring at Columbus with the rebuilt HUD:

![Docking-camera view through the ring, 2.99m out, new UI Toolkit HUD](img/Unity_Scene_POV_8_29.png)

APPROACH phase, 3.83 m out, RCS thrusters firing on final approach:

![Wide view of Dragon on approach with RCS plumes firing, new UI Toolkit HUD](img/Unity_Scene_Wide_8_29.png)

**September 26th – October 4th: The Realism Overhaul**

Up to this point, Unity was quietly doing a lot of the flight software's job: it computed navigation from perfect truth, picked which thrusters to fire, and raised the mode flags. Over five phases I moved every one of those jobs into cFS. Unity now only produces noisy sensor readings and opens valves, and the flight software has to navigate with Kalman filters, allocate its own thrusters, and protect itself with NASA's Limit Checker and Stored Command apps. Along the way I built a Python test harness that stands in for Unity against the real cFS executable, and a Monte Carlo harness that flies the flight code hundreds of times. The Monte Carlo found that 32 % of aborts drifted back into the station, so ABORT is now a real collision-avoidance manoeuvre, and 100 % of aborts stay clear. See [ARCHITECTURE.md §14](../ARCHITECTURE.md#14-how-we-got-here) for the details.

**December 1st: Unity Out, NASA Trick and JEOD In**

Unity is gone. The world Dragon flies in is now a NASA Trick simulation built on JEOD, NASA's orbital dynamics package: both vehicles in a real orbit with Earth's gravity field, the atmosphere, the Sun and Moon. That broke a lot of comfortable assumptions. The star tracker now reports attitude relative to the stars, the gyro reads orbit rate even when the chaser is "holding still", and flight software has to work out where LVLH is from a GPS state vector the ISS broadcasts. All of it right-handed now, so the flight software and its tables were converted too.

Docking is real contact physics now: the capture ring is its own body with guide petals that physically cam the vehicle into line, latches that only catch when they physically line up, then retraction and hard capture. The ISS pushes back through its control-moment gyros, and re-trims its attitude once Dragon's mass is hanging off the front.

The 3D view is a three.js page fed by Trick's variable server, with the simulation's truth on one side of the HUD and what the flight software believes on the other.

Final approach through Dragon's docking camera, latched on (soft capture):

![Docking camera at soft capture](../img/Viewer_DockingCam_SoftCapture.png)

The models line up at the docked pose: Dragon's ring on PMA-2 / IDA-2 at Node 2 forward:

![Docked alignment of the Dragon and ISS models](../img/Viewer_Docked_Alignment.png)

Debug view (`G`) with the contact geometry the simulation actually uses, and the approach corridor:

![Viewer debug geometry](../img/Viewer_Debug_Geometry.png)

**December 22nd: Its Own Project**

The flight software moved out of a fork of NASA's cFS bundle and into this repository, with each NASA component pinned as its own submodule and the mission's configuration in one place. The NASA apps that had been sitting idle now do real jobs: CS checksums every table that defines the vehicle's behaviour and LC raises an alert if one changes in memory, HK packs a one-packet vehicle summary for a thin downlink, MD samples GNC's internal state by symbol name, and MM can peek and poke memory from the ground. The ground tools were rebuilt around one mission database that tests check against the flight-software headers, and CI now builds the flight software and flies the smoke test on every push.


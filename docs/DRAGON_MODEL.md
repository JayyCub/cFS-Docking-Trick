# Dragon model: reference images

The capsule, trunk and docking mechanism drawn by the 3D viewer. The model is built in code, from formulas and the dimensions in [crew_dragon.js](../ground/viewer/crew_dragon.js); no mesh or texture file is imported, except the artwork of the NASA insignia. The flags and insignia are placed from NASA photographs; the SpaceX and Dragon logos of the real capsule are left out. The Draco nozzles, docking port and soft-capture ring come from the simulation's geometry.

Directions are in the Dragon structural frame: +Z out of the docking port, +Y crew up, +X crew left.

## Orthographic views

No perspective and a transparent background. Every image in this section has the same scale: 6 mm per pixel at full size (1000 pixels = 6 m).

### Nose cone open, capture ring extended

| Left (+X) | Right (−X) | Top (+Y, nose hinge) | Bottom (−Y, side hatch) |
|:-:|:-:|:-:|:-:|
| <img src="img/dragon/left_open.png" width="210" alt="Dragon left side, nose cone open"> | <img src="img/dragon/right_open.png" width="210" alt="Dragon right side, nose cone open"> | <img src="img/dragon/top_open.png" width="210" alt="Dragon top, nose cone open"> | <img src="img/dragon/bottom_open.png" width="210" alt="Dragon bottom, nose cone open"> |

### Nose cone closed, capture ring retracted

| Left (+X) | Right (−X) | Top (+Y, nose hinge) | Bottom (−Y, side hatch) |
|:-:|:-:|:-:|:-:|
| <img src="img/dragon/left_closed.png" width="210" alt="Dragon left side, nose cone closed"> | <img src="img/dragon/right_closed.png" width="210" alt="Dragon right side, nose cone closed"> | <img src="img/dragon/top_closed.png" width="210" alt="Dragon top, nose cone closed"> | <img src="img/dragon/bottom_closed.png" width="210" alt="Dragon bottom, nose cone closed"> |

### Ends

| Front, nose open | Front, nose closed | Aft, into the trunk |
|:-:|:-:|:-:|
| <img src="img/dragon/front_open.png" width="280" alt="Dragon from the front, nose cone open"> | <img src="img/dragon/front_closed.png" width="280" alt="Dragon from the front, nose cone closed"> | <img src="img/dragon/aft.png" width="280" alt="Dragon from behind, looking into the trunk at the heat shield"> |

### Main dimensions

As drawn, from `DIM` in [crew_dragon.js](../ground/viewer/crew_dragon.js).

| Part | Size |
|---|---|
| Capsule diameter, at the shoulder | 4.00 m |
| Trunk diameter | 3.72 m |
| Span across the fins | 5.00 m, plus the edge trim |
| Length, trunk to tip of the closed nose | 8.2 m |
| Trunk length | 3.60 m |
| Sidewall angle | 15° |
| Nose cone opening angle | 118° |

## Perspective views

| Front, nose open | Aft, nose closed |
|:-:|:-:|
| <img src="img/dragon/persp_front.png" width="430" alt="Dragon from the front left, nose cone open"> | <img src="img/dragon/persp_aft.png" width="430" alt="Dragon from behind and to the right, nose cone closed"> |

The docking port, with the soft-capture ring extended and its three guide petals:

<img src="img/dragon/port.png" width="700" alt="Docking port and extended soft-capture ring">

## In the scene

The viewer replaying a recorded docking (Monte Carlo seed 19), with the panels and the approach corridor hidden. Vehicle positions are those of the flight, the Sun is where it was, and the plumes show the firings the flight software commanded.

Final approach, 4.7 m from the port:

![Dragon on final approach to the ISS forward port](img/dragon/scene_approach.jpg)

Hard-mated:

![Dragon docked to the ISS forward port](img/dragon/scene_docked.jpg)

From ahead, nose open and ring extended:

![Dragon seen from ahead over the Earth](img/dragon/scene_front.jpg)

Closing from 15 m, with the station ahead:

![Dragon and the station from behind](img/dragon/scene_station.jpg)

Dracos firing, just outside the 20 m hold point:

![Dragon firing its Draco thrusters](img/dragon/scene_plumes.jpg)

Not affiliated with or endorsed by NASA or SpaceX. ISS model: NASA.

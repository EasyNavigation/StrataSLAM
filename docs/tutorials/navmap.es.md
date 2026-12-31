---
english: 8262e04772a1
---

# Convertir el mapa en un NavMap

[NavMap](https://github.com/EasyNavigation/NavMap) guarda un edificio como **una sola malla de triángulos** en vez de una
rejilla por planta. Cada triángulo es una **NavCel**, y lleva todo lo que quieras saber de ese trozo de suelo. Todas las
plantas están en el mismo mapa, y los ascensores, las escaleras y las rampas son enlaces entre ellas, así que un
planificador puede buscar una ruta que cambie de planta.

[![Las tres plantas del edificio como una sola malla, cada una de un color, unidas por los enlaces del ascensor](../media/maps_3d/navmap.jpg)](../media/maps_3d/index.html?map=navmap){ .strata-3d }

*El edificio del [tutorial del ascensor](real-building.md) como NavMap: 110 519 NavCels en 2.6 MB, con las plantas
dibujadas por separado. En amarillo, el ascensor. Ábrelo para colorear el suelo según el coste, la altura libre o la
distancia a donde pasó el robot.*

## 1. Instala el conversor

`strataslam_to_navmap` es parte de NavMap, en su paquete `navmap_tools`, y lee la carpeta de un mapa de StrataSLAM.
StrataSLAM no necesita NavMap, ni al revés.

!!! note "Nota"
    El conversor sigue en revisión, en la [pull request 49 de NavMap](https://github.com/EasyNavigation/NavMap/pull/49).
    Hasta que se incorpore, clona su rama, como se ve abajo.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/navmap_ws/src && cd ~/navmap_ws/src
git clone -b strataslam-importer https://github.com/EasyNavigation/NavMap.git
cd ~/navmap_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to navmap_tools navmap_rviz_plugin --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 2. Prepara el mapa

El conversor saca la forma del suelo, y casi todo lo que escribe en cada NavCel, de la transitabilidad del mapa:

```bash
strataslam fuse ~/strataslam_maps/summit
strataslam traversability ~/strataslam_maps/summit --max-step 0.05 --max-slope 10 --height 0.8 --width 0.6
```

Sáltate el que tu perfil ya haga cada vez que guarda (`fuse_on_save`, `output.traversability`). Sin la transitabilidad
también funciona, pero con menos capas y con las rampas cortadas.

## 3. Convierte

```bash
ros2 run navmap_tools strataslam_to_navmap --map ~/strataslam_maps/summit --output ~/summit.navmap
```

```text
summit.navmap: 70102 vertices, 110519 NavCels at 0.2 m from 1163867 ground points, 4 transition link(s)
  floor 0: 48064 NavCels
  floor 1: 31617 NavCels
  floor 2: 29853 NavCels
  layers: strataslam_floor strataslam_clearance strataslam_driven strataslam_ground_height ...
```

Tarda unos 20 segundos. Las opciones que te pueden interesar:

| Opción | Por defecto | Qué hace |
| --- | --- | --- |
| `--resolution` | 0.2 m | La NavCel más pequeña. Menos es más fino y más pesado |
| `--floors 0,2` | todas | Solo esas plantas |
| `--band` | 0.3 m | Los puntos así de cerca del suelo son suelo |
| `--transition-radius` | 1 m | Hasta qué distancia de los extremos de un ascensor o una escalera se marcan las NavCels |
| `--odometry` | desactivada | Coloca las plantas donde las dejó la odometría, no donde las puso `fuse` |
| `--frame-id` | `map` | El marco del NavMap |

`--help` lista las demás, que dan forma a la malla (pendiente, agujeros, trozos aislados).

Si el mapa está [situado en la Tierra](gnss.md), junto al NavMap se escribe `summit.georef.yaml`: la latitud, la longitud
y el rumbo del origen de `map`, para los que el fichero `.navmap` no tiene sitio.

## Qué tiene cada NavCel

![Los triángulos alrededor del ascensor de la planta 0, vistos desde arriba: en azul claro, el suelo que un robot puede cruzar; en azul oscuro, el que no](../media/docs_navmap_mesh.png)

*Las NavCels alrededor del ascensor de la planta 0, desde arriba: 22 por 11 m. Cada una es la mitad de un cuadrado de
20 cm, el valor por defecto; `--resolution` lo cambia.*

Una NavCel es un triángulo: tres vértices en el marco `map`, su normal, su área y sus tres vecinas. Además, tiene un valor
en cada **capa**:

| Capa | Qué dice de ese trozo de suelo | Valores |
| --- | --- | --- |
| `strataslam_floor` | a qué planta pertenece | el número de la planta **más uno**; 0, ninguna |
| `strataslam_cost` | si *tu* robot puede cruzarlo, según los límites dados a `traversability` | los de Nav2: 0 libre, 254 infranqueable, 255 desconocido |
| `strataslam_occupancy` | si ahí hay algo, según el mapa de ocupación | los mismos |
| `strataslam_ground_height` | la altura del suelo, en el marco de su planta | m |
| `strataslam_step` | el mayor salto hasta una celda vecina | m |
| `strataslam_slope` | la inclinación del suelo | grados |
| `strataslam_roughness` | lo irregular que es el suelo | m |
| `strataslam_clearance` | la altura libre por encima, hasta lo primero que hay | m |
| `strataslam_no_ground` | un hueco por el que se ve hacia abajo: el de una escalera, un atrio | 0 o 1 |
| `strataslam_driven` | a qué distancia está de donde pasó el robot | m |
| `strataslam_transient` | con qué frecuencia estaba vacío un sitio donde a veces se vio algo: cerca de 1, una persona que pasó; 0.35, algo que estaba dos de cada tres veces; 0, siempre igual, libre u ocupado | de 0 a 1 |
| `strataslam_observed_free` | espacio libre: el sensor vio más allá, así que ahí no hay nada. No dice nada del suelo | 0 o 1 |
| `strataslam_gnss_error` | cuánto se equivoca ahí el receptor GPS, en un mapa [hecho con uno](gnss.md) | m; infinito sin señal |
| `strataslam_gnss_trust` | la probabilidad de que ahí el receptor se equivoque en menos de 2 m | de 0 a 1 |
| `strataslam_transition` | aquí empieza o termina un ascensor, una escalera o una rampa | 0 nada, 1 escalera, 2 rampa, 3 ascensor, 4 vuelo, 5 desconocido |

Donde StrataSLAM no midió algo, las capas en metros y en grados tienen `NaN`. NavMap añade dos capas propias, `elevation`
(la altura en `map`) y `support` (de cuántos datos sale el triángulo).

![Cuatro planos de la planta 2, uno por capa: el coste, la altura libre, la distancia a donde pasó el robot y el lugar del ascensor](../media/docs_navmap_layers.png)

*Cuatro capas de la planta 2. Gris: sin medir.*

Hay dos cosas que un valor por NavCel no puede decir, y van aparte:

- **Los enlaces**: cada viaje en ascensor, escalera o rampa del mapa une la NavCel de la que sale con aquella a la que
  llega, y dice de qué tipo es. Aquí hay cuatro, uno por viaje.
- **Lo que puede hacer el robot**: solo `strataslam_cost` depende del robot. Para otro robot, repite los pasos 2 (con sus
  límites) y 3.

## 4. Míralo

```bash
ros2 run navmap_tools navmap_publisher --input ~/summit.navmap
rviz2          # Add > By topic > /navmap > NavMap, con map como «Fixed Frame»
```

El selector de capas de RViz2 colorea la malla con cualquiera de ellas, y *Draw Edges* muestra los triángulos.

## 5. Úsalo en tu programa

```cpp
#include "navmap_ros/navmap_io.hpp"

navmap::NavMap map;
navmap_ros::io::load_from_file("summit.navmap", map);

for (std::size_t c = 0; c < map.navcels.size(); ++c) {
  const double cost = map.layer_get<double>("strataslam_cost", c);
  const double height = map.layer_get<double>("strataslam_clearance", c);   // NaN: sin medir
}
for (const auto & link : map.links()) {
  // link.from y link.to son NavCels; link.type es RAMP, STAIRS, ELEVATOR o GENERIC
}
```

## ¿NavMap o los mapas de ocupación?

| | [Los mapas de ocupación](navigate.md) | NavMap |
| --- | --- | --- |
| Para | Nav2, tal como es | planificadores que leen NavMap, como los de EasyNav |
| El edificio | un mapa por planta, que se cambia al cambiar de planta | un solo mapa con todas las plantas |
| Las rampas | planas, con su pendiente como coste | con su forma real |
| Una ruta entre plantas | la divides tú | por los enlaces |

---
english: fdb37677795e
---

# Unir las plantas: `strataslam fuse`

Cada planta se mapea en su propio marco, y se sitúa donde el robot entró en ella. Ese sitio lleva la deriva de la
odometría. `fuse` busca el mejor sitio para cada una con todo lo que sabe: los viajes en ascensor, las escaleras y las
paredes que las plantas comparten.

![Dos planos de las tres plantas de un edificio, una encima de otra: antes, sus paredes están separadas unos metros; después, coinciden](../media/docs_fuse_before_after.png)

*Las tres plantas del [tutorial del ascensor](../tutorials/real-building.md), desde arriba. Antes, las paredes de cada
planta están donde las dejó la odometría; después, coinciden.*

[![Las tres plantas del edificio, una encima de otra, cada una de su color, con el recorrido del robot por ellas](../media/maps_3d/building.jpg)](../media/maps_3d/index.html?map=building&view=0){ .strata-3d }

*Lo mismo en 3D: cambia de una vista a la otra y las plantas se mueven a su sitio.*

```bash
strataslam fuse <map_dir>
```

```text
floors:
  - floor: 0
    theta: 8.40148785865e-22
    t: [2.40974289117e-22, -3.39092501638e-22, 2.66881684109e-26]
  - floor: 1
    theta: -3.12891934786
    t: [-0.53474591548, -0.0858890428211, 4.09504462873]
  - floor: 2
    theta: -3.11819145059
    t: [-1.72332271012, 0.0148115000389, 7.75071562692]
# written to summit/fused
```

Para cada planta, su giro (`theta`, rad) y su posición (`t`: x, y, z en metros) en el edificio. `<map_dir>/fused/`
tiene:

| Fichero | Qué es |
| --- | --- |
| `global_cloud.pcd` | el edificio en una sola nube |
| `floor_transforms.yaml` | las posiciones que se ven arriba |
| `fusion_report.yaml` | lo que ha usado, lo que ha rechazado, lo seguro que está y sus avisos |
| `georef.yaml` | con un receptor GNSS, dónde está el edificio en la Tierra ([GNSS](../tutorials/gnss.md)) |

El mapa en sí no cambia, así que puedes repetirlo las veces que quieras.

Con `output.fuse_on_save: true` en el perfil, el propio nodo ejecuta el primer comando, con sus valores por defecto,
cada vez que guarda el mapa, y la vista en vivo enseña el resultado (ADR-0087). Vuelve a ejecutarlo a mano para usar
sus opciones (anclas, `--same-level`): reescribe `fused/`.

## Las opciones

| Opción | Por defecto | Cuándo usarla |
| --- | --- | --- |
| `--anchors <file>` | ninguno | Una planta está mal situada, o nada midió el camino hasta ella: [anclas](#anchors) |
| `--floor-height-prior <m>` | la del perfil | Los metros de una planta a la siguiente, si los sabes. Por defecto, el `multifloor.floor_height_prior` que escribiste en el perfil con el que se hizo el mapa, o ninguna si no lo escribiste. `none`: sin ella. Una altura medida que se aleja de ella más de un 10 % se queda como se midió, con un aviso |
| `--same-level 2,3` | ninguno | Dos plantas son en realidad una: [más abajo](#floors-that-are-really-one-level) |
| `--stacking off` | `on` | Las plantas son tan distintas que casar sus paredes lo confunde |

## ¿Está bien?

Abre `fusion_report.yaml` y mira tres cosas:

```yaml
constraints:
  - kind: elevator_height        # qué unió dos plantas...
    source: barometer            # ...y qué lo midió
    label: elevator 0->1
    accepted: true               # false: contradecía al resto y se dejó fuera
    residual: 0.56               # hasta 3 más o menos es normal
floors:
  - floor: 1
    sigma: [0.009, 0.091, 0.092, 0.141]   # lo seguro que está: rumbo (rad), x, y, z (m)
warnings: []                     # léelos todos: cada uno dice qué hacer
```

Después mira las paredes desde arriba, como en la imagen. Un edificio que se ve doble es una planta en el sitio
equivocado: ponle anclas.

## Cómo funciona

`fuse` pone todas las plantas en el marco de la planta 0, aquella en la que empezó la ejecución, optimizando una `Pose4 = SE(2)×R` por planta (giro
alrededor de la gravedad + traslación 3D). Las restricciones, de más a menos fiables: las transiciones con seguimiento
continuo, la altura de un viaje en ascensor (medida por el barómetro o la IMU), las coincidencias verificadas entre
plantas, las anclas estructurales y el valor previo de la altura entre plantas. Una restricción equivocada se rechaza
(no convexidad graduada). Cuando un ascensor o un hueco de escalera giró una planta respecto a la dirección de las
paredes y las plantas encajan claramente mejor siguiéndolas, se toma el rumbo de las paredes, con un aviso. La
ejecución ya lo hace mientras mapea la planta, así que `fuse` solo se lo encuentra en lo que se mapeó después o con una
versión anterior. Una planta que ninguna medida enlaza con las demás (un ascensor sin IMU ni barómetro, una planta
abierta tras perder el seguimiento) se sitúa donde la dejó la odometría, la restricción más débil de todas, y el
informe lo dice (`odometry_placement`): pon anclas para situarla mejor. Escribe `<map_dir>/fused/`:
`floor_transforms.yaml`, `global_cloud.pcd` y `fusion_report.yaml` (restricciones aceptadas y rechazadas, residuos, la
sigma de cada planta como giro en rad y x, y, z en m, y avisos como "floor 2 has no usable rotation constraint"). La
altura de un ascensor es un `elevator_height` (`baro_height` antes de la 1.1.0); su `source` dice qué la midió,
`barometer` o `imu`.

También se alinea la estructura de cada pareja de plantas (sus paredes, entre 0.4 y 3 m por encima del suelo), y se
coloca una sobre otra cuando el encaje no es ambiguo (ADR-0027): las plantas idénticas a lo largo de un pasillo largo
también encajan desplazadas un módulo, y las transiciones deciden entre esas poses cuando las descartan todas menos una
(ADR-0088). El informe enumera los apilados que ha usado (`stacking 0<->1`, con la puntuación de la pose que las
transiciones descartaron) y dice por qué no ha usado alguno (`ambiguous`, `do not overlap enough`). `--stacking off` lo
deja fuera.

Una planta a la que se llega tras un giro que nada midió (una cámara sin IMU, a ciegas en el giro en U de una rampa)
tiene un rumbo desconocido: la ejecución la marca con `placed: false` y anota dónde iba a ciegas el cuerpo
(`blind_point`). La odometría es buena a los dos lados del tramo a ciegas, así que la planta es esa misma girada algún
ángulo alrededor de ese punto. El apilado prueba entonces todos los rumbos a su alrededor, y usa la pose solo cuando la
estructura encaja ahí sin ambigüedad (ADR-0170): en un edificio que encaja igual de bien girado media vuelta, decide el
punto. Cuando nada sitúa una planta así (sin anclas, sin estructura, o con una estructura que encaja igual de bien
deslizada a lo largo de sí misma), `floor_transforms.yaml` dice `placed: false` para ella, `global_cloud.pcd` la deja
fuera y el informe avisa con "floor k is not placed": pon anclas.

Una planta cuya altura no midió nada (abierta una planta más arriba por suposición tras una pérdida sin sensor de
altura, o alcanzada desde una planta así) queda marcada con `height_known: false` en el mapa. La fusión la sitúa con el
valor previo de la altura o donde la dejó la odometría, y mientras ninguna transición, barómetro o conjunto de anclas
con `use_z: true` mida su altura, `floor_transforms.yaml` dice `height_known: false` para ella y el informe avisa de
que su altura no se conoce: pon anclas que comparen alturas (ADR-0174).

## Anclas

Puntos de la estructura que son iguales desde varias plantas (el marco de la puerta del ascensor, las esquinas de su
hueco), medidos en el marco de cada planta (márcalos en la nube de cada una). La entrada *i* de todas las plantas es el
mismo punto físico.

```yaml
anchors:
  - name: elevator_shaft
    # una estructura que se repite en todas las plantas está a una altura distinta en cada una
    use_z: false
    # ruido al marcar los puntos, m
    sigma: 0.05
    points:
      0: [[-0.50, 1.40, 0.0], [1.45, 1.40, 0.0], [1.45, -0.95, 0.0], [-0.40, -0.95, 0.0]]
      1: [[-0.60, -1.40, 0.0], [-2.55, -1.40, 0.0], [-2.55, 0.95, 0.0], [-0.70, 0.95, 0.0]]
```

![El hueco del ascensor en los planos de las plantas 0 y 1, con sus cuatro esquinas numeradas en el mismo orden en los dos](../media/docs_anchors.png)

*Las mismas cuatro esquinas en dos plantas, cada una en el marco de su planta. Lo que importa es el orden: la 1 es la
misma esquina en las dos.*

Para obtenerlas:

1. Abre `floor_000/floor_cloud.pcd` en CloudCompare y mírala desde arriba (*Top view*). Busca algo que atraviese todas
   las plantas: el hueco del ascensor, un hueco de escalera, las esquinas del edificio.
2. Marca sus puntos (*Point picking*) y copia x e y. No copies la altura: `use_z: false` la deja fuera.
3. Haz lo mismo, en el mismo orden, con `floor_001/floor_cloud.pcd`.
4. Ejecuta `strataslam fuse <map_dir> --anchors anchors.yaml`, y comprueba que el informe dice `kind: anchor` con
   `accepted: true`.

Los elementos anchos (esquinas del hueco separadas 2-3 m) sujetan la rotación mucho mejor que el marco de una puerta
solo.

## Plantas que en realidad son un solo nivel

La odometría de un LiDAR deriva en z: en un pasillo largo puede medir una subida de un metro o dos que no existió, y un
nivel aparece entonces como dos plantas. `fuse` no puede distinguir esto por sí solo de una rampa suave (dos plantas
idénticas apiladas se ven igual que una planta vista dos veces), así que **informa** de las parejas que podrían ser un
solo nivel y te deja la decisión a ti. En `fusion_report.yaml` (`same_level_candidates`) y en los avisos:

```
floors 2 and 3 could be the same level: compatible structure (score 0.51), heights 1.65 m apart; confirm with `same_level` if they are
```

Una candidata necesita una estructura compatible (la estructura de las dos plantas se solapa) y una diferencia de altura
menor de 2 m (las plantas separadas una altura entera nunca aparecen). Para confirmar una:

```bash
# varias parejas: --same-level "2,3;0,4"
strataslam fuse <map_dir> --same-level 2,3
```

Los marcos de las dos plantas se obligan a tener la misma altura y se suelta la altura de la transición entre ellas (se
conservan su x, su y y su giro), así que la segunda planta queda a la altura de la primera.

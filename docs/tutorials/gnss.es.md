---
english: 18ffa4198979
---

# Situar el mapa en la Tierra (GNSS)

Un mapa empieza en el lugar donde empezó el robot. Con un receptor GNSS en el robot, StrataSLAM dice además en qué punto
de la Tierra está ese lugar y hacia dónde mira, de modo que el mapa se puede poner sobre una foto aérea o un plano
oficial. En exteriores, el receptor también evita la deriva del mapa, y el mapa te dice después dónde se puede confiar en
el receptor.

![Las paredes de un edificio, los coches aparcados al lado y el camino del robot, de un mapa de StrataSLAM, sobre una foto aérea del lugar](../media/gnss_aerial.jpg)

*El mapa de un robot terrestre sobre una foto aérea. El GPS de este robot no tiene RTK, así que su posición se ajustó
1.8 m para que coincidiera con la foto. Foto aérea: PNOA, CC BY 4.0 [scne.es](https://www.scne.es).*

Todavía no hay una grabación pública con GPS, así que sigue esta página con tu robot. Las figuras enseñan lo que deberías
obtener: son de un Robotnik Summit XL que sale de un edificio y da una vuelta a su alrededor.

## 1. El receptor

Necesitas:

- un driver que publique `sensor_msgs/NavSatFix`, con su covarianza si puede;
- una transformación estática de `base_link` a la antena, cuyo marco es el `header.frame_id` de las posiciones GNSS;
- parte del recorrido **al aire libre**, y no solo alrededor de un punto: el rumbo sale de la distancia recorrida. Basta
  con una vuelta de unas decenas de metros a cielo abierto.

```bash
# frame_id, latitude, longitude, position_covariance
ros2 topic echo /gps/fix --once
# la antena en el robot
ros2 run tf2_ros tf2_echo base_link <its frame_id>
```

## 2. El perfil

Añade esto al perfil de tu robot:

```yaml
sensors:
  gnss: {enabled: true, topic: /gps/fix}
```

## 3. Compruébalo y haz el mapa

```bash
strataslam doctor profile.yaml                 # la fila gnss_rate: 1 Hz o más
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

`viewer:=true` necesita Rerun, que se instala una sola vez ([cómo](../user/viewers.md#the-live-view-rerun)). Si no lo tienes,
quita `viewer:=true`.

A partir de aquí, las posiciones GNSS también corrigen la deriva del mapa en exteriores: cuando una planta tiene diez,
separadas 5 s y repartidas en al menos 20 m (más con un receptor poco preciso), el nodo dice
`gnss: floor 0 is held to the receiver's fixes from now on`, es decir, que desde ese momento la planta se sujeta a esas
posiciones. Cuánto pesan lo decide la incertidumbre que publica tu receptor, así que comprueba que sea razonable: un
receptor que declara 1 cm y se equivoca en metros deformaría el mapa. Si no publica ninguna, a cada posición se le supone
una precisión de 5 m. Para dejar el mapa como lo hicieron los demás sensores, añade `correct_map: false`.

![El mapa de una autopista hecho con un coche, comparado con la carretera que recorrió, tres veces: sin GPS el mapa se va decenas de metros; con un receptor de 1.5 m de precisión, y con uno de 0.5 m, sigue la carretera](../media/docs_gnss_motorway.png)

*16.6 km de una autopista simulada, solo con un LiDAR, que tiene poco alrededor para mantener el rumbo, y con dos
receptores. Donde el LiDAR pierde la cuenta de los metros, el lugar del robot en `map` salta unos metros cuando las
posiciones GNSS lo corrigen; en `odom` no.*

Empieza dentro o fuera, como prefieras. Para mapear una grabación añade `bag:=`, y graba el topic del GNSS con los demás.

## 4. Lo que obtienes

`georef.yaml`, en la carpeta del mapa:

```yaml
georeferenced: true
origin:
  latitude_deg: 40.284153668632221
  longitude_deg: -3.8214713481702751
  altitude_m: 730.70713549666107
heading_deg: 1.3261720584415488
sigma: {heading_deg: 0.41, east_m: 0.44, north_m: 0.30, up_m: 0.61}
utm: {zone: 30, hemisphere: north, epsg: 32630, easting: 430170.57, northing: 4459619.95, heading_deg: 0.80}
fixes: {received: 478, on_trajectory: 473, used: 207}
residuals: {horizontal_median_m: 0.28, horizontal_rms_m: 0.60, horizontal_max_m: 1.86}
```

*(abreviado)* Ahí está el origen del mapa, y su eje x apunta a 1.3° del este. De 478 posiciones GNSS ha usado 207:

![Un plano de las paredes del edificio con el camino del robot: las posiciones GNSS junto al edificio se van varios metros y están marcadas como no usadas; las de campo abierto siguen el camino y se usan](../media/docs_gnss_fixes.png)

*La misma ejecución, en su planta baja. Junto al edificio, las posiciones GNSS están hasta a 15 m del camino real del
robot, así que se descartan; a cielo abierto lo siguen.*

Si dice `georeferenced: false`, el motivo está al lado: normalmente, muy pocas posiciones a cielo abierto.

## 5. Úsalo

Al guardar el mapa, cada posición GNSS se coloca en la trayectoria según su marca de tiempo (el lugar de la antena en el
robot sale de TF), y el origen y el rumbo del marco del mapa se ajustan a ellas (ADR-0191): `georef.yaml`, en la carpeta
del mapa, da la latitud, la longitud y la altura del origen, el rumbo del eje x del mapa (en sentido antihorario desde el
este), su covarianza, la zona UTM y los residuos; el `gps.csv` de cada planta lista sus posiciones GNSS, cuáles se usaron
y a qué distancia quedó cada una del ajuste. Un punto (x, y, z) del mapa está al este, norte y arriba
(x cos h - y sin h, x sin h + y cos h, z) del origen ([formato del mapa](../data_format.md)):

```python
from strataslam_tools import mapio
geo = mapio.read_georef("~/strataslam_maps/20261222_101500")
enu = mapio.map_to_enu(geo, points)   # N x 3 puntos del mapa -> este, norte, arriba (m) desde geo["origin"]
```


El mismo lugar en QGIS o Google Earth: `utm` tiene el origen en metros con su código EPSG, y el rumbo con el que hay que
girar el mapa.

## ¿Dónde puede fiarse el robot?

Un robot que entra y sale de edificios tiene que saber dónde dejar de usar el receptor y usar el LiDAR. El mapa lo dice, a
lo largo del recorrido y en las celdas de alrededor:

```bash
strataslam traversability ~/strataslam_maps/20261222_101500
```

![Dos planos de la vuelta del robot, dentro y fuera del edificio. A la izquierda, las celdas alrededor del recorrido, en rojo dentro y junto a las paredes, en azul a cielo abierto; a la derecha, el propio recorrido, en rojo donde el receptor se equivoca en 20 m o más](../media/docs_gnss_quality.png)

*La misma ejecución. Dentro del edificio, a la izquierda del plano, el receptor sigue dando posiciones, con 20 m de error
o más; se puede volver a confiar en él unas decenas de metros después de salir del edificio.*

- **Fiabilidad** (`gnss_trust`), a la izquierda: la probabilidad de que ahí el receptor se equivoque en menos de 2 m.
  `--gnss-within 5` pregunta por otro error.
- **Error esperado** (`gnss_error`), a la derecha: cuánto se equivoca ahí, en metros.

Las dos son capas de [la transitabilidad del mapa](../user/traversability.md), y `gnss_route.csv` las tiene a lo largo
del recorrido. Salen de lo que el receptor dijo de sí mismo y de lo lejos que quedaron sus posiciones del mapa, porque
junto a un edificio los receptores suelen declarar menos error del que tienen. Una ejecución es una muestra de los
satélites de un día; varias sobre el mismo mapa la mejoran. Un [NavMap](navmap.md) hecho a partir del mapa tiene las dos
en sus triángulos, así que un planificador puede preferir el suelo donde funciona el receptor.

## ¿Qué precisión tiene?

Las posiciones GNSS tomadas en interiores, bajo puentes o entre edificios altos suelen equivocarse en metros: las que
quedan a más de 2 m del ajuste de las demás (más con un receptor peor, hasta 40 m) no se usan, y `residuals` dice lo bien que coincide el resto. Con menos de 10
posiciones que coincidan, o si el robot no se aleja más de unos metros de donde empezó (el rumbo no queda fijado),
`georeferenced: false` dice por qué. Solo participan las plantas colocadas en el marco del mapa; `strataslam fuse`
escribe `fused/georef.yaml` con las plantas tal como las ha unido.

El mapa queda tan bien situado como lo esté tu receptor: sin correcciones puede desviarse unos metros durante toda una
ejecución, y eso no lo delatan sus posiciones, que coinciden entre sí, ni tampoco `sigma` ni `residuals`. Con RTK son
centímetros. Las fotos aéreas y los mapas oficiales pueden usar otro datum: en Europa, ETRS89, que hoy está a cerca de un
metro del WGS84 del receptor.

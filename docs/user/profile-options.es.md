---
english: ffb8f27a4b9f
---

# Todas las opciones del perfil

El perfil entero, sección a sección: qué hace cada opción, qué acepta y cuánto vale si no la pones. Para escribir el
primero, empieza por [Escribir un perfil](profiles.md) y ven aquí a consultar lo que necesites.

## Cómo leer esta página

- **Obligatorio** dice si el perfil se rechaza sin esa opción. Casi nada lo es: lo que no pones toma su valor por
  defecto.
- **Por defecto** es el valor de una opción que no está en el fichero.
- `auto` deja que StrataSLAM elija a partir del resto del perfil. Cada opción dice qué elige.
- Las longitudes van en metros, los tiempos en segundos y los ángulos en grados, salvo que se diga otra cosa.
- Los nombres son exactos. Una opción mal escrita es un error, con una sugerencia:
  `sensors.camra: unknown key; did you mean "camera"?`. También lo es una opción escrita dos veces.
- Todo se comprueba antes de arrancar nada, y los errores salen todos a la vez, como
  `config error: <option>: <what is wrong>`.

### Qué es obligatorio

Dos cosas: la sección `strataslam:` y un sensor que vea, una cámara o un LiDAR. Este es un perfil completo, para un LiDAR
en `/points`:

```yaml
strataslam: {version: 1}
sensors:
  lidar: {topic: /points}
```

Vale para un LiDAR llevado a mano, porque esa es la plataforma por defecto. Si es un robot con ruedas o patas, dilo
también: `robot: {platform: ground}`.

### Activar un sensor

Un sensor está activado cuando su sección está en el fichero, y desactivado cuando no está. `enabled: false` lo
desactiva y guarda sus ajustes para otro día. Algunas opciones solo son obligatorias mientras su sensor está activado.

## `strataslam`

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `version` | no | `1` | `1` | La versión del formato del perfil. La sección `strataslam:` sí tiene que estar |

## `robot`

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `platform` | no | `handheld`, `ground`, `aerial` | `handheld` | Qué lleva los sensores. **Ponlo en `ground` para un robot con ruedas o patas**: por defecto es una persona andando. Cambia qué movimientos se dan por buenos y qué elige `auto` en otras opciones |
| `base_frame` | no | un marco de TF | `base_link` | El marco del propio robot. Cada sensor necesita una TF desde él |
| `odom_frame` | no | un marco de TF | `odom` | El marco de la odometría, que nunca salta |
| `map_frame` | no | un marco de TF | `map` | El marco del edificio |

Una plataforma aérea sin IMU funciona, pero da un aviso serio: su orientación no es fiable. Cómo se unen los marcos está
en [Mapear](mapping.md#tf).

## `sensors.camera`

Una cámara RGB-D: una imagen en color y su profundidad, alineada con ella y del mismo tamaño.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Usa la cámara |
| `rgb_topic` | **sí**, si está activada | un topic | `""` | La imagen en color (`sensor_msgs/Image`), rectificada |
| `depth_topic` | **sí**, si está activada | un topic | `""` | La profundidad alineada con la imagen en color (`sensor_msgs/Image`): `16UC1` en milímetros o `32FC1` en metros |
| `info_topic` | **sí**, si está activada | un topic | `""` | El `sensor_msgs/CameraInfo` de la cámara de color |
| `depth_min` | no | m, más de 0 y menos que `depth_max` | `0.3` | Las profundidades menores no se usan |
| `depth_max` | no | m, más que `depth_min` | `6.0` | Las profundidades mayores no se usan. Ponlo hasta donde tu cámara siga siendo precisa |
| `features` | no | `orb`, `xfeat` | `orb` | El tipo de puntos característicos. Deja `orb`: `xfeat` no viene compilado en esta versión, y el nodo usa `orb` en su lugar con un aviso |
| `max_features` | no | un número entero, 1 o más | `1000` | Puntos característicos por imagen. Más puntos ayudan donde hay poca textura, y tardan más |
| `extra_cameras` | no | una lista de cámaras | `[]` | Más cámaras RGB-D, que trabajan junto con esta |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj de la cámara: mira [relojes](#clocks-time_offset) |

Un `camera_info` con distorsión da un aviso. Una imagen en color y una de profundidad de distinto tamaño se descartan, y
el registro dice por qué.

**Varias cámaras** (`extra_cameras`). Cada una se indica con sus tres topics:

```yaml
sensors:
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
```

- Todas siguen juntas el movimiento del robot: basta con que una vea algo. También reconocen sitios (lo que la cámara
  delantera vio a la ida, la trasera lo ve a la vuelta) y dan color al mapa.
- Cada una se sitúa con la TF del `frame_id` de sus imágenes de profundidad: esa calibración tiene que ser buena.
  Comparten el rango de profundidad, `max_features` y `time_offset` de la cámara principal, y todas necesitan el mismo
  reloj. No hace falta que tomen sus imágenes en el mismo instante.
- Todas cuentan igual, así que una que mide mal arrastra a las demás: una cámara cuya profundidad medía un 5 % de más
  hizo que la pareja fuera peor que la buena sola. A una que mide mucho menos que las otras (junto a una pared de
  cristal, un 20 % o más) se la detecta y se la deja casi de lado mientras dure. Prueba antes cada una por separado, y
  calibra o deja fuera la que dé un recorrido más largo o más corto que las demás.
- Si la cámara principal se queda en silencio, las otras siguen, y el registro lo dice. Tiene que haber hablado una vez
  para que la ejecución empiece.
- Cada cámara cuesta el tiempo de encontrar sus puntos característicos y de buscar en ellos los puntos de referencia del
  mapa, las dos cosas en un hilo propio (una detrás de otra con `runtime.threads: 1`; el mapa es el mismo).
- Solo con `features: orb`. Dos cámaras con el mismo topic de profundidad son un error.

## `sensors.lidar`

Un LiDAR 3D, o el escáner láser 2D de un robot terrestre.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Usa el LiDAR |
| `topic` | no | un topic | `/points` | `sensor_msgs/PointCloud2` con `type: 3d`, `sensor_msgs/LaserScan` con `type: 2d` |
| `type` | no | `3d`, `2d` | `3d` | `2d` es un escáner plano montado en horizontal. Necesita `robot.platform: ground` |
| `min_range` | no | m, 0 o más y menos que `max_range` | `0.5` | Los puntos más cercanos no se usan. Que llegue más allá del cuerpo del propio robot |
| `max_range` | no | m, más que `min_range` | `50.0` | Los puntos más lejanos no se usan |
| `deskew` | no | `auto`, `true`, `false` | `auto` | Corrige el movimiento del robot durante cada vuelta del láser. `auto` y `true` lo hacen cuando los puntos llevan su tiempo; `false` no lo hace nunca |
| `max_tilt_deg` | no | `auto`, o grados, más de 0 y 90 como mucho | `auto` | Cuánto se pueden apartar el alabeo y el cabeceo del LiDAR de la gravedad de la IMU. `auto`: 1 grado, y 4 en una plataforma aérea |
| `keyframe_voxel` | no | `auto`, o m de 0.02 a 1 | `auto` | La celda con la que se guarda la nube de cada fotograma clave: lo denso que es el mapa. `auto`: 0.3 m, y 0.05 m con un escáner 2D |
| `drop_moving` | no | `true`, `false` | `false` | Deja fuera de la odometría lo que va a la par del robot: el tráfico alrededor de un coche, un grupo que camina a su lado. Solo LiDAR 3D |
| `extra_topics` | no | una lista de topics | `[]` | Más LiDAR 3D, unidos a este |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj del LiDAR: mira [relojes](#clocks-time_offset) |

**Un escáner 2D** mide el movimiento en su plano (x, y y rumbo) y nada más. Solo, mapea un corte del edificio a su
propia altura; con una cámara el mapa es 3D, a partir de la profundidad de la cámara. Ve un solo nivel, así que le va
bien `multifloor.mode: planar`. Con `mode: floors` solo un barómetro puede decirle que ha cambiado de planta
o, en un ascensor, una IMU con `floor_changes: true`.

**Un mapa más denso.** Un `keyframe_voxel` menor guarda más detalle: 0.1 m ocupa más o menos el doble de memoria que
0.3 m. El seguimiento no lo necesita. Las nubes de las plantas se guardan con `output.voxel_size`, así que ponerlo menor
que ese valor no les añade nada.

**Gente y tráfico** (`drop_moving`). Un grupo que camina con el robot, o los coches de alrededor en una autovía, están
quietos tal como los ve el LiDAR, y frenan su odometría donde hay poco más alrededor. Actívalo para mapear con mucha
gente al lado, o entre el tráfico. Alarga el tiempo de cada barrido (con un LiDAR de 64 líneas en interiores, el tiempo
de la odometría se duplica, o más), así que por defecto está desactivado. Lo que se mueve de otra forma, como la gente
que cruza, no lo necesita. Las nubes de los fotogramas clave, y por tanto el mapa, conservan todos los puntos.

**Corregir el movimiento** (`deskew`). El tiempo de cada punto se lee tal como lo escribe su driver (segundos,
microsegundos o nanosegundos), y el nodo dice en el primer barrido qué ha encontrado. Si los tiempos no tienen sentido,
no corrige.

**Varios LiDAR** (`extra_topics`):

- Cada uno se sitúa con la TF del `frame_id` de sus nubes, y sus puntos se unen a los barridos del LiDAR principal,
  `topic`.
- Comparten los rangos del principal, medidos cada uno desde su propio origen, y su `time_offset`.
- Si el LiDAR principal se queda en silencio, los otros siguen, y el registro lo dice. Tiene que haber hablado una vez
  para que la ejecución empiece.
- Solo con `type: 3d`. Un topic repetido en la lista, o el del principal, es un error.

## `sensors.imu`

Da la vertical, y mide los viajes en ascensor que una cámara o un LiDAR no pueden ver.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Usa la IMU |
| `topic` | no | un topic | `/imu` | `sensor_msgs/Imu`, con el acelerómetro y el giroscopio |
| `backup_topic` | no | un topic, o vacío | `""` | Una segunda IMU, para cuando falle la principal |
| `floor_changes` | no | `true`, `false` | `true` | Mide con ella los viajes en ascensor. `false` usa la IMU solo para la vertical |
| `accel_bias` | no | `auto`, `false`, o `[x, y, z]` en m/s², 2 como mucho cada uno | `auto` | El sesgo del acelerómetro, que se resta de cada muestra |
| `gravity_priors` | no | `auto`, `true`, `false` | `auto` | Sujeta el alabeo y el cabeceo del mapa a la gravedad de la IMU. `auto`: sí, salvo en una plataforma aérea |
| `gyro_deskew` | no | `auto`, `true`, `false` | `auto` | Corrige con el giroscopio los giros durante una vuelta del LiDAR. `auto`: solo en una plataforma aérea |
| `noise` | no | una sección | | El ruido de la IMU, [más abajo](#sensorsimunoise) |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj de la IMU: mira [relojes](#clocks-time_offset) |

**Su montaje.** La IMU puede ir montada en cualquier posición. Si su TF o los signos de su driver están mal, los
correctos se aprenden del movimiento, y el registro lo dice. Tiene que ir fija al robot: el montaje de cada sensor se lee
una sola vez, al empezar, y el nodo avisa si alguno se mueve después.

**Ascensores.** En un robot terrestre un viaje solo se mide mientras las ruedas están quietas, así que la vibración al
circular no hace daño.

**El sesgo del acelerómetro** (`accel_bias`). Un acelerómetro barato puede desviarse algunas décimas de m/s². La
vertical queda entonces inclinada un grado o dos, y cada metro recorrido parece subir unos centímetros: rampas falsas,
y plantas que no existen.

- `auto`: con un LiDAR o una cámara de profundidad, el nodo mide el sesgo comparándolo con el suelo que ve, lo que lleva
  más o menos un minuto con el robot girando. Desde entonces lo aplica, nivela con él lo que ya estaba mapeado, y escribe
  en el registro la lista que hay que poner aquí para la próxima ejecución.
- `[x, y, z]`: el sesgo que conoces, en los ejes de la propia IMU. Se usa desde el principio.
- `false`: el nodo lo mide y lo dice, pero no lo aplica.

Por encima de 3 grados de inclinación no es un sesgo. Si el giroscopio está igual de inclinado, visto en los giros, la
TF de la IMU está mal. Con `auto` el nodo la corrige en la primera esquina, nivela con ella lo que ya estaba
mapeado, y escribe en el registro los ángulos que hay que poner en la TF. Si el giroscopio no lo está, el nodo lo dice y no aplica nada.

**En un dron** `auto` deja `gravity_priors` desactivado y permite que el LiDAR se incline hasta 4 grados, porque en el
aire el sesgo del acelerómetro casi nunca se puede medir. Si la IMU de tu dron está calibrada, `gravity_priors: true` y
`max_tilt_deg: 1` son más precisos.

**`gyro_deskew`** le va bien a un sensor cuyos giros cambian dentro de una misma vuelta del láser, como en un dron. Cada
barrido espera entonces a que la IMU lo cubra: la pose llega un barrido más tarde.

**Una segunda IMU** (`backup_topic`):

- Toma el relevo mientras la IMU principal está en silencio, repite la misma muestra o está saturada, y lo cede cuando
  la principal lleva un segundo bien. El registro dice las dos cosas.
- Se sitúa con la TF del `frame_id` de sus mensajes, y comparte el `time_offset` y el `noise` de la principal.
- La principal tiene que haber hablado una vez para que la ejecución empiece.
- Por debajo de 50 Hz puede perderse un viaje en ascensor o medirlo mal, y el nodo avisa. Un barómetro cubre ese hueco.

### `sensors.imu.noise`

Cuánto ruido tiene la IMU. **Hoy no cambia nada**: el ruido que cuenta, con la vibración del robot, se mide mientras se
hace el mapa. Puedes no poner la sección. [`strataslam imu-noise`](imu-noise.md) mide el de la tuya. Todos tienen que ser
mayores que 0.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `accel_noise_density` | no | m/s²/√Hz | `0.002` | El ruido blanco del acelerómetro |
| `gyro_noise_density` | no | rad/s/√Hz | `0.00017` | El ruido blanco del giroscopio |
| `accel_random_walk` | no | m/s³/√Hz | `0.003` | Lo rápido que varía el sesgo del acelerómetro |
| `gyro_random_walk` | no | rad/s²/√Hz | `0.00002` | Lo rápido que varía el sesgo del giroscopio |

## `sensors.barometer`

Mide la altura de los viajes en ascensor y de las plantas.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Usa el barómetro |
| `topic` | no | un topic | `/pressure` | `sensor_msgs/FluidPressure` |
| `reference_topic` | no | un topic, o vacío | `""` | Un segundo barómetro que se queda quieto en el edificio: anula los cambios del tiempo atmosférico |
| `temperature_k` | no | K, más de 0 | `288.15` | La temperatura del aire, para pasar de presión a altura. Un error de 10 K es un 3.5 % de la altura |
| `settle_time_s` | no | s, más de 0 | `2.0` | El filtro: cuánto tarda la altura en estabilizarse tras un cambio. Más es más suave y más lento |
| `max_vertical_speed` | no | m/s, 0 o más | `5.0` | Una altura que cambia más deprisa no se da por buena. `0` desactiva esta comprobación |
| `jump_margin_m` | no | m, más de 0 | `0.6` | El ruido que se admite además de esa velocidad. Súbelo con un sensor ruidoso |
| `step_confirm_s` | no | s, más de 0 | `0.5` | Un salto que dura esto es un cambio de la presión del aire (una puerta, la ventilación), no de la altura |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj del barómetro: mira [relojes](#clocks-time_offset) |

Dentro de un edificio la ventilación y el aire caliente también cambian la presión de una planta a otra, y un viaje
puede medir algunas décimas de metro de más o de menos. Un segundo barómetro no anula eso. Si sabes la altura real
entre plantas, ponla en [`multifloor.floor_height_prior`](#multifloor) y dásela a `strataslam fuse` con `--floor-height-prior`.

## `sensors.external_odometry`

La odometría que el robot ya tiene, normalmente la de sus ruedas. No es la odometría del mapa: ayuda a la cámara o al
LiDAR prediciendo dónde está el robot, lo lleva donde ellos no ven nada a lo que agarrarse y descarta movimientos
imposibles.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Lee esta odometría |
| `topic` | **esta o `frame`** | un topic | `""` | `nav_msgs/Odometry` |
| `frame` | **esta o `topic`** | un marco de TF | `""` | Lee en su lugar la TF de este marco a `robot.base_frame`, normalmente `odom` |
| `prior` | no | `auto`, `true`, `false` | `auto` | Quién la usa. `auto`: solo el seguimiento de la cámara. `true`: también el del LiDAR. `false`: nadie |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj de esta odometría: mira [relojes](#clocks-time_offset) |

- Pon `topic` o `frame`: los dos, o ninguno, es un error.
- La TF de `frame` puede mover un marco por encima de la base, como `odom -> base_footprint`, si TF une ese marco con
  `base_frame`.
- **Con un LiDAR escribe `prior: true`**, o no se usa, y la comprobación del perfil avisa. Ayuda en los ascensores, en
  los pasillos largos y en los giros rápidos.
- **En un robot que camina** escribe también `prior: true`. En las escaleras la altura del mapa es entonces la de esta
  odometría: las patas la miden mejor que los barridos. En el resto del recorrido sigue siendo la del LiDAR.

## `sensors.gnss`

Un receptor GPS. En exteriores corrige la deriva del mapa, en la medida en que el receptor dice que sus posiciones son
buenas, y dice en qué lugar de la Tierra está el mapa cuando se guarda ([cómo se usa](../tutorials/gnss.md)).

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` con la sección | Usa el receptor |
| `correct_map` | no | `true`, `false` | `true` | Corrige la deriva del mapa con las posiciones del receptor. `false`: solo dicen en qué lugar de la Tierra está el mapa |
| `topic` | no | un topic | `/gps/fix` | `sensor_msgs/NavSatFix`. Su `header.frame_id` es el marco de la antena, situado con su TF |
| `time_offset` | no | s, de -1 a 1 | `0.0` | Corrige el reloj del receptor: mira [relojes](#clocks-time_offset) |

### Relojes: `time_offset`

Lo tienen todos los sensores. Se suma al tiempo de los mensajes del sensor, para ponerlo en el mismo reloj que los
demás: un LiDAR con sellos de tiempo 50 ms tarde lleva `time_offset: -0.05`. Más de un segundo es un error, porque eso
ya es un reloj equivocado y no un desfase.

## `fusion`

Qué hace cada sensor, y los colores.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `odometry_from` | no | `auto`, `camera`, `lidar` | `auto` | Qué sensor sigue el movimiento. `auto`: el LiDAR si lo hay, y si no la cámara |
| `loop_closure_from` | no | `auto`, `camera`, `lidar`, `both` | `auto` | Qué sensor reconoce los sitios ya vistos. `auto`: con un sensor, ese; con los dos, la cámara, y el LiDAR lo comprueba |
| `vocabulary` | no | `default`, una ruta, o vacío | `""` | Lo que la cámara necesita para reconocer sitios. **Sin él la cámara no cierra bucles** |
| `colorize_cloud` | no | `true`, `false` | `true` | Da al mapa los colores de la cámara. Sin cámara no hace nada |
| `colorize_views` | no | un número entero, de 0 a 32 | `8` | Al guardar el mapa, cuántas imágenes de alrededor se prueban para un punto del LiDAR que su propia imagen no vio. `0`: ninguna |
| `colorize_image_scale` | no | `1`, `0.5`, `0.333`, `0.25` | `1.0` | El tamaño al que se guardan en memoria esas imágenes. `0.5` ocupa la cuarta parte |
| `colorize_memory_mb` | no | MB, 1 o más | `1024` | La memoria máxima para ellas. Si se pasa, primero se van las imágenes repetidas y luego las más antiguas |

- Un sensor que se nombre aquí tiene que estar activado: `odometry_from: camera` sin cámara es un error. También lo es
  `external`: la odometría del propio robot solo ayuda (`sensors.external_odometry`).
- **`loop_closure_from: both`** le va bien a un robot con una cámara y un LiDAR de 360 grados. La cámara solo reconoce
  un sitio cuando mira hacia el mismo lado; el LiDAR también lo reconoce cuando el robot vuelve mirando al revés.
- **`vocabulary: default`** es el que viene con StrataSLAM, hecho con imágenes de oficinas. Para otro tipo de sitio
  puedes [entrenar el tuyo](vocabulary.md) y poner su ruta, relativa a la carpeta del perfil o absoluta. `vocabulary:=`
  en el arranque lo sustituye.
- Los colores nunca cambian la forma del mapa. Los puntos que no vio ninguna imagen se quedan en gris.

## `multifloor`

Cómo se distinguen las plantas del edificio.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `mode` | no | `floors`, `single`, `planar` | `floors` | Un mapa por planta, o un mapa para todo: mira más abajo |
| `floor_height_prior` | no | m, más de 0, o `null` | `3.0` | La altura de una planta a la siguiente. **Escribe `null` si no la sabes**: si no la pones, son 3 m |
| `min_vertical_change` | no | m, más de 0 | `1.5` | Sin `floor_height_prior`, la subida que ya es otra planta. Una zona del edificio 1 m o más por encima o por debajo también lo es, cuando el robot lleva 20 s y 10 m por ella |
| `split_on_tracking_loss` | no | `true`, `false` | `true` | Cuando se pierde el seguimiento, vuelve a empezar en una sesión nueva, que se une al mapa cuando reconoce el sitio. `false`: espera a recuperarse donde se perdió |
| `tracking_loss_timeout` | no | s, más de 0 | `2.0` | Cuánto tiempo tiene que estar perdido para eso |
| `enabled` | no | `true`, `false` | `true` | La forma antigua de escribir `mode`: `false` es `mode: single`. Usa `mode` |

**Los tres modos:**

- `floors`: un mapa para cada planta, que [`strataslam fuse`](fusion.md) apila para formar el edificio. Para cualquier
  edificio con más de una planta.
- `single`: un solo mapa 3D que conserva las alturas y nunca busca otra planta. Para un nivel con pendientes, o en
  exteriores.
- `planar`: un solo mapa en una planta llana, cuya altura no cambia nunca, así que su deriva no llega al mapa. Para un
  almacén o una oficina en un solo nivel. Solo con `robot.platform: ground`. Una rampa de verdad saldría plana: ahí usa
  `single`.

**La altura entre plantas** (`floor_height_prior`) se usa mientras se mapea: para situar las plantas cuya altura no
midió nada, para corregir la subida de un LiDAR en un hueco de escalera y para saber si el robot ha vuelto a una planta
que conoce. Una altura medida que se aleja de ella menos de un 10 % se sustituye por ella: con 3 m, unas plantas medidas a
3.2 m quedan a unos 3 m. Una que se aleja más se queda como se midió. Pon la real, o `null`. `strataslam fuse` y
`fuse_on_save` no la leen: para ajustar a ella el edificio unido, ejecuta
`strataslam fuse <mapa> --floor-height-prior 3.9`.

Con `null`:

- una planta se toma por una ya conocida cuando sus alturas se llevan 0.6 m como mucho (0.4 veces
  `min_vertical_change`), o más si se reconoce el propio sitio;
- el descansillo a media escalera podría pasar por una planta: solo se convierte en una si el robot recorre 10 m por
  él, o si vuelve a bajar desde él.

## `output`

Qué se guarda, dónde, y qué publica el nodo.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `map_dir` | no | una carpeta | `~/strataslam_maps/{date}_{time}` | Dónde se guarda el mapa. `{date}` y `{time}` se convierten en la fecha y la hora. Sin ellos cada ejecución sustituye el mapa anterior |
| `voxel_size` | no | m, de 0.005 a 1 | `0.05` | La celda de las nubes guardadas. Menor tiene más detalle y ocupa más disco |
| `keyframe_translation` | no | m, más de 0 | `0.25` | Se guarda un fotograma clave cada tantos metros |
| `keyframe_rotation_deg` | no | grados, más de 0 y 180 como mucho | `10.0` | Y cada tantos grados de giro. Con valores menores se guardan más fotogramas clave: más memoria y más tiempo |
| `publish_tf` | no | `true`, `false` | `true` | Publica `map -> floor_<k> -> odom`. `false` cuando `map -> odom` es de otro nodo, como AMCL |
| `fuse_on_save` | no | `true`, `false` | `false` | Alinea las plantas en un solo edificio cada vez que se guarda el mapa, como hace `strataslam fuse` |
| `grid` | no | `true`, `false` | `true` | Guarda el mapa de ocupación de cada planta, para Nav2 |
| `traversability` | no | una sección | | El mapa de costes de tu robot, [más abajo](#outputtraversability) |
| `autosave_period_s` | no | s: 0, o de 10 a 86400 | `300` | En una ejecución en vivo, guarda el mapa cada tanto tiempo, por si se corta: solo el mapa, sin mapas de ocupación, mapas de costes ni fusión. `0`: nunca |
| `load_map` | no | la carpeta de un mapa, o vacío | `""` | [Continúa un mapa guardado](saved-maps.md#continuing-a-saved-map). Necesita la odometría del LiDAR |
| `localization_only` | no | `true`, `false` | `false` | Con `load_map`, solo [encuentra el robot en el mapa](saved-maps.md#localizing-on-a-saved-map): el mapa no cambia y no se guarda nada |
| `start_floor` | no | `-1`, o el número de una planta | `-1` | Con `load_map`, la planta en la que empieza la ejecución. `-1`: la averigua |

`localization_only: true` y un `start_floor` son errores sin `load_map`.

### `output.traversability`

Con los límites de tu robot, cada mapa guardado lleva un mapa de costes por planta para Nav2 ([qué
es](traversability.md)). Los límites tienen que ser los de tu robot, así que está desactivado hasta que lo actives.

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `false` | Hace los mapas de costes cuando se guarda el mapa. Aquí la sección sola no lo activa |
| `max_step` | no | m, más de 0 | `0.08` | El escalón más alto que sube el robot |
| `max_slope_deg` | no | grados, entre 0 y 90 | `15` | La pendiente más fuerte que sube |
| `max_roughness` | no | m, más de 0 | `0.05` | El suelo más irregular que cruza |
| `height` | no | m, más de 0 | `0.5` | La altura libre que necesita para pasar por debajo de algo |
| `width` | no | m, más de 0 | `0.6` | Su propia anchura: el suelo por el que pasó está libre, aunque el LiDAR no vea justo debajo del robot |

Necesita `output.grid` para saber qué celdas están libres: con `grid: false` lo están menos.

## `runtime`

| Opción | Obligatorio | Valores | Por defecto | Qué hace |
| --- | --- | --- | --- | --- |
| `seed` | no | un número entero, 0 o más | `42` | La semilla de las partes aleatorias. Los mismos datos y la misma semilla dan el mismo mapa desde un rosbag |
| `threads` | no | un número entero, 0 o más | `0` | Cuántos hilos usa la alineación de los barridos del LiDAR, y cuántos como mucho la búsqueda en varias cámaras. `0`: la mitad de los de la máquina. Desde un rosbag el mapa es el mismo con cualquier número |

## Perfiles antiguos: opciones que se quitaron

Solo para perfiles escritos para una versión antigua. `sensors.camera.preset` y `sensors.imu.noise_preset` rellenaban
los valores de una cámara o una IMU conocida a partir de su nombre. Se quitaron para que un perfil enseñe todos los
valores que usa: StrataSLAM se para con un error que dice qué escribir en su lugar. Los valores de las cámaras que se
han probado están en [Escribir un perfil](profiles.md#cameras-that-have-been-tested).

Un perfil que empieza por `easyslam:`, el nombre antiguo del proyecto, sigue funcionando, con un aviso.

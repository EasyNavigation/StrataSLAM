---
english: 6990e5bda24a
---

# Crear tu perfil

Hay tres maneras: un comando que lo lee de tu robot, un formulario, o un ejemplo que editas.

| Tienes | Usa |
| --- | --- |
| Un rosbag, o el robot encendido | [El comando](#from-a-rosbag-or-the-robot): encuentra los topics por ti |
| Todavía ninguno de los dos | [El formulario](#with-a-form): los topics los escribes tú |
| Un robot como el de [uno de los ejemplos](profiles.md#1-copy-the-closest-template) | Una copia: hay ocho, para robots, equipos llevados a mano y drones, cada uno con todas las opciones y lo que hacen |

Qué hace cada opción, qué admite y su valor por defecto: [todas las opciones del perfil](profile-options.md).

## Desde un rosbag, o desde el robot

```bash
strataslam profile my_bag        # desde una grabación
strataslam profile               # desde el robot en vivo
```

Encuentra los sensores, pregunta lo que ningún topic dice, escribe `my_robot.yaml` y lo comprueba, en unos segundos:

```text
What carries the sensors?
  1. a robot on wheels or legs  [Enter]
  2. a person
  3. a drone
> 1

In the profile:
  LiDAR /front_laser/points: 3D, 10 Hz
  IMU /imu/data: 100 Hz
  odometry /robotnik_base_control/odom: 50 Hz

Left out:
  IMU /zed2/zed_node/imu/data: 9 Hz, it needs 50 at least, and better 100
```

Mira el `min_range` que ha escrito: tiene que dejar fuera el cuerpo del robot.
[Cómo elige, y sus opciones](profile-command.md).

## Con un formulario

Di qué tiene tu robot y copia el perfil que sale. Solo lleva lo que necesitas; las demás opciones se quedan con su valor
por defecto. Nada sale de esta página: el perfil se escribe en tu navegador.

<div id="profile-builder" markdown>

El formulario necesita JavaScript. Sin él, [empieza por una plantilla](profiles.md).

</div>

## Qué hacer con él

1. Guárdalo como `my_robot.yaml`. El comando ya lo ha hecho.
2. Compruébalo, con el robot encendido o con una grabación. `doctor` mira los topics, sus frecuencias y las
   transformaciones, y dice cómo arreglar lo que está mal ([doctor](doctor.md)):

    ```bash
    strataslam doctor my_robot.yaml
    strataslam doctor my_robot.yaml --bag my_bag
    ```

3. [Mapea con él](../tutorials/live.md).

Para ver qué topics tiene tu robot: `ros2 topic list -t`. Su marco es aquel del que cuelgan los demás sensores en
`ros2 run tf2_tools view_frames`, normalmente `base_link`.

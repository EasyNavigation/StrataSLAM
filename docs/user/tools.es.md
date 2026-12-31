---
english: cf5d783d394c
---

# Las herramientas

Todo está en un solo comando, `strataslam`. Esto es para qué sirve cada parte y cuándo la necesitas:

| Comando | Para qué sirve | Cuándo |
| --- | --- | --- |
| [`profile`](profile-command.md) | Escribe tu perfil desde un rosbag o desde el robot en vivo | La primera vez, o con sensores nuevos |
| [`doctor`](doctor.md) | Dice si los sensores, las transformaciones y los relojes están bien, y cómo arreglar lo que no | Antes del primer mapa, y cuando un mapa sale mal |
| [`map`](mapping.md) | Mapea en vivo con un perfil | Es la forma corta del fichero launch |
| [`fuse`](fusion.md) | Une las plantas en un solo edificio | Después de mapear varias plantas |
| [`export`](export.md) | Copia las nubes o hace mapas de ocupación en el formato que quieras | Para llevarte el mapa a otro sitio |
| [`traversability`](traversability.md) | Dice por dónde puede ir tu robot, planta a planta | Para Nav2, o para un NavMap |
| [`eval`](eval.md) | Mide el error respecto a una referencia conocida | Para comparar ajustes |
| [`imu-noise`](imu-noise.md) | Mide el ruido de una IMU | Si quieres saber lo buena que es tu IMU |
| [`vocab`](vocabulary.md) | Entrena el vocabulario con el que una cámara reconoce los lugares | Con una cámara, en sitios que no se parecen a una oficina |

`strataslam <command> --help` lista sus opciones. Hay dos más, que no son nuestras pero funcionan con los mapas de
StrataSLAM: [Nav2](../tutorials/navigate.md) y [NavMap](../tutorials/navmap.md).

Un día normal:

```bash
# ¿está todo bien?
strataslam doctor profile.yaml
# mapear; Ctrl+C guarda; viewer:=true necesita Rerun (mira Instalar)
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
# un solo edificio
strataslam fuse ~/strataslam_maps/20261224_101500
# por dónde puede ir mi robot
strataslam traversability ~/strataslam_maps/20261224_101500 --height 0.8
```

Los comandos devuelven 0 cuando todo ha ido bien, así que se pueden usar en scripts.

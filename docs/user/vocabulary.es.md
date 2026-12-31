---
english: af38e5d6c6b3
---

# Entrenar un vocabulario visual: `strataslam vocab`

Con una cámara, StrataSLAM reconoce un lugar que ya ha visto comparando imágenes y, para hacerlo rápido, describe cada
imagen con las palabras de un **vocabulario**. Solo necesitas esta página si mapeas con una cámara un lugar que no se
parece a una oficina: exteriores, un almacén, un aparcamiento. Solo con un LiDAR no hay vocabulario.

## El que viene de serie

```yaml
fusion: {vocabulary: default}
```

`default` está entrenado con oficinas, en interiores (892 imágenes de TUM RGB-D, con licencia CC BY 4.0; la atribución
está en `strataslam_ros/vocabularies/`). Pruébalo primero.

## Entrena el tuyo

Guarda en una carpeta unos cientos de imágenes de tu cámara, de los lugares que verá y con vistas variadas:

```bash
strataslam vocab train ~/images --out vocab.bin
```

| Argumento | Qué es |
| --- | --- |
| `train` | La única acción |
| la carpeta | Imágenes de tu cámara (`.png`, `.jpg` o `.pgm`), también en sus subcarpetas |
| `--out` | El fichero que se escribe. Obligatorio |

Después indícalo en el perfil, con una ruta relativa a la carpeta del perfil, o en el arranque, que tiene prioridad:

```yaml
fusion: {vocabulary: vocab.bin}
```

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml vocabulary:=$HOME/vocab.bin
```

## ¿Es mejor?

Mapea la misma grabación con cada uno y compara el número de bucles, en la línea del registro que empieza por
`save_map:`:

```text
save_map: ... (721 keyframes, 7 loop closures accepted, ...)
```

Sin vocabulario StrataSLAM sigue mapeando, pero no cierra bucles con la cámara, así que la deriva no se corrige. Avisa al
arrancar y otra vez al guardar: `no vocabulary: visual loop closure is disabled`.

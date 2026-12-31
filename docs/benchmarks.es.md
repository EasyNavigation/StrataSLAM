---
english: 155e668460ae
---

# Mediciones y pruebas de control

Las cifras de StrataSLAM **1.5.0** (2026-12-31).
Las de una versión anterior están en esta misma página [en su etiqueta](https://github.com/EasyNavigation/StrataSLAM/tags).

TUM RGB-D y KITTI están aquí para detectar regresiones de la parte general (odometría visual, SLAM con LiDAR y cierre de
bucles): son lo bastante pequeños para la comprobación nocturna, que los compara con `real_data_baseline.json`. No evalúan
el tratamiento de las plantas. La evaluación con varias plantas (conjuntos de datos públicos y grabaciones propias, horas
de ejecuciones y decenas de GB) está en
[StrataSLAM_experiments](https://github.com/jmguerreroh/StrataSLAM_experiments).

## TUM RGB-D (frontend visual, 1000 puntos ORB, seguimiento con mapa local, sin cierre de bucles)

`strataslam_tum_run <sequence> out.tum` — RMSE del ATE tras alinear en SE(3).

| Secuencia | Imágenes seguidas | RMSE del ATE | ATE máximo |
| --- | --- | --- | --- |
| fr1/xyz | 798 / 798 | 0.0133 m | 0.0518 m |
| fr2/xyz | 3669 / 3669 | 0.0159 m | 0.0350 m |

Una subida de más del 10 % respecto a la versión anterior es una regresión; la comprobación nocturna falla si ocurre.

## KITTI raw (todo el proceso con LiDAR: odometría, cierre de bucles con Scan Context, backend)

`strataslam_kitti_run <drive_sync> <calib_dir> out` — RMSE del ATE de los fotogramas clave optimizados, tras alinear en
SE(3) con la solución GPS/INS del OXTS. KITTI es CC BY-NC-SA 3.0: se usa para evaluar y nunca se redistribuye.

| Recorrido | Longitud | Barridos | RMSE del ATE | ATE máximo | Bucles | Tiempo por barrido |
| --- | --- | --- | --- | --- | --- | --- |
| 2011_09_30_drive_0027 (odometry 07) | 692 m | 1106 | 0.41 m | 0.78 m | 1 | 57 ms (1 hilo; 67 ms en la máquina de la comprobación nocturna, más lenta) |

El cierre de bucle es la vuelta a un lugar conocido cerca del final del recorrido. Scan Context está configurado para
edificios (50 m de alcance), no ajustado para este recorrido. El tiempo por barrido era de 54 ms en la 1.3.1 y de 74 en la
1.3.2: el recorrido se ejecuta como equipo llevado a mano, cuyos fotogramas clave miden además la pendiente del suelo
respecto a sus paredes (ADR-0248), unos 9 ms cada uno con 64 haces desde el ADR-0256.

## Límites de tiempo (Google Benchmark, `strataslam_benchmarks`)

Equipo: x86-64 de 20 hilos a un máximo de 5.2 GHz, compilación Release, con el escalado de frecuencia de la CPU activado
(los tiempos tienen ruido). No se ha medido en equipos de tipo Jetson (no disponemos de ninguno).

| Medición | Este equipo | La máquina de la comprobación nocturna (GitHub) | Límite |
|---|---|---|---|
| Extracción ORB, 640×480, 783 puntos | 13.5 ms | 15.1 ms | ≤ 33 ms |
| Seguimiento visual (RGB-D simulado, por imagen) | 0.44 ms | 0.58 ms | — |
| Frontend LiDAR (64 haces, GICP, por barrido) | 4.0 ms | 5.7 ms | ≤ 50 ms |
| Actualización de iSAM2 (por fotograma clave, cadena de 400 fotogramas clave) | 0.034 ms | 0.030 ms | ≤ 20 ms |

La medición de ORB calienta OpenCV fuera del bucle cronometrado: la primera llamada de un proceso cuesta unos 2 s
(inicialización de sus backends), y una única iteración medida llegó a darlos como el coste de una extracción.

La cifra de iSAM2 es para una cadena sin cierres de bucle; los grafos con muchos cierres de bucle cuestan más
(relinealización): los tiempos de principio a fin están en los informes S01–S17.
La cifra del seguimiento usa imágenes simuladas ya reducidas a sus puntos (emparejar descriptores y PnP, sin procesar la
imagen), así que es una cota inferior para imágenes reales.

Lo que estas pequeñas mediciones no muestran: la entrada de ORB es una imagen sintética de 640x480, la del LiDAR un
barrido simulado de 64 x 360 alineado con 4 hilos, y la cadena de iSAM2 no tiene cierres de bucle. Con datos reales el
frontend LiDAR es más lento: el recorrido de KITTI de arriba (64 haces, unos 120 000 puntos por barrido) tarda 57 ms por
barrido con un hilo, por encima del límite de 50 ms, que los barridos reales de 64 haces solo cumplen con varios hilos.

## Requisitos de calidad

Los mide la comprobación automática (`.github/workflows/core.yml` y `lint.yml`).

- Cobertura de líneas de `strataslam_core` (gcovr, `scripts/check_coverage.py`, tarea `coverage`): geometry 97.6 %,
  backend/factors 94.7 %, floors 94.3 %, config 97.4 %, total 94.5 % (mínimos: 85 % en cada uno de estos
  cuatro, 80 % en cada fichero fuente, 90 % en total).
- Las 744 pruebas de la biblioteca principal pasan con ASan + UBSan (`-DSTRATASLAM_ENABLE_SANITIZERS=ON`, tarea
  `sanitizers`), sin ningún aviso de estas herramientas.
- clang-tidy (`.clang-tidy`, tarea `lint-cpp`): ningún aviso en `strataslam_core/src`.

---
english: 38ad87e14629
---

# Medir el ruido de una IMU (desviación de Allan)

El bloque `sensors.imu.noise` de un perfil (`accel_noise_density`, `gyro_noise_density`,
`accel_random_walk`, `gyro_random_walk`) se mide con una grabación de la IMU en reposo. Hoy el mapa sale igual diga lo
que diga ese bloque: StrataSLAM mide por sí mismo el ruido de la IMU mientras funciona. Los números te dicen lo buena que
es la IMU, para comparar dos o para dárselos a otro programa.

```bash
ros2 bag record -o imu_still /oak/imu                 # quieta 2-3 h como mínimo (6 h para el paseo aleatorio)
strataslam imu-noise imu_still --topic /oak/imu --margin 2 --plot allan.png
```

Deja el sensor sobre una superficie rígida, sin vibraciones ni corrientes de aire, y ya caliente (tenlo encendido un rato
antes). El comando escribe los cuatro valores con sus unidades, listos para pegar:

```yaml
sensors:
  imu:
    noise:
      accel_noise_density: 3.169e-03   # m/s^2/sqrt(Hz)
      gyro_noise_density: 2.459e-04    # rad/s/sqrt(Hz)
      accel_random_walk: 9.891e-06     # m/s^3/sqrt(Hz)
      gyro_random_walk: 3.684e-05      # rad/s^2/sqrt(Hz)
```

## Cómo se lee

La desviación de Allan de cada eje (la figura de abajo, de una grabación sintética con un ruido conocido) muestra cada
ruido como una pendiente en una gráfica log-log:

| Ruido | Dónde | Pendiente |
| --- | --- | --- |
| Ruido blanco, densidad **N** | valor en tau = 1 s | -1/2 |
| Paseo aleatorio del sesgo, **K** | la asíntota de los tau largos, llevada hacia atrás hasta tau = 3 s | +1/2 |
| Inestabilidad del sesgo | mínimo de la curva | 0 |

De los tres ejes se toma el peor, y `--margin` multiplica el resultado (una IMU en movimiento es peor que una quieta; lo
habitual es de 2 a 3). La herramienta avisa cuando:

- la grabación dura menos de 2 h (entonces el paseo aleatorio y la inestabilidad del sesgo no son fiables);
- la curva no llega a tau = 3 s;
- un eje no tiene pendiente +1/2 en los tau largos (el sesgo no llega a moverse durante la grabación): su paseo aleatorio
  es entonces una **cota superior**;
- la curva no baja como 1/sqrt(tau) antes de 1 s (vibración, o un sensor cuantizado): N puede ser pesimista.

Leer un rosbag2 necesita ROS (`rosbag2_py`; carga tu espacio de trabajo); la gráfica necesita matplotlib.

![Curvas de Allan de una grabación sintética](../media/allan_synthetic.png)

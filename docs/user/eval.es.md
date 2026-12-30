---
english: 67f63ba422a5
---

# Medir el error: `strataslam eval`

Si sabes dónde estuvo de verdad el robot (por una captura de movimiento, una estación total o un simulador), `eval` dice
cuánto se separa de ese recorrido la trayectoria del mapa.

```bash
strataslam eval <map_dir> --gt <folder> [--json]
```

La carpeta tiene:

| Fichero | ¿Hace falta? | Qué es |
| --- | --- | --- |
| `trajectory.tum` | sí | El recorrido real: una línea por instante, `time x y z qx qy qz qw`, en segundos y metros, con el reloj de la grabación |
| `floors.csv` | no | La planta real en cada instante: `stamp_ns,floor`, con -1 entre plantas |

Ejecuta antes [`fuse`](fusion.md) si el mapa tiene varias plantas. El mapa y la referencia no necesitan el mismo origen:
`eval` los alinea.

## Ejemplo

El mapa del [tutorial en simulación](../tutorials/simulation.md), cuya grabación viene con su referencia:

```bash
strataslam eval $MAP --gt ~/strataslam_demo
```

```text
| Metric | Value |
| --- | --- |
| ate_rmse_m | 0.118037 |
| ate_max_m | 0.200364 |
| keyframes | 721 |
| fused | 1 |
| loops_checked | 7 |
| false_loops | 0 |
| loop_err_worst_m | 0.111709 |
| loop_err_worst_deg | 0.664789 |
```

| Fila | Qué dice |
| --- | --- |
| `ate_rmse_m`, `ate_max_m` | La distancia al recorrido real: su media cuadrática y la peor. **Es lo primero que hay que mirar** |
| `keyframes` | Cuántos lugares se han comparado |
| `fused` | 1 si las plantas las colocó `fuse`, 0 si fue la odometría |
| `loops_checked`, `false_loops` | Bucles comparados con la referencia, y cuántos unen dos lugares que no son el mismo. Debería ser 0 |
| `loop_err_worst_m`, `_deg` | El error del peor bucle |
| `loops`, `collapse_rate` | Con `floors.csv`: cuántos bucles hay, y qué parte de ellos une dos plantas distintas. Debería ser 0 |

![La altura a lo largo del tiempo del recorrido estimado y del real](../media/docs_sim.png)

*Derecha: la altura de esa misma ejecución frente a la referencia.*

`--json` escribe lo mismo para que lo lea un programa.

## Cómo alinea

Solo con la posición y el rumbo (4 grados de libertad) cuando el mapa tiene varias plantas o está unido con `fuse`, para
no ocultar un error de inclinación; con la transformación rígida completa (SE(3)) cuando hay una sola planta. En un mapa
de varias plantas que no se ha unido, cada planta está donde la dejó la odometría, con su deriva.

«only N of M keyframes fall inside the ground truth's time span» significa que los dos relojes no son el mismo.

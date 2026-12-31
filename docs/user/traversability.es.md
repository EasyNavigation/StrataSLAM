---
english: 1979b4d7a9fc
---

# Transitabilidad: ¿por dónde puede ir tu robot?

Un mapa de ocupación dice dónde están las paredes. No sabe que un bordillo de 6 cm detiene a un robot y a otro no, que
el suelo se acaba en un hueco de escalera, ni que un robot de 1.2 m de alto no cabe debajo de una mesa. En cada planta
de un mapa, StrataSLAM mide cómo es el suelo, que es igual para cualquier robot, y a partir de eso hace el mapa de costes
del tuyo para Nav2.

![Cuatro planos del mismo vestíbulo: los escalones del suelo, la altura libre sobre él, los huecos que se ven hacia abajo (un atrio redondo) y el mapa de costes, con el atrio y las paredes infranqueables y la ruta del robot en naranja](../media/traversability.png)

*Una planta real, con el LiDAR de un robot terrestre: el atrio redondo no tiene ningún obstáculo a la altura del robot, y
es infranqueable.*

## Con cada mapa

Di en el perfil lo que puede hacer tu robot, y cada mapa se guarda con ella:

```yaml
output:
  traversability:
    enabled: true
    max_step: 0.08       # m, el escalón más alto que sube
    max_slope_deg: 15    # la pendiente máxima
    max_roughness: 0.05  # m, el suelo más irregular que cruza
    height: 0.5          # m, la altura libre que necesita (0.4 como mínimo: menos cuenta como 0.4)
    width: 0.6           # m, la suya: el suelo por el que pasó está libre
```

Se hace cuando acaba la ejecución y en cada `~/save_map`, después del mapa y de sus mapas de ocupación (un edificio de
tres plantas de 100 m de largo tarda 4 s y ocupa 1 GB de memoria), en un proceso propio: si falla, el nodo lo dice y el
mapa se guarda igualmente. Después de Ctrl+C, espera a que el launch termine solo: los mapas de ocupación y esto son lo
último que escribe. Está desactivada por defecto, porque los límites tienen que ser los de tu robot. Los guardados
automáticos no la llevan (ADR-0219).

![El mapa de costes del terreno alrededor de un edificio, dos veces: solo con lo que vio el sensor, la ruta del robot es una franja gris, desconocida; con el sitio donde estuvo el robot, la ruta está libre](../media/costmap_driven.png)

*Un LiDAR no ve el suelo que hay junto a su propio robot. A la izquierda, sin la anchura del robot, la ruta que recorrió
sería desconocida en algunos sitios; a la derecha, tal como se hace el mapa de costes, está libre.*

## De un mapa que ya tienes, o para otro robot

```bash
strataslam traversability <map_dir> --max-step 0.08 --max-slope 15 --height 0.5
# Otro robot, a partir de las capas que ya están:
strataslam traversability <map_dir> --reuse --max-step 0.03 --height 1.2
```

También está `--max-roughness`. `--width` es la anchura del robot que hizo el mapa (0.6 m por defecto), ya que el suelo
por el que pasó está libre. `--resolution` fija la celda (0.1 m por defecto) y `--floors 0,2` hace solo esas plantas.
Los huecos son infranqueables salvo con `--allow-no-ground`, para un robot que vuela.

## Qué obtienes

En `<map_dir>/traversability/floor_<k>/`, en el marco de esa planta:

- `costmap.pgm` y `costmap.yaml`, para el `map_server` de Nav2: infranqueable donde se supera un límite, libre donde se
  vio el suelo, los rayos del sensor cruzaron la celda o el robot estuvo sobre ella, y desconocido en el resto.
- Un TIFF float32 por capa, con `layers.yaml` (origen, resolución, unidades):

| Capa | Qué dice de una celda |
|---|---|
| `ground_height` | la altura del suelo (m) |
| `step` | el mayor salto hasta una celda vecina: un bordillo, el borde de un peldaño (m) |
| `slope` | la inclinación del suelo a su alrededor (grados) |
| `roughness` | cuánto se aparta el suelo de un plano en 0.5 m (m) |
| `clearance` | desde el suelo hasta lo más bajo que hay encima (m) |
| `no_ground` | un hueco que se ve hacia abajo: un hueco de escalera, un atrio, una escalera que baja |
| `driven` | a qué distancia está de por donde pasó el robot (m) |
| `transient` | con qué frecuencia estaba vacía, donde a veces se vio algo: cerca de 1, una persona que pasó; 0.35, estaba ahí dos de cada tres veces; 0, siempre igual, libre u ocupada |
| `observed_free` | espacio libre: el sensor vio más allá, así que ahí no hay nada. No dice nada del suelo |
| `gnss_error` | con un receptor GPS: cuánto se equivoca ahí (m; infinito sin señal) |
| `gnss_trust` | con un receptor GPS: la probabilidad de que se equivoque en menos de 2 m (de 0 a 1) |

Las dos últimas solo están en un mapa hecho con un receptor ([GNSS](../tutorials/gnss.md)), y solo a menos de 5 m de la
ruta: más lejos es desconocido, no malo. `gnss_route.csv` tiene lo mismo a lo largo de la ruta. `--gnss-within 5` pide
otro error distinto de 2 m.

`traversability/transitions.yaml` da el desnivel, el avance en horizontal y la pendiente media y máxima de cada escalera
y cada rampa.

Para usar el mapa de costes mientras el robot cambia de planta, mira [Navegar con el mapa](../tutorials/navigate.md).
Los ficheros se describen en el [formato del mapa](../data_format.md).

## Conviene saber

- En un mapa, las pasadas por un mismo lugar pueden diferir en altura unos centímetros: el suelo se mide llevándolas a
  su media, y tal como se ve de cerca, para que aquello por donde pasó el robot no salga como suelo irregular.
- Los huecos y las celdas libres salen de los campos `keyframe` y `range` de los puntos y de los mapas de ocupación: hace
  falta un mapa de la 1.0.0 o posterior, con `output.grid` activado (lo está por defecto). En un mapa más antiguo, los
  huecos están donde hay puntos por debajo de la planta, y eso marca también el suelo que los rodea.
- Un `transient` alto no siempre es algo que se movió: los bordes de paredes y muebles también lo tienen, porque los
  rayos a veces los tocan y a veces pasan a su lado.
- Las escaleras que suben junto a la ruta se distinguen peldaño a peldaño: infranqueables para un robot con ruedas, y
  para uno que las sube, según digan su `max_step`, `max_slope_deg` y `max_roughness`. Las escaleras que bajan son huecos.
- Las rampas que bajan y junto a las que el robot pasó sin recorrerlas se siguen a partir del suelo que vio, si son
  suaves (12 grados como mucho) y de más de unos 10 m². Las más pequeñas o más empinadas, y las que suben, se quedan
  como infranqueables: recórrelas mientras mapeas si tu robot tiene que usarlas. De una rampa vista solo desde más de
  15 m no se dicen los escalones ni la pendiente, y un desnivel de menos de unos 0.6 m donde no se vio su suelo puede
  pasarse por alto: recórrela antes de fiarte.
- Volver a guardar el mapa en su carpeta borra `traversability/`, que sería de otro mapa; con la opción activada se hace
  de nuevo.

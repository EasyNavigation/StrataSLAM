---
english: b4b2e63b6dcc
---

# Volver a usar un mapa guardado

Una ejecución puede empezar sobre un mapa guardado antes, para seguir ampliándolo o solo para saber dónde está en él.
Paso a paso: [continuar un mapa](../tutorials/continue.md), [volver a un edificio ya
mapeado](../tutorials/localize.md).

## Continuar un mapa guardado

Una ejecución posterior puede continuar un mapa guardado antes: pon su carpeta en `output.load_map`.

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", map_dir: "~/strataslam_maps/{date}_{time}"}
```

La ejecución empieza con las plantas guardadas, sus fotogramas clave, sus transiciones y sus niveles, y los fotogramas
clave guardados conservan sus poses: el mapa cargado es la referencia a la que añade la ejecución. Esta se coloca en él
por relocalización: sus primeros fotogramas clave esperan hasta que se reconoce un lugar y, durante 2 m o más, las paredes
que ven están donde las tiene el mapa, y entonces se unen a esa planta (ADR-0283). Donde el mapa tiene las mismas paredes
más de una vez (tramos iguales, salas construidas iguales), no dicen dónde está: sigue hasta un lugar que tenga una sola
vez. El mapa que se guarda al final (en `map_dir`, una carpeta nueva;
el cargado no se modifica) tiene las dos ejecuciones. Si la ejecución empieza donde el mapa no tiene ningún lugar, no se
relocaliza y recibe una planta propia, sin enlace con las demás: no está colocada en `map` (no hay `map -> floor_<k>`,
`placed: false`) hasta que la coloquen la fusión o las anclas (ADR-0178). En plantas construidas iguales, un lugar se
verifica en varias plantas y no dice en cuál está el robot: en ese caso dilo tú, con `output.start_floor`. Tampoco lo dice
si otra planta del mapa no está mapeada ahí y nada muestra que sea distinta. Un mapa con una sola planta no puede
distinguir una ejecución que empieza en otra construida igual: da también ahí la planta. Un mapa guardado mientras el
robot estaba en las escaleras, en un ascensor o perdido (un autoguardado antes de un fallo) lo dice, y una ejecución que
lo continúa se coloca solo en la planta que des. En plantas
construidas iguales, la planta que das no se puede comprobar, solo poner en duda: la ejecución avisa cuando el lugar también se verifica en otra
planta, y pregunta si es correcta cuando el lugar se verificó en otra y nunca en ella (ADR-0181).
La ejecución se coloca entonces solo en esa planta y, si empieza en una parte de ella aún sin mapear, se mantiene en esa
planta, enlazada con el último fotograma clave guardado en ella como tras una pérdida corta, hasta que los bucles de
tres de sus fotogramas clave coinciden en dónde está (ADR-0223). Admite mapas hechos con la odometría del LiDAR y
continuados con la odometría del LiDAR; un mapa hecho con la odometría de la cámara se rechaza. Quien coloca la
ejecución en el mapa es el LiDAR, diga lo que diga `fusion.loop_closure_from`: los lugares de la cámara del mapa
cargado se conservan en el nuevo, pero no se buscan (el mapa no tiene los parámetros intrínsecos). Con cámara y LiDAR, los bucles son por defecto los de la
cámara, y entonces no se buscan los bucles posteriores de la ejecución con los fotogramas clave cargados: pon
`loop_closure_from: both` para tenerlos. Un mapa se carga entero, y se rechaza, diciendo lo que falta, si no
tiene todo con lo que se guardó (ADR-0284): uno grande ocupa tanta memoria como la ejecución que
lo hizo.

## Localizarse en un mapa guardado

Un robot que solo necesita saber dónde está en un mapa hecho antes se ejecuta con `output.localization_only: true` junto
a `output.load_map` (ADR-0192):

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", localization_only: true}
```

El mapa está congelado: no se guarda nada de la ejecución (`~/save_map` se niega, y el nodo no guarda nada al parar),
sus plantas siguen donde las colocó el mapa y no se añade ninguna. La ejecución se coloca en el mapa por relocalización,
en cualquier planta (o en `output.start_floor`); hasta entonces `floor_state.localized` es false y no se publica nada en
`map`. Donde el mapa tiene un fotograma clave a menos de 2 m, la ejecución no añade ninguno: sigue a partir de los del
mapa (ADR-0135 aplicado al mapa), de modo que un robot en las rutas mapeadas no ocupa más memoria que la del mapa; fuera
de ellas añade fotogramas clave como cuando mapea, solo en memoria. Una ejecución sin colocar lo sigue intentando, y
conserva solo sus últimos fotogramas clave. Un cambio de planta (escaleras, rampa, ascensor) termina con el robot
colocado de nuevo por un lugar de la planta a la que llegó; `localized` es false entre plantas y hasta ese momento, y en
un nivel que el mapa no tiene, hasta que el robot vuelve a uno que sí tiene. El lugar de un solo fotograma clave no
coloca al robot (la cabina o el vestíbulo de un ascensor tienen sitios gemelos, y nada devuelve a su sitio una
colocación en un mapa congelado): los lugares verificados de cada fotograma clave votan por dónde sitúan al robot, y se
le coloca donde votaron 3 fotogramas clave, el doble que en cualquier otro sitio. Un lugar que se verifica en varias
plantas (un vestíbulo de ascensor igual en todas) no dice en cuál está el robot: la ejecución lo avisa, y entonces
necesita 5 votos, o que le des la planta, con `output.start_floor` o en marcha con `~/mark_floor_change` y la planta
(`target_floor`), que mientras no está localizado solo dice dónde está. En plantas construidas iguales de punta a punta,
donde el mapa cubre una parte de una sola planta, allí solo se verifica esa planta, esté el robot en la que esté: di la
planta. `map` es la planta 0 del mapa, empiece la ejecución en la planta que empiece. Un mapa escrito por la 0.10.0 o
anterior no dice cuáles de sus fotogramas clave se tomaron en la cabina de un ascensor (ADR-0179): para él son lugares,
y una cabina es igual en todas las plantas; para localizarte, vuelve a mapear el edificio.

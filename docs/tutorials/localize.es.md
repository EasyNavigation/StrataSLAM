---
english: 911bc0023b54
---

# Volver a un edificio ya mapeado

Un robot que trabaja en un edificio necesita saber dónde está en el mapa que ya se hizo, no un mapa nuevo. Aquí el robot
del [tutorial del LiDAR 3D](real-building.md) vuelve a las mismas plantas en otra grabación, y al empezar no sabe
dónde está.

![El robot, un punto amarillo, sobre los planos guardados de las tres plantas: al principio no está situado; luego recorre la planta 1, sube a la planta 2 y vuelve a la planta 1](../media/tutorial_localize.webp)

*La ejecución de esta página sobre el mapa guardado. Mientras dice «not localized yet» (aún sin localizar) no hay punto:
el robot no sabe dónde está, y lo dice.*

## 1. Otra grabación

```bash
cd ~/summit
# 3.7 GB
wget https://zenodo.org/records/24899584/files/summit_20261203_120119_E3.tar
tar xf summit_20261203_120119_E3.tar
```

## 2. El mismo perfil, sobre el mapa

Copia `summit.yaml` como `summit_localize.yaml` y cambia su `output`:

```yaml
output: {load_map: "~/strataslam_maps/summit", localization_only: true}
```

El mapa queda congelado: no se guarda nada, no se añade ninguna planta y las que tiene no se mueven.

## 3. Localiza el robot

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit_localize.yaml \
    bag:=$HOME/summit/summit_20261203_120119_E3
```

```text
map loaded (frozen: localization only): 3 floor(s), 3129 keyframes; the run is placed on it by relocalization
frozen map: not localized yet; still trying
relocalized: session placed on its floor
floor transition ended: elevator 1->2 dz=3.891880
frozen map: on floor 2, not localized until a place of it is found
relocalized: session placed on its floor
floor transition ended: elevator 2->1 dz=-3.792290
relocalized: session placed on its floor
on the map loaded: placed 20.6 s after the run's first output; localized at 84.3 % of 7052 outputs; ...
localization only: the map was not changed, nothing saved
```

Esta grabación empieza en la planta 1 del mapa, sube a la planta 2 y vuelve. El robot queda situado cuando coinciden tres
lugares por los que pasa: uno solo no basta en un edificio con plantas que se parecen. Después de cada viaje en ascensor
se vuelve a situar, en la planta a la que ha llegado.

En vivo, `/strataslam/floor_state` dice la planta y si el robot está localizado (`localized`); mientras no lo está, no se
publica nada en `map`, así que un planificador espera en vez de conducir con una pose equivocada. Si las plantas se
parecen y la ejecución no puede distinguirlas, lo dice: indica la planta con `output.start_floor` o, con el nodo en
marcha, con el servicio `~/mark_floor_change`.

## ¿Localizarse o seguir mapeando?

| | `localization_only: true` | `load_map` solo |
|---|---|---|
| El mapa | no cambia | crece: las dos ejecuciones, en una carpeta nueva |
| Memoria en los recorridos ya mapeados | la del mapa | la del mapa y lo que añade la ejecución |
| Una planta que el mapa no tiene | ahí no se localiza | una planta nueva |
| Para | un robot trabajando | terminar o ampliar un mapa |

Los detalles: [localizarse en un mapa guardado](../user/saved-maps.md#localizing-on-a-saved-map) y
[continuar un mapa guardado](../user/saved-maps.md#continuing-a-saved-map).

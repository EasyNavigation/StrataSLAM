---
english: 60b65eab0450
---

# Tutoriales

Cada uno va de principio a fin y enseña lo que deberías ver.

**¿Es tu primera vez?** [Haz un primer mapa en simulación](simulation.md): un edificio de dos plantas idénticas. Sin
sensor y sin descargar nada.

## Hacer un mapa: ¿qué sensor tienes?

| Tienes | Tutorial |
| --- | --- |
| Un LiDAR 3D, en un robot o en la mano | [Con un LiDAR 3D](real-building.md): tres plantas y un ascensor, desde una grabación pública |
| Un escáner láser 2D en un robot terrestre, solo o con una cámara | [Con un láser 2D](laser-2d.md): el mapa 2D de una planta; con la cámara, la sala en 3D y en color |
| Una o varias cámaras RGB-D, en un robot o en la mano | [Con una cámara](camera.md): el mapa en 3D y en color |

Después, con el robot delante: [mapear en vivo](live.md), desde sus topics hasta el mapa guardado. Es igual con cualquier
sensor.

## Volver a usar el mapa

- [Volver a un edificio ya mapeado](localize.md): el robot se encuentra a sí mismo en el mapa, que no cambia.
- [Continuar un mapa](continue.md): añade otro día lo que faltaba.

## Ir más allá

- [Situarlo en la Tierra](gnss.md): con un receptor GNSS.
- [Navegar con él](navigate.md): qué le da cada planta a Nav2 y qué marcos usar.
- [Convertirlo en un NavMap](navmap.md): el edificio entero en una sola malla, y lo que sabe cada una de sus celdas.

Lo que hace cada comando está en [las herramientas](../user/tools.md).

# Tutorials

Each one goes from start to finish and shows what you should see.

**New here?** [Make a first map in simulation](simulation.md): a two-storey building with identical floors. No sensor, no
download.

## Make a map: which sensor do you have?

| You have | Tutorial |
| --- | --- |
| A 3D LiDAR, on a robot or in your hand | [With a 3D LiDAR](real-building.md): three floors and an elevator, from a public recording |
| A 2D laser scanner on a ground robot, alone or with a camera | [With a 2D laser](laser-2d.md): the 2D map of a floor; with the camera, the room in 3D and in colour |
| One or more RGB-D cameras, on a robot or in your hand | [With a camera](camera.md): the map in 3D and in colour |

Then, with the robot in front of you: [map live](live.md), from its topics to the saved map. It is the same for any
sensor.

## Use the map again

- [Come back to a mapped building](localize.md): the robot finds itself on the map, which does not change.
- [Go on with a map](continue.md): add what was missing on another day.

## Take it further

- [Place it on the Earth](gnss.md): with a GNSS receiver.
- [Navigate with it](navigate.md): what each floor gives Nav2, and which frames to use.
- [Turn it into a NavMap](navmap.md): the whole building in one mesh, and what each of its cells knows.

What each command does is in [the tools](../user/tools.md).

# Place the map on the Earth (GNSS)

A map starts at the place where the robot started. With a GNSS receiver on the robot, StrataSLAM also says where that is
on the Earth and which way it faces, so that the map can be laid on an aerial photo or an official plan. Outdoors the
receiver also keeps the map from drifting, and the map tells you afterwards where the receiver can be trusted.

![The walls of a building, the cars parked beside it and the robot's path, from a StrataSLAM map, over an aerial photo of the place](../media/gnss_aerial.jpg)

*A ground robot's map over an aerial photo. This robot's GPS has no RTK, so its placement was adjusted by 1.8 m to match
the photo. Aerial photo: PNOA, CC BY 4.0 [scne.es](https://www.scne.es).*

There is no public recording with GPS yet, so follow this page with your robot. The figures show what you should get:
they are from a Robotnik Summit XL that leaves a building and drives around it.

## 1. The receiver

You need:

- a driver that publishes `sensor_msgs/NavSatFix`, with its covariance if it can;
- a static transform from `base_link` to the antenna, whose frame is the `header.frame_id` of the fixes;
- part of the route **outdoors**, and not only around one spot: the heading comes from the distance covered. A lap of
  some tens of metres in the open is enough.

```bash
# frame_id, latitude, longitude, position_covariance
ros2 topic echo /gps/fix --once
# the antenna on the robot
ros2 run tf2_ros tf2_echo base_link <its frame_id>
```

## 2. The profile

Add this to your robot's profile:

```yaml
sensors:
  gnss: {enabled: true, topic: /gps/fix}
```

## 3. Check it and map

```bash
strataslam doctor profile.yaml                 # the row gnss_rate: 1 Hz or more
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

`viewer:=true` needs Rerun, installed once ([how](../user/viewers.md#the-live-view-rerun)). Without it, leave `viewer:=true` out.

From here on the fixes also correct the map's drift outdoors: once a floor has ten of them, 5 s apart and over at least
20 m (more with a poor receiver), the node says `gnss: floor 0 is held to the receiver's fixes from now on`. How much they
weigh is the uncertainty your receiver publishes, so check that it is a sensible one: a claim of 1 cm by a receiver that
is metres off would bend the map. If it publishes none, each fix is taken as good to 5 m. To keep the map as the other sensors made it, add `correct_map: false`.

![A car's map of a motorway against the road it drove, three times: without GPS the map is tens of metres off; with a receiver good to 1.5 m, and with one good to 0.5 m, it follows the road](../media/docs_gnss_motorway.png)

*16.6 km of a simulated motorway with a LiDAR alone, which has little around to hold its heading, and with two
receivers. Where the LiDAR loses count of the metres, the robot's place in `map` jumps by some metres as the fixes put it
right; in `odom` it does not.*

Begin indoors or outdoors, as you like. To map a recording add `bag:=`, and record the GNSS topic with the rest.

## 4. What you get

`georef.yaml`, in the map's folder:

```yaml
georeferenced: true
origin:
  latitude_deg: 40.284153668632221
  longitude_deg: -3.8214713481702751
  altitude_m: 730.70713549666107
heading_deg: 1.3261720584415488
sigma: {heading_deg: 0.41, east_m: 0.44, north_m: 0.30, up_m: 0.61}
utm: {zone: 30, hemisphere: north, epsg: 32630, easting: 430170.57, northing: 4459619.95, heading_deg: 0.80}
fixes: {received: 478, on_trajectory: 473, used: 207}
residuals: {horizontal_median_m: 0.28, horizontal_rms_m: 0.60, horizontal_max_m: 1.86}
```

*(shortened)* The map's origin is there, and its x axis points 1.3° from east. Of 478 fixes it used 207:

![A plan of the building's walls with the robot's path: the fixes near the building are metres off and marked as not used, those in the open follow the path and are used](../media/docs_gnss_fixes.png)

*The same run, its ground floor. Beside the building the fixes are up to 15 m from the robot's true path, so they are left
out; in the open they follow it.*

If it says `georeferenced: false`, the reason is beside it: usually too few fixes in the open.

## 5. Use it

When the map is saved, each fix is placed on the trajectory at its stamp (the antenna's place on the robot from TF),
and the map frame's origin and heading are fitted to them (ADR-0191): `georef.yaml` in the map folder gives the
origin's latitude, longitude and height, the heading of the map's x axis (counterclockwise from east), their
covariance, the UTM zone and the residuals; each floor's `gps.csv` lists its fixes, which were used and how far each
was from the fit. A point (x, y, z) of the map is at east, north, up
(x cos h - y sin h, x sin h + y cos h, z) of the origin ([data format](../data_format.md)):

```python
from strataslam_tools import mapio
geo = mapio.read_georef("~/strataslam_maps/20261222_101500")
enu = mapio.map_to_enu(geo, points)   # N x 3 map points -> east, north, up (m) of geo["origin"]
```


The same place in QGIS or Google Earth: `utm` has the origin in metres with its EPSG code, and the heading to turn the map
by.

## Where can the robot trust it?

A robot that goes in and out of buildings has to know where to leave its receiver and use the LiDAR. The map says so,
along the route and on the cells around it:

```bash
strataslam traversability ~/strataslam_maps/20261222_101500
```

![Two plans of the robot's lap in and out of the building. On the left the cells around the route, red indoors and beside the walls, blue in the open; on the right the route itself, in red where the receiver is 20 m off or more](../media/docs_gnss_quality.png)

*The same run. Indoors, on the left of the plan, the receiver goes on giving fixes, 20 m off or more; it can be
trusted again some tens of metres after leaving the building.*

- **Reliability** (`gnss_trust`), on the left: the probability of the receiver being less than 2 m off there.
  `--gnss-within 5` asks for another error.
- **Expected error** (`gnss_error`), on the right: how far off it is there, in metres.

Both are layers of [the map's traversability](../user/traversability.md), and `gnss_route.csv` has them along the route.
They come from what the receiver said of itself and from how far its fixes were from the map, as receivers often claim
less than their error beside a building. One run is a sample of one day's satellites; several on the same map make it
better. A [NavMap](navmap.md) made from the map has both on its triangles, so a planner can prefer the ground where
the receiver works.

## How good is it?

Fixes taken indoors, under bridges or among tall buildings are often metres off: those more than 2 m from the
others' fit (more with a poorer receiver, up to 40 m) are not used, and `residuals` tells how well the rest agree. With under 10 fixes that agree, or with the
robot within a few metres of where it started (the heading is not fixed), `georeferenced: false` says why. Only
floors placed in the map frame take part; `strataslam fuse` writes `fused/georef.yaml` with the floors as it fused
them.

The map is as well placed as your receiver: without corrections it can be a few metres off for a whole run, which its
fixes, agreeing with each other, do not show, nor do `sigma` and `residuals`. With RTK this is centimetres. Aerial
photos and official maps may use another datum: in Europe ETRS89, now about a metre from the receiver's WGS84.

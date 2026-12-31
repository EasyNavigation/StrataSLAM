# Train a visual vocabulary: `strataslam vocab`

With a camera, StrataSLAM recognises a place it has seen by comparing images, and to do it fast it describes each image
with the words of a **vocabulary**. You need this page only if you map with a camera a place unlike an office: outdoors, a
warehouse, a car park. With a LiDAR alone there is no vocabulary.

## The one that comes with it

```yaml
fusion: {vocabulary: default}
```

`default` is trained on indoor offices (892 images of TUM RGB-D, under CC BY 4.0; the attribution is in
`strataslam_ros/vocabularies/`). Try it first.

## Train yours

Save some hundreds of images from your camera, of the places it will see and with varied views, in one folder:

```bash
strataslam vocab train ~/images --out vocab.bin
```

| Argument | What it is |
| --- | --- |
| `train` | The only action |
| the folder | Images of your camera (`.png`, `.jpg` or `.pgm`), also in its subfolders |
| `--out` | The file to write. Required |

Then give it in the profile, relative to the profile's folder, or at launch, which wins:

```yaml
fusion: {vocabulary: vocab.bin}
```

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml vocabulary:=$HOME/vocab.bin
```

## Is it better?

Map the same recording with each and compare the number of loops, in the line of the log that starts with
`save_map:`:

```text
save_map: ... (721 keyframes, 7 loop closures accepted, ...)
```

Without a vocabulary StrataSLAM still maps, but does not close loops with the camera, so the drift is not corrected. It
warns at the start and again when it saves: `no vocabulary: visual loop closure is disabled`.

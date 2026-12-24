# Make your profile

Say what your robot has and copy the profile that comes out. It has only what you need; every other option keeps its
default. Nothing leaves this page: the profile is written in your browser.

<div id="profile-builder" markdown>

The form needs JavaScript. Without it, [start from a template](profiles.md).

</div>

## What to do with it

1. Save it as `my_robot.yaml`.
2. Check it, with the robot on or with a recording. `doctor` looks at the topics, their rates and the transforms, and says
   how to fix what is wrong ([doctor](doctor.md)):

    ```bash
    strataslam doctor my_robot.yaml
    strataslam doctor my_robot.yaml --bag my_bag
    ```

3. [Map with it](../tutorials/live.md).

To see which topics your robot has: `ros2 topic list -t`. Its frame is the one the other sensors hang from in
`ros2 run tf2_tools view_frames`, usually `base_link`.

What each option does, and those this page does not ask about, is in
[every option of the profile](profile-options.md).

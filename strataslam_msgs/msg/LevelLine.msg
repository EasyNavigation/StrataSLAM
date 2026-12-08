# The level line of the live view, for a plot (PlotJuggler), published on /strataslam/level with the floor state: the
# robot's height in the map frame (as placed live, as the TF tree), in the series of the floor it is on, or in
# `transition` while it changes floor; NaN in every other series, so that each series is drawn only while the robot
# is on its floor. Where it changes series, that sample is in both, so the line goes on without a gap.
std_msgs/Header header        # stamp: the data's; frame_id: the frame the floors are placed in
int32 floor                   # the floor it is on; -1 in a transition or while lost
float64 height                # the robot's height (m), whatever the series
float64[] floors              # one series per floor found so far: floor k at index k (a plot shows only those)
float64 transition
float64 barometer             # the barometric height, offset to the robot's height at its first reading; NaN without

# Floor state published on /strataslam/floor_state.
std_msgs/Header header
int32 floor                # active floor; -1 while a transition is in progress or the floor is pending
string state               # on_floor | in_transition | lost | pending
string transition_type     # type of the last transition: stairs | ramp | elevator | aerial | unknown | ""
uint32 session
uint32 num_floors
float64 altitude           # m above floor 0 (barometer / IMU / odometry)
bool has_baro              # a barometer is enabled and has reported
float64 baro_height        # m, filtered barometric height since start-up (if has_baro)
bool height_known          # false: nothing measured the active floor's height above floor 0 (opened after a change
                           # nothing measured, a storey up by a guess, or reached from such a floor; ADR-0174)
bool placed                # false: nothing places the active floor against the others (reached across a turn nothing
                           # measured, a run on a loaded map not relocalized, or from such a floor): no map -> floor_<k>
                           # (ADR-0168, ADR-0178)
bool localized             # the robot's place on the map is known: false while a session waits for its relocalization
                           # (after a loss; on a loaded map until it is placed on it; with output.localization_only
                           # also between floors, until a place of the floor reached is found; ADR-0192)

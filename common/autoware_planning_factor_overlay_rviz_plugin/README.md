# autoware_planning_factor_overlay_rviz_plugin

RViz2 **display plugin** that overlays the planning factors on the 3D view: where the planning modules make the vehicle stop, slow down, shift or turn, and which module it is.

It shows a strip of the road ahead with the factors at their distances, and a list of the nearest ones.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`PlanningFactorOverlay`**.

## What is shown

The **strip** is the road ahead, from the vehicle at its left end to the **Range** at its right end.

| Symbol                   | Factor                                                                                                                                    |
| ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------- |
| Red square on a pin      | Where a module makes the vehicle stop                                                                                                     |
| Yellow triangle on a pin | Where a module makes the vehicle slow down                                                                                                |
| Blue section with arrow  | Where a module shifts or turns the vehicle, from the beginning to the end, with the direction. It is brighter while the vehicle is in it. |

- A factor beyond the range is drawn at the end of the strip, fainter.
- A factor behind the vehicle, and the beginning of a section that the vehicle is in, are drawn at the vehicle.

The **list** has the nearest factors, the nearest first, each with its symbol, its module (e.g. `obstacle_stop`), what the module does (`stop`, `slow down`, `shift` or `turn`) and its distance. A shift or a turn has the distances to the beginning and to the end of its section.

- The detail that a module gives, e.g. `red_light_violation`, follows the module if there is room.
- A module can report a factor more than once, e.g. once for each trajectory that it checks. Factors that would be listed alike are one row with their count, e.g. `×2`.

- The list has a fixed number of **Rows**, so the overlay keeps its size while the factors change. If there are more factors, the last row says how many are left out, e.g. `+2 more`.
- `no factors` is shown if the modules report none, and `no data` if no message has arrived for 1 s, e.g. after the planner stopped.

## Which modules are shown

Every planning module publishes its factors on a topic of its own, e.g. `/planning/planning_factors/obstacle_stop`. The display looks for the topics that begin with the **Topic Prefix** once a second and reads all of them, so a module that starts later is shown too. The Status of the display says how many modules it reads.

All modules are shown, including a planner whose trajectory is not the one that is driven. **Exclude** leaves out the modules whose topic contains one of its words, e.g. `safety_planner, validator`.

## Properties

| Property                   | Description                                                                                  |
| -------------------------- | -------------------------------------------------------------------------------------------- |
| Topic Prefix               | The topics of planning factors that begin with this are read.                                |
| Exclude                    | Words separated by commas. A topic that contains one of them is not read. Empty to read all. |
| Anchor, Offset X, Offset Y | Corner of the 3D view the overlay is attached to, and the distance from it.                  |
| Width                      | Width of the overlay in pixels. The strip spans it.                                          |
| Range                      | Distance ahead of the vehicle that the strip shows in meters.                                |
| Rows                       | Rows of the list. `0` shows only the strip.                                                  |
| Font Size                  | Size of the text in pixels. The strip and the rows follow it.                                |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the strip and the list.                             |

## Limitations

- The factors are shown as the modules report them. The display does not know which planner is driven, so the factors of a planner that is not selected are shown like those of the one that is.
- The distance is the one in the message. A module that does not fill it in is listed with `0.0 m`.
- The velocity at a slow down, the shift length and the safety factors of the message are not shown.
- The velocity factors and the steering factors of the AD API (`/api/planning/velocity_factors`, `/api/planning/steering_factors`) are not read. They have the factors of the modules that the AD API collects, which are not all modules.

## ROS interfaces

| Topic                                 | Type                                                      |
| ------------------------------------- | --------------------------------------------------------- |
| `/planning/planning_factors/<module>` | `autoware_internal_planning_msgs/msg/PlanningFactorArray` |

- **Subscribes** to every topic of this type that begins with the Topic Prefix.
- **Does not publish** topics.

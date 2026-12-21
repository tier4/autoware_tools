# autoware_planning_factor_overlay_rviz_plugin

RViz2 **display plugin** that overlays the velocity factors and the steering factors of the AD API on the 3D view.

It shows what the Velocity Steering Factors Panel shows, in a fraction of its room: a strip of the road ahead with the factors at their distances, and a list of the nearest ones.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`PlanningFactorOverlay`**.

## What is shown

The **strip** is the road ahead, from the vehicle at its left end to the **Range** at its right end.

| Symbol                   | Factor                                                                                                                   |
| ------------------------ | ------------------------------------------------------------------------------------------------------------------------ |
| Red square on a pin      | Velocity factor for which the vehicle has stopped                                                                        |
| Yellow triangle on a pin | Velocity factor that the vehicle approaches                                                                              |
| Blue section with arrow  | Steering factor, from where it begins to where it ends, with its direction. It is brighter while the vehicle is turning. |

- A factor beyond the range is drawn at the end of the strip, fainter.
- A factor behind the vehicle, and the beginning of a section that the vehicle is in, are drawn at the vehicle.

The **list** has the nearest factors, the nearest first, each with its symbol, its behavior (e.g. `traffic-signal`), its status and its distance. A steering factor has the distances to the beginning and to the end of its section.

- The list has a fixed number of **Rows**, so the overlay keeps its size while the factors change. If there are more factors, the last row says how many are left out, e.g. `+2 more`.
- `no factors` is shown if the planner reports none, and `no data` if no message has arrived for 1 s, e.g. after the planner stopped.

## Properties

| Property                   | Description                                                                 |
| -------------------------- | --------------------------------------------------------------------------- |
| Velocity Factors Topic     | Topic of the velocity factors. Empty to leave them out.                     |
| Steering Factors Topic     | Topic of the steering factors. Empty to leave them out.                     |
| Anchor, Offset X, Offset Y | Corner of the 3D view the overlay is attached to, and the distance from it. |
| Width                      | Width of the overlay in pixels. The strip spans it.                         |
| Range                      | Distance ahead of the vehicle that the strip shows in meters.               |
| Rows                       | Rows of the list. `0` shows only the strip.                                 |
| Font Size                  | Size of the text in pixels. The strip and the rows follow it.               |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the strip and the list.            |

## Limitations

- The factors are those of the AD API. A planner whose modules the AD API does not collect reports no factors there, and the overlay then shows `no factors`. The factors of such a planner are published on `/planning/planning_factors/...` in another message type, which this display does not read.
- The Velocity Steering Factors Panel marks a factor that cannot be reached with the jerk that is set. This display does not.

## ROS interfaces

| Topic                            | Type                                             |
| -------------------------------- | ------------------------------------------------ |
| `/api/planning/velocity_factors` | `autoware_adapi_v1_msgs/msg/VelocityFactorArray` |
| `/api/planning/steering_factors` | `autoware_adapi_v1_msgs/msg/SteeringFactorArray` |

- **Subscribes** to the topics above, which can be changed with the properties.
- **Does not publish** topics.

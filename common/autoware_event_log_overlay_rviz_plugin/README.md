# autoware_event_log_overlay_rviz_plugin

RViz2 **display plugin** that overlays a log of driving events on the 3D view: when the driver overrode the vehicle, when an MRM operated, when autonomous driving began again, and optionally when the planner switched and when a trajectory modifier or optimizer acted.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`EventLogOverlay`**.

## What is shown

The log is a table of the latest events, the latest first, with their number, time, type and detail.

| Type  | Event                                                                  | Detail                                                                                         | Shown       |
| ----- | ---------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------- | ----------- |
| `OR`  | The driver overrides the vehicle                                       | What is overridden, e.g. `brake`                                                               | Always      |
| `MRM` | An MRM operates, succeeds or fails                                     | Number and name of its behavior, e.g. `#03 comfortable_stop`, `#03 comfortable_stop succeeded` | Always      |
| `OP`  | The vehicle begins to drive autonomously, e.g. again after an override | `AUTO`                                                                                         | Always      |
| `PLN` | The trajectory of another planner is selected                          | `MLPlanner → SafetyPlanner_Cautious`                                                           | By property |
| `MOD` | A trajectory modifier begins to act                                    | Modifier and what it does, e.g. `obstacle_stop: stop`                                          | By property |
| `OPT` | A trajectory optimizer begins to act                                   | `fired`                                                                                        | By property |

- The number counts the events since the log was cleared, also those of the types that are not shown. **Reset** of RViz clears the log.
- The time is that of the message of the event, as the time of day in the local time zone. With a recording it is the time of the recording.
- The badge of an override is purple, that of an MRM is red and that of the beginning of autonomous driving is green, so that they stand out.
- An event that is older than **Fade After** is drawn fainter. The age is counted in the time of the messages, so it does not advance while a recording is paused.
- The log has a fixed number of **Rows**, so the overlay keeps its size while events are added.
- What is on when the display starts is logged too, e.g. an MRM that already operates.

## Where the events come from

| Type  | Topic (default)                                                                     | Event                                                                                         |
| ----- | ----------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| `OR`  | `/vehicle/status/override_status`                                                   | A flag of the message turns on                                                                |
| `MRM` | `/api/fail_safe/mrm_state`                                                          | The state becomes operating, succeeded or failed, or the behavior of an operating MRM changes |
| `OP`  | `/api/operation_mode/state`                                                         | The vehicle begins to drive autonomously                                                      |
| `PLN` | `/planning/trajectory_selector/trajectory_selector_node/output/scored_trajectories` | The planner of the candidate with the highest score changes                                   |
| `MOD` | Topics that begin with `/planning/planning_factors/modifier_`                       | A modifier begins to publish a planning factor                                                |
| `OPT` | `/planning/trajectory_generator/trajectory_processor/debug/mppi/enabled`            | The flag turns on                                                                             |

- **`OR` and `OPT`** take a topic of any type. Its type is looked up when the topic is advertised, and every field that is a boolean or an 8 bit integer is a flag, also in nested messages. The detail is the name of the field without what every flag has, e.g. `brake_over_ride_status.data` is `brake`. So the override report of a vehicle is read without building this package against its vehicle interface.
- **`MRM`**: the behaviors of the AD API have their names. For a behavior that a vehicle adds, the name is asked from `/api/fail_safe/list_mrm_description` once. Without that service, e.g. while a recording is played, such a behavior is only numbered, e.g. `#11`.
- **`MRM` and `OP`** are subscribed with the QoS of the publishers of their topics, so the topic can be the state of the AD API, which is kept for late joiners, or the same state inside of Autoware, which is published periodically, e.g. `/system/operation_mode/state`.
- **`OP`**: the vehicle drives autonomously when the operation mode is autonomous, Autoware controls the vehicle and the change to the mode is completed. So there is an event when the vehicle is engaged, and when it is engaged again after an override.
- **`PLN`**: the name of the planner is that of the trajectory generator without the number of its batch, e.g. `MLPlanner_batch_0` is `MLPlanner`. `none` means that there is no candidate, e.g. when every trajectory is rejected.
- **`MOD`**: the topics are looked for once a second, so a modifier that starts later is found.

## Properties

| Property                   | Description                                                                          |
| -------------------------- | ------------------------------------------------------------------------------------ |
| Override Topic             | Topic of the `OR` events. Empty to leave them out.                                   |
| MRM Topic                  | Topic of the `MRM` events. Empty to leave them out.                                  |
| Operation Mode Topic       | Topic of the `OP` events. Empty to leave them out.                                   |
| Planner Switch, Topic      | Show the `PLN` events, and their topic.                                              |
| Modifier, Topic Prefix     | Show the `MOD` events, and the beginning of their topics.                            |
| Optimizer, Topic           | Show the `OPT` events, and their topic.                                              |
| Anchor, Offset X, Offset Y | Corner of the 3D view the overlay is attached to, and the distance from it.          |
| Width                      | Width of the overlay in pixels. A detail that does not fit is shortened.             |
| Rows                       | Rows of the log.                                                                     |
| Font Size                  | Size of the text in pixels. The rows follow it.                                      |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the log.                                    |
| Fade After                 | Age in seconds after which an event is drawn fainter. `0` draws every event in full. |

The Status property of the display says for each type whether its topic is received.

## ROS interfaces

- **Subscribes** to the topics in [Where the events come from](#where-the-events-come-from).
- **Calls** `/api/fail_safe/list_mrm_description` once, if it is available.
- **Does not publish** topics.

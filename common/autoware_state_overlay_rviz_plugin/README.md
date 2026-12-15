# autoware_state_overlay_rviz_plugin

RViz2 **display plugin** that overlays a compact list of the Autoware states on the 3D view.

It shows what the Autoware State Panel, the Control Mode Display and the Driving Factor Panel show, in a fraction of their room. It has no buttons: use it when the states only need to be watched.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`AutowareStateOverlay`**.

A row shows `-` until its first message has been received.

## Rows

| Row          | Topic                                    | Type                                                         |
| ------------ | ---------------------------------------- | ------------------------------------------------------------ |
| Operation    | `/api/operation_mode/state`              | `autoware_adapi_v1_msgs/msg/OperationModeState`              |
| Vehicle      | `/vehicle/status/control_mode`           | `autoware_vehicle_msgs/msg/ControlModeReport`                |
| Driving      | `/planning/driving_factor`               | `lane_event_classifier_msgs/msg/DrivingFactor`               |
| Route        | `/api/routing/state`                     | `autoware_adapi_v1_msgs/msg/RouteState`                      |
| Localization | `/api/localization/initialization_state` | `autoware_adapi_v1_msgs/msg/LocalizationInitializationState` |
| Motion       | `/api/motion/state`                      | `autoware_adapi_v1_msgs/msg/MotionState`                     |
| MRM          | `/api/fail_safe/mrm_state`               | `autoware_adapi_v1_msgs/msg/MrmState`                        |

The color of a value tells how to read it:

| Color  | Meaning                              | Examples                                    |
| ------ | ------------------------------------ | ------------------------------------------- |
| Green  | Working as intended                  | `AUTONOMOUS`, `INITIALIZED`, MRM `NORMAL`   |
| White  | Normal, but not driving autonomously | `STOP`, `MANUAL`, `STOPPED`                 |
| Yellow | About to change                      | `-> AUTONOMOUS` in a transition, `STARTING` |
| Orange | Needs attention                      | `AUTONOMOUS (no control)`, `UNINITIALIZED`  |
| Red    | Failure or emergency                 | MRM `OPERATING: EMERGENCY STOP`             |
| Gray   | Not known                            | `-` before the first message, `UNKNOWN`     |

- **Operation** is followed by `(no control)` when Autoware has no control of the vehicle, e.g. after the driver took over. The mode is then not in effect.
- **Motion** is `STARTING` while the vehicle waits for the start to be accepted.
- **MRM** shows the behavior of the minimal risk maneuver, e.g. `OPERATING: EMERGENCY STOP`.

## Properties

| Property                   | Description                                                              |
| -------------------------- | ------------------------------------------------------------------------ |
| Anchor, Offset X, Offset Y | Corner of the 3D view the list is attached to, and the distance from it. |
| Font Size                  | Size of the text in pixels.                                              |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the text.                       |
| Rows                       | Rows that are listed. A hidden row takes no room.                        |

The overlay is as large as its text, so it covers as little of the 3D view as possible.

## Behavior

- The states of the AD API are latched, so a display that is added while Autoware runs shows them right away.
- The package does not depend on `lane_event_classifier_msgs`, so that it builds without lane_event_classifier. The message type of the driving state is loaded when the display is enabled. If it is not installed, the Driving row shows `N/A` and the Status property of the display says why.
- The overlay does not take mouse input, so the camera can still be moved over it.

## ROS interfaces

- **Subscribes** to the topics in [Rows](#rows).
- **Does not publish** topics and does not call services.

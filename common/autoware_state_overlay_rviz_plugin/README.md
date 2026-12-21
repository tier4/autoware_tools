# autoware_state_overlay_rviz_plugin

RViz2 **display plugin** that overlays a compact list of the Autoware states on the 3D view.

It shows what the Autoware State Panel, the Control Mode Display and the Driving Factor Panel show, in a fraction of their room. Buttons change the operation mode, clear the route, initialize the localization and accept the start, like the buttons of the Autoware State Panel.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`AutowareStateOverlay`**.

## Rows

Each row lists the options of a state, and the current one is lit like a selected radio button. The options do not change, so the overlay keeps its size while the states change.

| Row          | Options                           | Topic                                    |
| ------------ | --------------------------------- | ---------------------------------------- |
| Operation    | `STOP` `AUTO` `LOCAL` `REMOTE`    | `/api/operation_mode/state`              |
| Vehicle      | `AUTO` `MANUAL` `DISENG`          | `/vehicle/status/control_mode`           |
| Driving      | `FOLLOW` `CHANGE` `ABORT` `CROSS` | `/planning/driving_factor`               |
| Route        | `UNSET` `SET` `ARRIVED`           | `/api/routing/state`                     |
| Localization | `UNINIT` `INIT..` `OK`            | `/api/localization/initialization_state` |
| Motion       | `STOP` `START` `MOVE`             | `/api/motion/state`                      |
| MRM          | `NORMAL` `OPER` `DONE` `FAIL`     | `/api/fail_safe/mrm_state`               |

The color of the lit option and of the icon tells how to read it:

| Color  | Meaning                              | Examples                                  |
| ------ | ------------------------------------ | ----------------------------------------- |
| Green  | Working as intended                  | Operation `AUTO`, Localization `OK`       |
| White  | Normal, but not driving autonomously | Operation `STOP`, Vehicle `MANUAL`        |
| Yellow | About to change                      | Operation in a transition, Motion `START` |
| Orange | Needs attention                      | Vehicle `DISENG`, Localization `UNINIT`   |
| Red    | Failure or emergency                 | MRM `OPER`, Driving `ABORT`               |
| Gray   | Not known                            | Nothing lit before the first message      |

What the options cannot show is noted in place of the name of the row, in the color of the state:

- **Operation**: the lit mode is yellow while the operation mode changes to it. It is orange with `NO CTRL` while Autoware has no control of the vehicle, e.g. after the driver took over, because the mode is then not in effect.
- **Vehicle**: `AUTO` is yellow with `STEER` or `VEL` while the vehicle is autonomous in one direction only, and `DISENG` is noted `NOT READY` when the vehicle is not ready.
- **Route**: `SET` is yellow with `CHANGING` while the route is being replaced.
- **Motion**: `START` waits for the start to be accepted.
- **MRM**: the behavior of the minimal risk maneuver is noted, e.g. `E-STOP`, `C-STOP` or `PULL OVER`.
- A value that is not known to this display, e.g. one that a newer message adds, lights nothing and is noted like `? 9`.

## Clicks

Showing a state and doing something to it are kept apart: the options only show the state, and the blue buttons do something.

| Buttons                                                 | Request                                                        |
| ------------------------------------------------------- | -------------------------------------------------------------- |
| `STOP` `AUTO` `LOCAL` `REMOTE` in the row **Change to** | `/api/operation_mode/change_to_{stop,autonomous,local,remote}` |
| **CLEAR** at the end of the Route row                   | `/api/routing/clear_route`                                     |
| **INIT** at the end of the Localization row             | `/api/localization/initialize`                                 |
| **ACCEPT** at the end of the Motion row                 | `/api/motion/accept_start`                                     |

- The row **Change to** below the Operation row changes the operation mode. Each button is below the option of its mode. A button is dimmed while Autoware reports that its mode is not available, and for the current mode.
- **CLEAR** clears the route, like **Clear Route** of the Autoware State Panel. It is dimmed while the route is `UNSET`.
- **INIT** initializes the localization with GNSS, like **Initialize with GNSS** of the Autoware State Panel. It is dimmed while the localization is initializing. An initial pose cannot be given here; use the **2D Pose Estimate** tool for that.
- **ACCEPT** accepts the start, like **Accept Start** of the Autoware State Panel. It is only shown while the motion is `START`, which waits for it. That only happens where Autoware is set up to require it (`require_accept_start`).
- A dimmed button cannot be clicked. The mouse pointer becomes a hand on a button that can be clicked.
- A click counts when the mouse button is released on the button it was pressed on. A drag that starts on a button does not move the camera. Clicks and drags elsewhere, also on the rest of the overlay, move the camera as usual.
- The lit option follows the state that Autoware reports, not the click. The Status property of the display reports whether the last request was accepted.
- **Accept Clicks** hides the buttons, so that the overlay only shows the states.

**Note**: a click on `AUTO` starts autonomous driving if Autoware accepts it. Turn **Accept Clicks** off where an accidental click must be ruled out.

## Properties

| Property                   | Description                                                                                      |
| -------------------------- | ------------------------------------------------------------------------------------------------ |
| Anchor, Offset X, Offset Y | Corner of the 3D view the list is attached to, and the distance from it.                         |
| Font Size                  | Size of the text in pixels. The icons and the options follow it.                                 |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the rows.                                               |
| Show Icons                 | Show an icon in front of each row, in the color of its state.                                    |
| Accept Clicks              | Show the buttons. See [Clicks](#clicks).                                                         |
| Show Labels                | Show the name of each row. Without them the icons tell the rows apart, and the list is narrower. |
| Rows                       | Rows that are listed. A hidden row takes no room.                                                |

The overlay is no larger than its content, so it covers as little of the 3D view as possible. The options of each row are stretched to the width of the widest row. The buttons at the end of a row take their room from the options of that row, and the buttons of the operation mode are a row of their own.

## Behavior

- The states of the AD API are latched, so a display that is added while Autoware runs shows them right away.
- The package does not depend on `lane_event_classifier_msgs`, so that it builds without lane_event_classifier. The message type of the driving state is loaded when the display is enabled. If it is not installed, the Driving row lights nothing, is noted `N/A`, and the Status property of the display says why.

## ROS interfaces

- **Subscribes** to the topics in [Rows](#rows).
- **Calls** the services in [Clicks](#clicks) on a click.
- **Does not publish** topics.

# autoware_state_overlay_rviz_plugin

RViz2 **display plugin** that overlays a compact list of the Autoware states on the 3D view.

It shows what the Autoware State Panel, the Control Mode Display and the Driving Factor Panel show, in a fraction of their room. Buttons change the operation mode, clear the route, initialize the localization and accept the start, like the buttons of the Autoware State Panel.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`AutowareStateOverlay`**.

## Rows

Each row has the name of a state, which does not change, and the options of that state, of which the current one is lit like a selected radio button. The options do not change either, so the overlay keeps its size while the states change.

| Row          | Options                                | Topic                                    |
| ------------ | -------------------------------------- | ---------------------------------------- |
| Operation    | `STOP` `AUTO` `LOCAL` `REMOTE`         | `/api/operation_mode/state`              |
| Vehicle      | `AUTO` `STEER` `VEL` `MANUAL` `DISENG` | `/vehicle/status/control_mode`           |
| Driving      | `FOLLOW` `CHANGE` `ABORT` `CROSS`      | `/planning/driving_factor`               |
| Route        | `UNSET` `SET` `ARRIVED`                | `/api/routing/state`                     |
| Localization | `UNINIT` `INIT..` `OK`                 | `/api/localization/initialization_state` |
| Motion       | `STOP` `START` `MOVE`                  | `/api/motion/state`                      |
| MRM          | `NORMAL` `OPER` `DONE` `FAIL`          | `/api/fail_safe/mrm_state`               |
| MRM Behavior | `NONE` `E-STOP` `C-STOP` `PULL`        | `/api/fail_safe/mrm_state`               |

The color of the lit option and of the icon tells how good or bad the state is:

| Color  | Meaning                              | Examples                                 |
| ------ | ------------------------------------ | ---------------------------------------- |
| Green  | Working as intended                  | Operation `AUTO`, Localization `OK`      |
| White  | Normal, but not driving autonomously | Operation `STOP`, Vehicle `MANUAL`       |
| Yellow | About to change, or partly           | Operation in a transition, Vehicle `VEL` |
| Orange | Needs attention                      | Vehicle `DISENG`, Localization `UNINIT`  |
| Red    | Failure or emergency                 | MRM `OPER`, Driving `ABORT`              |
| Gray   | Not known                            | Nothing lit before the first message     |

Some states are told by the color of an option instead of an option of their own:

- **Operation**: the lit mode is yellow while the operation mode changes to it. It is orange while Autoware has no control of the vehicle, e.g. after the driver took over, because the mode is then not in effect.
- **Vehicle**: `STEER` and `VEL` are autonomous for the steering or the velocity only. `DISENG` is orange when the vehicle is disengaged, and red when it is not ready.
- **Route**: `SET` is yellow while the route is being replaced.
- **Motion**: `START` waits for the start to be accepted.
- **MRM Behavior**: `E-STOP` is an emergency stop, `C-STOP` a comfortable stop and `PULL` a pull over.
- A value that is not known to this display, e.g. one that a newer message adds, lights nothing. The Status property of the display says which value it is.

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
| Width                      | Width of the list, written as in CSS: `auto`, `400px` or `50%`. See [Width](#width).             |
| Background Alpha           | Opacity of the backdrop. `0` leaves only the rows.                                               |
| Show Icons                 | Show an icon in front of each row, in the color of its state.                                    |
| Accept Clicks              | Show the buttons. See [Clicks](#clicks).                                                         |
| Show Labels                | Show the name of each row. Without them the icons tell the rows apart, and the list is narrower. |
| Rows                       | Rows that are listed. A hidden row takes no room.                                                |

The options of each row are stretched to the width of the widest row. The buttons at the end of a row take their room from the options of that row, and the buttons of the operation mode are a row of their own.

### Width

**Width** is written like the CSS `width` property, and it means the same: it is the width of the box, and it does not change the size of the text, which follows from **Font Size** only.

| Value   | Width of the list                                                    |
| ------- | -------------------------------------------------------------------- |
| `auto`  | As wide as its content, so that it covers as little as possible.     |
| `400px` | 400 pixels. A number without a unit is taken as pixels.              |
| `50%`   | Half of the width of the 3D view. It follows the size of the window. |

- In a list that is wider than its content the options are stretched.
- The list is not narrower than its content. If the width that is set is too small, the list keeps the width that it needs, and the Status property of the display says how much that is. Reduce **Font Size** or hide rows to make it narrower.
- A value that is not a width is reported in the Status property, and the list is fitted to its content.

## Behavior

- The states of the AD API are latched, so a display that is added while Autoware runs shows them right away.
- The states of the AD API are only published when they change. A recording that is split into files has such a state only in the files in which it changed, so its row lights nothing until then. The operation mode and the MRM state are therefore also read from `/system/operation_mode/state` and `/system/fail_safe/mrm_state`, where Autoware publishes them periodically in the same types. The latest message of either topic counts. The states of the route, the localization and the motion have no such topic, so their rows light with their first change.
- The package does not depend on `lane_event_classifier_msgs`, so that it builds without lane_event_classifier. The message type of the driving state is loaded when the display is enabled. If it is not installed, the Driving row lights nothing, and the Status property of the display says why.

## ROS interfaces

- **Subscribes** to the topics in [Rows](#rows), and to `/system/operation_mode/state` and `/system/fail_safe/mrm_state`.
- **Calls** the services in [Clicks](#clicks) on a click.
- **Does not publish** topics.

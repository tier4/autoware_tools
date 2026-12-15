# autoware_line_graph_overlay_rviz_plugin

RViz2 **display plugin** that overlays a scrolling line graph of numeric topic fields, such as the ego velocity or a time to collision (TTC), on the 3D view.

## Features

- Plots any numeric field of any topic against time. The message type is resolved at runtime, so no code change or rebuild is needed to plot another message.
- Up to 8 lines per graph. Add the display several times to show several graphs.
- Drawn on top of the 3D view with an adjustable translucent backdrop, attached to a corner of the view. The overlay does not take mouse input, so the camera can still be moved over it.
- The legend shows the latest value of each line.
- All settings are stored in the RViz config.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`LineGraphOverlay`**.
3. Expand **Series 1** and choose the **Topic**, then the **Field**. Both are editable drop-down lists. The Field list shows the numeric fields received on the topic so far. A field that only exists in some messages, such as a metric that is published only while it applies, appears once it has been received. It can also be typed in directly.

A new display plots `longitudinal_velocity` of `/vehicle/status/velocity_status` by default.

### Examples

| What                                  | Topic                                  | Field                                         |
| ------------------------------------- | -------------------------------------- | --------------------------------------------- |
| Ego velocity (set Scale 3.6 for km/h) | `/vehicle/status/velocity_status`      | `longitudinal_velocity`                       |
| TTC from the planning evaluator       | `/planning/planning_evaluator/metrics` | `metric_array[name=obstacle_ttc/worst].value` |

Topic names depend on the launch configuration. Pick them from the Topic list if they differ.

## Field syntax

| Form            | Meaning                                                                  | Example                                       |
| --------------- | ------------------------------------------------------------------------ | --------------------------------------------- |
| `a.b.c`         | Nested member                                                            | `twist.twist.linear.x`                        |
| `a[2]`          | Element of an array, by index                                            | `data[2]`                                     |
| `a[key=text].b` | First element of a message array whose string member `key` equals `text` | `metric_array[name=obstacle_ttc/worst].value` |

Integers and booleans are plotted as numbers. A string is plotted if it is entirely a number, which covers messages that carry values as text, such as `tier4_metric_msgs/msg/MetricArray` and `diagnostic_msgs/msg/DiagnosticArray`.

## Properties

| Property                      | Description                                                                 |
| ----------------------------- | --------------------------------------------------------------------------- |
| Anchor, Offset X, Offset Y    | Corner of the 3D view the graph is attached to, and the distance from it.   |
| Width, Height                 | Size of the graph in pixels.                                                |
| Time Window                   | Length of the time axis in seconds.                                         |
| Auto Y Range (Y Min, Y Max)   | Fit the value axis to the visible data, or use a fixed range when disabled. |
| Background Alpha              | Opacity of the backdrop. `0` leaves only the lines, axes and labels.        |
| Line Width, Font Size         | Appearance of the lines and labels.                                         |
| Series Count                  | Number of lines.                                                            |
| Series N: Topic, Field        | Data source of the line.                                                    |
| Series N: Label, Scale, Color | Legend text (the field if empty), factor applied to the value, line color.  |

The Status property of the display reports, for each series, whether the topic is found, the field is valid and the latest message contains a number.

## Behavior

- The time axis is the ROS time at which each message was received. It follows `/clock` when RViz runs with `use_sim_time`.
- The line is broken where a message does not contain the value, for example while a metric is not published in the metric array.
- The graph is cleared when the clock goes back, for example when a rosbag is restarted.
- Topics are subscribed with best effort QoS, and subscriptions are retried every second until the topic appears.
- A display subscribes to a topic once, however many of its fields are plotted, so a message is received and deserialized once.
- Samples that fall into the same pixel column are drawn as one vertical stroke from the lowest to the highest of them. The drawing cost therefore does not grow with the topic rate, and a peak of a single sample stays visible.
- The graph is repainted when it has scrolled by one pixel, and at least every 0.1 s.

## Limitations

- The message package of the plotted topic must be sourced in the environment that starts RViz2.
- Every received message is deserialized in full, even to read a single field. Avoid plotting fields of large, high rate messages such as point clouds.
- The backdrop can look more opaque than Background Alpha when other overlay displays are loaded. Overlay displays usually register the RViz overlay system once per display, and every overlay is then drawn once more per registration.

## ROS interfaces

- **Subscribes** (user-configured): the topics set in the series, with any message type.
- **Does not publish** topics.

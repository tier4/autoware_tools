# autoware_line_graph_overlay_rviz_plugin

RViz2 **display plugin** that overlays a scrolling line graph of numeric topic fields, such as the ego velocity or a time to collision (TTC), on the 3D view.

## Features

- Plots any numeric field of any topic against time. The message type is resolved at runtime, so no code change or rebuild is needed to plot another message.
- Up to 8 lines per graph. Add the display several times to show several graphs.
- Drawn on top of the 3D view with an adjustable translucent backdrop, attached to a corner of the view. The overlay does not take mouse input, so the camera can still be moved over it.
- The legend inside the graph shows the latest value of each line, and an optional title names the graph.
- The time axis has labeled ticks, and horizontal lines can mark an upper and a lower limit.
- A second value axis on the right side lets lines of different units share a graph.
- A line can show the derivative of its field, such as the jerk for an acceleration.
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

| Property                                | Description                                                                              |
| --------------------------------------- | ---------------------------------------------------------------------------------------- |
| Title                                   | Text shown above the graph. No room is taken for it when it is empty.                    |
| Anchor, Offset X, Offset Y              | Corner of the 3D view the graph is attached to, and the distance from it.                |
| Width, Height                           | Size of the graph in pixels.                                                             |
| Time Window                             | Length of the time axis in seconds. 10 by default.                                       |
| Fix Y Min (Y Min)                       | Use a fixed lower end of the left value axis. It follows the visible data when disabled. |
| Fix Y Max (Y Max)                       | Use a fixed upper end of the left value axis. It follows the visible data when disabled. |
| Right Axis: Fix Y Min, Fix Y Max        | The same for the right value axis.                                                       |
| Upper Limit (Level, Axis, Label, Color) | Draw a horizontal line at a value that the plotted values should stay below.             |
| Lower Limit (Level, Axis, Label, Color) | Draw a horizontal line at a value that the plotted values should stay above.             |
| Background Alpha                        | Opacity of the backdrop. `0` leaves only the lines, axes and labels.                     |
| Line Width                              | Width of the lines in pixels.                                                            |
| Font Size                               | Size of the title and of the axis labels in pixels.                                      |
| Show Legend                             | Show the label and the latest value of each line inside the graph.                       |
| Show Legend: Legend Font Size           | Size of the legend and of the labels of the limit lines in pixels.                       |
| Show Legend: Legend Position            | Corner of the graph in which the legend is drawn.                                        |
| Series Count                            | Number of lines.                                                                         |
| Series N: Topic, Field                  | Data source of the line.                                                                 |
| Series N: Axis                          | Value axis that the line is plotted against, `Left` or `Right`.                          |
| Series N: Derivative (Window)           | Plot the rate of change of the field per second, by the central difference.              |
| Series N: Label, Scale, Color           | Legend text (the field if empty), factor applied to the value, line color.               |

The two ends of the value axis are fixed separately. For example, a time to collision is easier to read with only **Fix Y Min** enabled and **Y Min** set to `0`, so that the axis starts at zero and still adapts to the largest value.

**Upper Limit** and **Lower Limit** are enabled separately too, so a graph can have only one of them. An end of the value axis that is not fixed is extended to show the limit line. A limit line outside of a fixed value axis is not drawn. The label of a limit line is drawn at the end of the line that is away from the legend.

### Two value axes

Lines of different units or magnitudes, such as a velocity and a time to collision, can share a graph. Set the **Axis** of a series to `Right` to plot it against a second value axis on the right side, which has a scale of its own. The right axis is only shown while a series or a limit uses it.

- The grid belongs to the left axis. The right axis has tick marks.
- In the legend, a line of the right axis is marked with `(R)`.
- When an axis has a single line, its tick labels are drawn in the color of that line.
- The **Level** of a limit refers to the axis that is selected in its **Axis** property.

### Derivative

Enable **Derivative** of a series to plot the rate of change of its field per second instead of the field, for example the jerk for an acceleration or the acceleration for a velocity. To see both, plot the field in one series and its derivative in another one, on the other value axis.

- The time difference is taken from the stamp of the messages, `header.stamp` or `stamp`. RViz handles the messages that arrived since the last frame in one go, so the time of reception is the same for several messages and cannot be used. It is only used for messages without a stamp, for which the derivative is unreliable.
- The rate of change at a message is the central difference: the slope between a later and an earlier message, about half the **Window** away on each side. A peak of the derivative is therefore at the time of the change that causes it, not later. The line of the derivative ends half the window before the line of the field, because the rate at a message is only known once the messages after it have arrived.
- **Window** is 0.2 s by default. The difference between messages close to each other amplifies the noise and the quantization of the value, and a longer window gives a smoother line. `0` takes the rate at a message from the messages next to it.
- **Scale** is applied to the derivative.

The legend is drawn inside the graph and the title is optional, so the whole area is used for the graph when the **Title** is empty.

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

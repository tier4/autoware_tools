# autoware_image_overlay_rviz_plugin

RViz2 **display plugin** that overlays the images of a topic on the 3D view, e.g. a camera next to the scene.

## Features

- Supports `sensor_msgs/msg/Image`, `sensor_msgs/msg/CompressedImage` (JPEG, PNG) and `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` (AV1, H.264, HEVC and other codecs of libavcodec). The type is taken from the topic.
- Decodes on a thread of its own, so that RViz keeps rendering smoothly.
- Scales the images to the width of the overlay, with their aspect ratio.
- Optionally removes the lens distortion with the calibration of the camera, like image_proc.

## Usage

1. Build the workspace with this package and source it before starting RViz2.
2. In the Displays panel, select **Add** → **By display type** → **`ImageOverlay`**.
3. Choose the **Topic**. The drop-down list shows the topics of the supported types.

## Properties

| Property                   | Description                                                                                   |
| -------------------------- | --------------------------------------------------------------------------------------------- |
| Topic                      | Topic of the images.                                                                          |
| Anchor, Offset X, Offset Y | Corner of the 3D view the image is attached to, and the distance from it.                     |
| Width                      | Width of the image in pixels. The height follows the aspect ratio.                            |
| Alpha                      | Opacity of the image.                                                                         |
| Decoder                    | libavcodec decoder of an FFMPEGPacket stream, e.g. `av1_cuvid`. Empty chooses one, see below. |
| Rectify                    | Remove the lens distortion of the images. See [Rectification](#rectification).                |
| Rectify: Camera Info Topic | Topic of the calibration. Empty uses `camera_info` next to the image topic.                   |

The Status property of the display reports the type of the topic, the images per second, the time to decode an image, the decoder in use, and packets that were dropped.

## FFMPEGPacket streams

The packets of a video stream depend on each other, so every packet is decoded, even if the overlay is small. The image is then scaled to the overlay in one step with the color conversion.

- **Decoder**: the encoding of the packets chooses it, e.g. `libdav1d` for `av1` and `h264` for `h264` or `libx264`. An NVIDIA GPU decodes with `av1_cuvid`, `h264_cuvid` or `hevc_cuvid`, which takes a fraction of the CPU time.
- **Start**: a display that starts in the middle of a stream shows the first image at the next key frame.
- **Delay**: the decoder outputs each frame as soon as its packet is decoded, without waiting for later packets.
- **Falling behind**: if decoding does not keep up, the queued packets are dropped, and decoding resumes at the next key frame. The Status property reports the dropped packets.

Measured with a 2880 x 1860 AV1 stream at 10 Hz, about 160 kB a frame, on a 20-thread laptop CPU:

| Decoder              | Time to decode a frame | CPU time per frame |
| -------------------- | ---------------------- | ------------------ |
| `libdav1d` (default) | 23 ms                  | 35 ms              |
| `av1_cuvid` (GPU)    | 5 ms                   | 7 ms               |

Scaling a frame to 480 pixels takes about 2 ms more.

## Rectification

With **Rectify** enabled, the images are rectified with the `sensor_msgs/msg/CameraInfo` of the camera, as image_proc does: the distortion is removed with K and D, and the image is projected with R and P.

- The calibration is taken from **Camera Info Topic**, or from `camera_info` next to the image topic, e.g. `/sensing/camera/camera0/camera_info` for `/sensing/camera/camera0/image_raw/compressed`.
- The distortion models `plumb_bob`, `rational_polynomial` and `equidistant` are supported.
- The image is made twice as wide as the overlay, rectified, and scaled down to the overlay, so that only the pixels that are shown are remapped. This adds about 1 ms a frame to the conversion. The remapping is made again only when the calibration or the size changes.
- The calibration is scaled to the image, so an image that is smaller than the calibration, e.g. by binning, is rectified as well, if it has the same aspect ratio.
- The pixels that the camera does not see are transparent.
- The Status property reports whether the images are rectified, and why not.

## Limitations

- `sensor_msgs/msg/Image` is supported with the encodings `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8` and `mono16`.
- FFmpeg 4 decodes AV1 in software only with libdav1d or libaom, which the FFmpeg of Ubuntu 22.04 has.
- The overlay is drawn once more for each overlay display plugin that is loaded, so a translucent image looks more opaque when other overlay displays are loaded.

## ROS interfaces

- **Subscribes** to the selected topic, with best effort QoS, and to the calibration while **Rectify** is enabled.
- **Does not publish** topics.

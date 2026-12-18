// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CAMERA_INFO_TOPIC_HPP_
#define CAMERA_INFO_TOPIC_HPP_

#include <string>

namespace autoware::image_overlay_rviz_plugin
{

/// @brief Topic of the calibration of the camera of an image topic, as image_transport names it:
/// `camera_info` next to the image, e.g. `/camera/camera_info` for `/camera/image_raw` and for
/// `/camera/image_raw/compressed`.
inline std::string cameraInfoTopicFor(const std::string & image_topic)
{
  std::string topic = image_topic;
  // The topic of a transport is the topic of the image followed by the name of the transport.
  for (const std::string transport :
       {"compressed", "compressedDepth", "ffmpeg", "theora", "h264", "h265", "zstd", "draco"}) {
    const std::string suffix = "/" + transport;
    if (
      topic.size() > suffix.size() &&
      topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0) {
      topic.resize(topic.size() - suffix.size());
      break;
    }
  }
  const auto slash = topic.find_last_of('/');
  if (slash == std::string::npos) {
    return "camera_info";
  }
  return topic.substr(0, slash + 1) + "camera_info";
}

}  // namespace autoware::image_overlay_rviz_plugin

#endif  // CAMERA_INFO_TOPIC_HPP_

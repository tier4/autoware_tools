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

#include "image_overlay_display.hpp"

#include "camera_info_topic.hpp"
#include "image_conversion.hpp"
#include "rectifier.hpp"

#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

#include <ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::image_overlay_rviz_plugin
{

namespace
{
using rviz_common::properties::StatusProperty;

enum Anchor { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT };

constexpr char image_type[] = "sensor_msgs/msg/Image";
constexpr char compressed_image_type[] = "sensor_msgs/msg/CompressedImage";
constexpr char ffmpeg_packet_type[] = "ffmpeg_image_transport_msgs/msg/FFMPEGPacket";
constexpr char camera_info_type[] = "sensor_msgs/msg/CameraInfo";

constexpr auto maintenance_period = std::chrono::seconds(1);

// ffmpeg_image_transport sets AV_PKT_FLAG_KEY in the flags of a packet that holds a key frame.
constexpr uint8_t key_frame_flag = 1;

bool isSupportedType(const std::string & type)
{
  return type == image_type || type == compressed_image_type || type == ffmpeg_packet_type;
}

CameraModel toCameraModel(const sensor_msgs::msg::CameraInfo & info)
{
  // The rectifier scales the calibration to the size of the images, so binning, which makes the
  // images smaller than the calibration, needs no care here.
  CameraModel model;
  model.width = static_cast<int>(info.width);
  model.height = static_cast<int>(info.height);
  model.distortion_model = info.distortion_model;
  model.d = info.d;
  std::copy(info.k.begin(), info.k.end(), model.k.begin());
  std::copy(info.r.begin(), info.r.end(), model.r.begin());
  std::copy(info.p.begin(), info.p.end(), model.p.begin());
  return model;
}

std::string normalizeTopicName(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t");
  const std::string name = text.substr(first, last - first + 1);
  return name.front() == '/' ? name : "/" + name;
}
}  // namespace

ImageOverlayDisplay::ImageOverlayDisplay()
{
  using rviz_common::properties::BoolProperty;
  using rviz_common::properties::EditableEnumProperty;
  using rviz_common::properties::EnumProperty;
  using rviz_common::properties::FloatProperty;
  using rviz_common::properties::IntProperty;
  using rviz_common::properties::StringProperty;

  topic_property_ = new EditableEnumProperty(
    "Topic", "",
    "Topic of the images: sensor_msgs/msg/Image, sensor_msgs/msg/CompressedImage, e.g. JPEG, or "
    "ffmpeg_image_transport_msgs/msg/FFMPEGPacket, e.g. AV1 or H.264.",
    this, SLOT(updateTopic()), this);
  connect(
    topic_property_, &EditableEnumProperty::requestOptions, this,
    &ImageOverlayDisplay::fillTopicOptions);

  anchor_property_ = new EnumProperty(
    "Anchor", "Top Right", "Corner of the 3D view the image is attached to.", this,
    SLOT(updateOverlayGeometry()), this);
  anchor_property_->addOption("Top Left", TOP_LEFT);
  anchor_property_->addOption("Top Right", TOP_RIGHT);
  anchor_property_->addOption("Bottom Left", BOTTOM_LEFT);
  anchor_property_->addOption("Bottom Right", BOTTOM_RIGHT);

  offset_x_property_ = new IntProperty(
    "Offset X", 8, "Horizontal distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_x_property_->setMin(0);
  offset_y_property_ = new IntProperty(
    "Offset Y", 8, "Vertical distance from the anchor corner [px].", this,
    SLOT(updateOverlayGeometry()), this);
  offset_y_property_->setMin(0);

  width_property_ = new IntProperty(
    "Width", 480, "Width of the image [px]. The height follows the aspect ratio of the image.",
    this, SLOT(updateWidth()), this);
  width_property_->setMin(16);
  width_property_->setMax(4096);

  alpha_property_ = new FloatProperty(
    "Alpha", 1.0, "Opacity of the image. Less than 1 lets the 3D view show through.", this);
  alpha_property_->setMin(0.0);
  alpha_property_->setMax(1.0);

  decoder_property_ = new StringProperty(
    "Decoder", "",
    "libavcodec decoder for an FFMPEGPacket stream, e.g. av1_cuvid or h264_cuvid to decode on an "
    "NVIDIA GPU. Empty chooses one by the encoding of the stream, e.g. libdav1d for AV1.",
    this, SLOT(updateDecoder()), this);

  rectify_property_ = new BoolProperty(
    "Rectify", false,
    "Remove the lens distortion of the images with the calibration of the camera, like "
    "image_proc. Pixels that the camera does not see are transparent.",
    this, SLOT(updateRectification()), this);
  rectify_property_->setDisableChildrenIfFalse(true);
  camera_info_topic_property_ = new EditableEnumProperty(
    "Camera Info Topic", "",
    "Topic of the sensor_msgs/msg/CameraInfo of the camera. Empty uses camera_info next to the "
    "image topic, e.g. /camera/camera_info for /camera/image_raw/compressed.",
    rectify_property_, SLOT(updateRectification()), this);
  connect(
    camera_info_topic_property_, &EditableEnumProperty::requestOptions, this,
    &ImageOverlayDisplay::fillCameraInfoTopicOptions);
}

ImageOverlayDisplay::~ImageOverlayDisplay()
{
  unsubscribe();
  worker_.reset();
  if (overlay_) {
    overlay_->hide();
  }
}

void ImageOverlayDisplay::onInitialize()
{
  node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
  worker_ = std::make_unique<FrameWorker>();
  updateWidth();
  updateDecoder();

  // Overlays are only rendered once the overlay system is attached to the scene manager. Every
  // call attaches it again and all overlays are then drawn once more per frame, which makes
  // translucent areas more opaque. So the call is made once, and that it was made is kept by the
  // application, where the overlay displays of the other packages find it, too.
  constexpr char is_prepared_property[] = "autoware_overlay_system_prepared";
  auto * application = QCoreApplication::instance();
  if (!application || !application->property(is_prepared_property).toBool()) {
    rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
    if (application) {
      application->setProperty(is_prepared_property, true);
    }
  }

  static int instance_count = 0;
  overlay_ = std::make_shared<rviz_2d_overlay_plugins::OverlayObject>(
    "ImageOverlay" + std::to_string(instance_count++));
  // The texture has to exist before the overlay is shown for the first time, otherwise it does not
  // show. It is resized to the image when the first image is painted.
  overlay_size_ = QSize(1, 1);
  overlay_->updateTextureSize(overlay_size_.width(), overlay_size_.height());
  updateOverlayGeometry();
  overlay_->hide();
}

void ImageOverlayDisplay::onEnable()
{
  if (overlay_) {
    overlay_->show();
  }
  updateTopic();
}

void ImageOverlayDisplay::onDisable()
{
  unsubscribe();
  camera_info_subscription_.reset();
  is_camera_info_received_ = false;
  if (overlay_) {
    overlay_->hide();
  }
}

void ImageOverlayDisplay::reset()
{
  rviz_common::Display::reset();
  if (worker_) {
    worker_->reset();
  }
}

void ImageOverlayDisplay::updateTopic()
{
  unsubscribe();
  // The calibration that is derived from the image topic changes with it.
  camera_info_subscription_.reset();
  is_camera_info_received_ = false;
  if (worker_) {
    worker_->setCameraModel(std::nullopt);
  }
  topic_name_ = normalizeTopicName(topic_property_->getStdString());
  if (isEnabled()) {
    subscribe();
    subscribeCameraInfo();
    updateStatus();
  }
}

void ImageOverlayDisplay::updateRectification()
{
  camera_info_subscription_.reset();
  camera_info_topic_.clear();
  is_camera_info_received_ = false;
  if (worker_) {
    worker_->setCameraModel(std::nullopt);
  }
  if (isEnabled()) {
    subscribeCameraInfo();
    updateStatus();
  }
}

void ImageOverlayDisplay::subscribeCameraInfo()
{
  if (!node_ || !worker_ || !rectify_property_->getBool() || camera_info_subscription_) {
    return;
  }
  const std::string text = camera_info_topic_property_->getStdString();
  camera_info_topic_ = text.empty() && !topic_name_.empty() ? cameraInfoTopicFor(topic_name_)
                                                            : normalizeTopicName(text);
  if (camera_info_topic_.empty()) {
    return;
  }
  FrameWorker * worker = worker_.get();
  // The calibration is usually published with every image, or latched. Best effort and volatile
  // are compatible with both.
  camera_info_subscription_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, rclcpp::SensorDataQoS(),
    [this, worker](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
      worker->setCameraModel(toCameraModel(*msg));
      is_camera_info_received_ = true;
    });
}

void ImageOverlayDisplay::fillCameraInfoTopicOptions(
  rviz_common::properties::EditableEnumProperty * property)
{
  property->clearOptions();
  if (!node_) {
    return;
  }
  for (const auto & [name, types] : node_->get_topic_names_and_types()) {
    if (std::find(types.begin(), types.end(), camera_info_type) != types.end()) {
      property->addOptionStd(name);
    }
  }
  property->sortOptions();
}

void ImageOverlayDisplay::updateWidth()
{
  if (worker_) {
    worker_->setWidth(width_property_->getInt());
  }
}

void ImageOverlayDisplay::updateDecoder()
{
  if (worker_) {
    worker_->setDecoderName(decoder_property_->getStdString());
  }
}

void ImageOverlayDisplay::fillTopicOptions(rviz_common::properties::EditableEnumProperty * property)
{
  property->clearOptions();
  if (!node_) {
    return;
  }
  for (const auto & [name, types] : node_->get_topic_names_and_types()) {
    if (std::any_of(types.begin(), types.end(), isSupportedType)) {
      property->addOptionStd(name);
    }
  }
  property->sortOptions();
}

void ImageOverlayDisplay::subscribe()
{
  if (!node_ || !worker_ || topic_name_.empty() || subscription_) {
    return;
  }
  const auto topics = node_->get_topic_names_and_types();
  const auto topic = topics.find(topic_name_);
  if (topic == topics.end()) {
    return;  // not advertised yet
  }
  const auto type = std::find_if(topic->second.begin(), topic->second.end(), isSupportedType);
  if (type == topic->second.end()) {
    subscribe_error_ = "The type of '" + topic_name_ + "' is not supported.";
    return;
  }
  topic_type_ = *type;
  subscribe_error_.clear();

  // Best effort is compatible with both reliable and best effort publishers.
  FrameWorker * worker = worker_.get();
  try {
    if (topic_type_ == ffmpeg_packet_type) {
      using ffmpeg_image_transport_msgs::msg::FFMPEGPacket;
      // The packets of a stream depend on each other, so a few are buffered rather than lost.
      subscription_ = node_->create_subscription<FFMPEGPacket>(
        topic_name_, rclcpp::QoS(rclcpp::KeepLast(20)).best_effort(),
        [worker](FFMPEGPacket::ConstSharedPtr msg) {
          FrameWorker::Packet packet;
          packet.owner = msg;
          packet.data = msg->data.data();
          packet.size = msg->data.size();
          packet.pts = static_cast<int64_t>(msg->pts);
          packet.is_key_frame = (msg->flags & key_frame_flag) != 0;
          packet.encoding = msg->encoding;
          worker->pushPacket(std::move(packet));
        });
    } else if (topic_type_ == compressed_image_type) {
      using sensor_msgs::msg::CompressedImage;
      subscription_ = node_->create_subscription<CompressedImage>(
        topic_name_, rclcpp::SensorDataQoS(), [worker](CompressedImage::ConstSharedPtr msg) {
          worker->pushConversion([msg](const int width) {
            return decodeCompressedImage(msg->data.data(), msg->data.size(), width);
          });
        });
    } else {
      using sensor_msgs::msg::Image;
      subscription_ = node_->create_subscription<Image>(
        topic_name_, rclcpp::SensorDataQoS(), [worker](Image::ConstSharedPtr msg) {
          worker->pushConversion([msg](const int width) {
            return convertImage(
              msg->encoding, msg->width, msg->height, msg->step, msg->data.data(), msg->data.size(),
              width);
          });
        });
    }
  } catch (const std::exception & e) {
    subscribe_error_ = std::string("Cannot subscribe: ") + e.what();
  }
}

void ImageOverlayDisplay::unsubscribe()
{
  subscription_.reset();
  topic_type_.clear();
  subscribe_error_.clear();
  if (worker_) {
    worker_->reset();
  }
}

void ImageOverlayDisplay::updateStatus()
{
  if (topic_name_.empty()) {
    setStatus(StatusProperty::Warn, "Topic", "Topic is not set.");
    return;
  }
  if (!subscription_) {
    if (subscribe_error_.empty()) {
      setStatus(
        StatusProperty::Warn, "Topic",
        QString("Waiting for topic '%1'.").arg(QString::fromStdString(topic_name_)));
    } else {
      setStatus(StatusProperty::Error, "Topic", QString::fromStdString(subscribe_error_));
    }
    return;
  }
  setStatus(StatusProperty::Ok, "Topic", QString::fromStdString(topic_type_));

  // The counts are those of the last maintenance period, about a second.
  const auto status = worker_->takeStatus();
  if (!rectify_property_->getBool()) {
    deleteStatus("Rectify");
  } else if (!is_camera_info_received_) {
    setStatus(
      StatusProperty::Warn, "Rectify",
      QString("Waiting for the calibration on '%1'.")
        .arg(QString::fromStdString(camera_info_topic_)));
  } else if (!status.rectification_error.empty()) {
    setStatus(
      StatusProperty::Error, "Rectify",
      QString("The images are not rectified: %1")
        .arg(QString::fromStdString(status.rectification_error)));
  } else {
    setStatus(
      StatusProperty::Ok, "Rectify",
      QString("Rectified with the calibration on '%1'.")
        .arg(QString::fromStdString(camera_info_topic_)));
  }
  if (!status.error.empty()) {
    setStatus(StatusProperty::Error, "Image", QString::fromStdString(status.error));
  } else if (status.frame_count == 0) {
    setStatus(StatusProperty::Warn, "Image", "No image in the last second.");
  } else {
    QString text = QString("%1 images/s, %2 ms each")
                     .arg(status.frame_count)
                     .arg(status.average_processing_time, 0, 'f', 1);
    if (!status.decoder.empty()) {
      text += QString(", decoder %1").arg(QString::fromStdString(status.decoder));
    }
    setStatus(StatusProperty::Ok, "Image", text);
  }
  if (status.dropped_packet_count > 0) {
    setStatus(
      StatusProperty::Warn, "Decoding",
      QString("%1 packets dropped in the last second, because decoding did not keep up.")
        .arg(status.dropped_packet_count));
  } else {
    deleteStatus("Decoding");
  }
}

void ImageOverlayDisplay::updateOverlayGeometry()
{
  if (!overlay_) {
    return;
  }

  using rviz_2d_overlay_plugins::HorizontalAlignment;
  using rviz_2d_overlay_plugins::VerticalAlignment;

  // setPosition() uses the dimensions for right/bottom alignment, so they are set first.
  overlay_->setDimensions(overlay_->getTextureWidth(), overlay_->getTextureHeight());
  const int anchor = anchor_property_->getOptionInt();
  const bool is_right = anchor == TOP_RIGHT || anchor == BOTTOM_RIGHT;
  const bool is_bottom = anchor == BOTTOM_LEFT || anchor == BOTTOM_RIGHT;
  overlay_->setPosition(
    offset_x_property_->getInt(), offset_y_property_->getInt(),
    is_right ? HorizontalAlignment::RIGHT : HorizontalAlignment::LEFT,
    is_bottom ? VerticalAlignment::BOTTOM : VerticalAlignment::TOP);
  queueRender();
}

void ImageOverlayDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  if (!overlay_ || !worker_) {
    return;
  }

  // Topics may appear after RViz has started, so subscriptions are retried periodically.
  const auto now = std::chrono::steady_clock::now();
  if (now - last_maintenance_time_ >= maintenance_period) {
    last_maintenance_time_ = now;
    subscribe();
    subscribeCameraInfo();
    updateStatus();
  }

  auto image = worker_->takeImage();
  if (!image || image->isNull()) {
    return;
  }
  if (image->size() != overlay_size_) {
    overlay_size_ = image->size();
    overlay_->updateTextureSize(overlay_size_.width(), overlay_size_.height());
    updateOverlayGeometry();
  }
  if (!overlay_->isTextureReady()) {
    return;
  }

  // The painter must be destroyed before the pixel buffer is unlocked, hence this order.
  rviz_2d_overlay_plugins::ScopedPixelBuffer buffer = overlay_->getBuffer();
  QImage texture = buffer.getQImage(*overlay_);
  texture.fill(Qt::transparent);
  QPainter painter(&texture);
  painter.setOpacity(std::clamp(static_cast<double>(alpha_property_->getFloat()), 0.0, 1.0));
  painter.drawImage(0, 0, *image);
}

}  // namespace autoware::image_overlay_rviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::image_overlay_rviz_plugin::ImageOverlayDisplay, rviz_common::Display)

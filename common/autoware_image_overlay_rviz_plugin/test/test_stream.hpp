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
#ifndef TEST_STREAM_HPP_
#define TEST_STREAM_HPP_

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/opt.h>
}

#include <cstdint>
#include <string>
#include <vector>

namespace autoware::image_overlay_rviz_plugin::test
{

/// @brief A packet of an encoded test stream.
struct EncodedPacket
{
  std::vector<uint8_t> data;
  int64_t pts;
  bool is_key_frame;
};

/// @brief Encodes `frame_count` frames of a solid color with the given libavcodec encoder, with a
/// key frame every `gop` frames. The color changes from red to blue halfway.
/// @return No packets if the encoder is not available.
inline std::vector<EncodedPacket> encodeTestStream(
  const std::string & encoder_name, const int frame_count, const int gop, const int width = 64,
  const int height = 48)
{
  std::vector<EncodedPacket> packets;
  const AVCodec * codec = avcodec_find_encoder_by_name(encoder_name.c_str());
  if (!codec) {
    return packets;
  }
  AVCodecContext * context = avcodec_alloc_context3(codec);
  context->width = width;
  context->height = height;
  context->pix_fmt = AV_PIX_FMT_YUV420P;
  context->time_base = AVRational{1, 10};
  context->framerate = AVRational{10, 1};
  context->gop_size = gop;
  context->max_b_frames = 0;
  if (encoder_name == "libaom-av1") {
    av_opt_set(context->priv_data, "cpu-used", "8", 0);
    av_opt_set(context->priv_data, "usage", "realtime", 0);
  }
  if (encoder_name == "libx264") {
    av_opt_set(context->priv_data, "preset", "ultrafast", 0);
    av_opt_set(context->priv_data, "tune", "zerolatency", 0);
  }
  if (avcodec_open2(context, codec, nullptr) < 0) {
    avcodec_free_context(&context);
    return packets;
  }

  AVFrame * frame = av_frame_alloc();
  frame->format = context->pix_fmt;
  frame->width = width;
  frame->height = height;
  av_frame_get_buffer(frame, 0);
  AVPacket * packet = av_packet_alloc();
  const auto receive = [&]() {
    while (avcodec_receive_packet(context, packet) == 0) {
      packets.push_back(
        {std::vector<uint8_t>(packet->data, packet->data + packet->size), packet->pts,
         (packet->flags & AV_PKT_FLAG_KEY) != 0});
      av_packet_unref(packet);
    }
  };
  for (int i = 0; i < frame_count; ++i) {
    av_frame_make_writable(frame);
    // Red in the first half, blue in the second half, in the YUV of BT.601.
    const bool is_red = i < frame_count / 2;
    const uint8_t y = is_red ? 81 : 41;
    const uint8_t u = is_red ? 90 : 240;
    const uint8_t v = is_red ? 240 : 110;
    for (int row = 0; row < height; ++row) {
      std::fill_n(frame->data[0] + row * frame->linesize[0], width, y);
    }
    for (int row = 0; row < height / 2; ++row) {
      std::fill_n(frame->data[1] + row * frame->linesize[1], width / 2, u);
      std::fill_n(frame->data[2] + row * frame->linesize[2], width / 2, v);
    }
    frame->pts = i;
    avcodec_send_frame(context, frame);
    receive();
  }
  avcodec_send_frame(context, nullptr);
  receive();

  av_packet_free(&packet);
  av_frame_free(&frame);
  avcodec_free_context(&context);
  return packets;
}

}  // namespace autoware::image_overlay_rviz_plugin::test

#endif  // TEST_STREAM_HPP_

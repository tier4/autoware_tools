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
#include "ffmpeg_decoder.hpp"
#include "test_stream.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware::image_overlay_rviz_plugin::FfmpegDecoder;
using autoware::image_overlay_rviz_plugin::test::encodeTestStream;

bool isRed(const QRgb pixel)
{
  return qRed(pixel) > 180 && qGreen(pixel) < 80 && qBlue(pixel) < 80;
}

bool isBlue(const QRgb pixel)
{
  return qBlue(pixel) > 180 && qRed(pixel) < 80 && qGreen(pixel) < 80;
}
}  // namespace

TEST(FfmpegDecoder, ChoosesDecodersByEncoding)
{
  using Candidates = std::vector<std::string>;
  // FFmpeg 4 decodes AV1 in software with libdav1d or libaom, not with its own av1 decoder.
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("av1"), (Candidates{"libdav1d", "libaom-av1", "av1"}));
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("h264"), Candidates{"h264"});
  // The name of the encoder, with options.
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("libx264"), Candidates{"h264"});
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("hevc_nvenc;preset=p1"), Candidates{"hevc"});
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("libsvtav1").front(), "libdav1d");
  EXPECT_EQ(FfmpegDecoder::decoderCandidates("AV1").front(), "libdav1d");
}

TEST(FfmpegDecoder, ThrowsWithoutDecoder)
{
  EXPECT_THROW(FfmpegDecoder("not_a_codec"), std::runtime_error);
  EXPECT_THROW(FfmpegDecoder("h264", "not_a_decoder"), std::runtime_error);
}

TEST(FfmpegDecoder, DecodesStreams)
{
  for (const auto & [encoder, encoding] : std::vector<std::pair<std::string, std::string>>{
         {"libx264", "h264"}, {"libaom-av1", "av1"}}) {
    const auto packets = encodeTestStream(encoder, 10, 5);
    if (packets.empty()) {
      GTEST_SKIP() << encoder << " is not available";
    }
    FfmpegDecoder decoder(encoding);
    int frame_count = 0;
    for (std::size_t i = 0; i < packets.size(); ++i) {
      if (decoder.decode(packets[i].data.data(), packets[i].data.size(), packets[i].pts)) {
        ++frame_count;
        const auto image = decoder.latestImage(32);
        ASSERT_TRUE(image) << encoder;
        // The test stream is 64 x 48, so it is scaled to 32 x 24.
        EXPECT_EQ(image->size(), QSize(32, 24)) << encoder;
        const QRgb pixel = image->pixel(16, 12);
        EXPECT_TRUE(frame_count <= 5 ? isRed(pixel) : isBlue(pixel))
          << encoder << " frame " << frame_count << ": " << qRed(pixel) << ", " << qGreen(pixel)
          << ", " << qBlue(pixel);
      }
    }
    EXPECT_GE(frame_count, 9) << encoder;
    EXPECT_EQ(decoder.frameSize(), QSize(64, 48)) << encoder;
  }
}

TEST(FfmpegDecoder, StartsAtKeyFrame)
{
  // Like a subscriber that starts in the middle of a stream: the packets before the second key
  // frame depend on a key frame that it did not receive.
  const auto packets = encodeTestStream("libx264", 10, 5);
  if (packets.empty()) {
    GTEST_SKIP() << "libx264 is not available";
  }
  ASSERT_TRUE(packets[5].is_key_frame);
  FfmpegDecoder decoder("h264");
  int frame_count = 0;
  for (std::size_t i = 2; i < packets.size(); ++i) {
    frame_count += decoder.decode(packets[i].data.data(), packets[i].data.size(), packets[i].pts);
  }
  EXPECT_GE(frame_count, 5);
  ASSERT_TRUE(decoder.latestImage(32));
  EXPECT_TRUE(isBlue(decoder.latestImage(32)->pixel(16, 12)));
}

TEST(FfmpegDecoder, IgnoresBrokenPacket)
{
  FfmpegDecoder decoder("h264");
  const std::vector<uint8_t> garbage(100, 0x55);

  EXPECT_FALSE(decoder.decode(garbage.data(), garbage.size(), 0));
  EXPECT_FALSE(decoder.decode(nullptr, 0, 0));
  EXPECT_FALSE(decoder.latestImage(32));
  EXPECT_TRUE(decoder.frameSize().isEmpty());
}

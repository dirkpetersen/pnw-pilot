#include <sys/stat.h>
#include <unistd.h>

#include <string>
#include <vector>

#include "catch2/catch.hpp"
#include "common/util.h"
#include "system/loggerd/video_writer.h"

typedef cereal::EncodeIndex::Type EncodeType;

// loggerd can rotate before an encoder sent a keyframe, so a VideoWriter must survive a close without a header.
// On 2026-12-26 it did not: SIGSEGV in av_write_trailer on the qcamera, and no engagement for 8 minutes.
static void open_and_close(const char *filename, EncodeType codec, int audio_samples) {
  char dir[] = "/tmp/test_video_writer_XXXXXX";
  REQUIRE(mkdtemp(dir) != nullptr);
  const std::string path = std::string(dir) + "/" + filename;
  {
    VideoWriter writer(dir, filename, codec != EncodeType::FULL_H_E_V_C, 526, 330, 20, codec);
    REQUIRE(util::file_exists(path + ".lock"));
    if (audio_samples > 0) {
      std::vector<int16_t> samples(audio_samples, 1000);
      writer.write_audio((uint8_t *)samples.data(), samples.size() * sizeof(int16_t), 1000000, 16000);
    }
  }
  REQUIRE(!util::file_exists(path + ".lock"));  // a lock that stays blocks the upload of the segment
  struct stat st = {};
  REQUIRE(stat(path.c_str(), &st) == 0);
  REQUIRE(st.st_size == 0);
  REQUIRE(unlink(path.c_str()) == 0);
  REQUIRE(rmdir(dir) == 0);
}

TEST_CASE("VideoWriter closed without a packet") {
  SECTION("qcamera") { open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 0); }
  SECTION("main camera on the device") { open_and_close("fcamera.hevc", EncodeType::FULL_H_E_V_C, 0); }
  SECTION("main camera on a PC") { open_and_close("fcamera.hevc", EncodeType::BIG_BOX_LOSSLESS, 0); }
  // the AAC frame is 1024 samples: less than one frame is what the close pads and encodes
  SECTION("qcamera, part of an audio frame") { open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 100); }
  SECTION("qcamera, more than one audio frame") { open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 3000); }
}

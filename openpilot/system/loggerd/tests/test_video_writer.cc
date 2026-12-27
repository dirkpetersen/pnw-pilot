#include <sys/stat.h>
#include <unistd.h>

#include <string>
#include <vector>

#include "openpilot/common/tests/native_test.h"
#include "openpilot/common/util.h"
#include "openpilot/system/loggerd/video_writer.h"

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

int main() {
  return run_native_test([] {
    open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 0);
    open_and_close("fcamera.hevc", EncodeType::FULL_H_E_V_C, 0);      // main camera on the device
    open_and_close("fcamera.hevc", EncodeType::BIG_BOX_LOSSLESS, 0);  // main camera on a PC
    // the AAC frame is 1024 samples: less than one frame is what the close pads and encodes
    open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 100);
    open_and_close("qcamera.ts", EncodeType::QCAMERA_H264, 3000);
  });
}

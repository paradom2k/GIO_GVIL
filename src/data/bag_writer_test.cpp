// Verify a bag written by BagWriter: topics, stamps and image payloads.
// Usage: bag_writer_test <bag> <left topic> <right topic>
#include "data/bag_reader.h"

#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: bag_writer_test <bag> <left topic> <right topic>\n");
    return 1;
  }
  const std::string bag = argv[1];
  const std::string topics[2] = {argv[2], argv[3]};
  for (int side = 0; side < 2; ++side) {
    std::vector<jo::ImageFrame> frames;
    std::string error;
    if (!jo::BagReader::readImages(bag, topics[side], 0, 0, &frames, &error)) {
      std::fprintf(stderr, "%s: %s\n", topics[side].c_str(), error.c_str());
      return 1;
    }
    if (frames.empty()) {
      std::fprintf(stderr, "%s: no frames\n", topics[side].c_str());
      return 1;
    }
    const cv::Mat image = cv::imdecode(frames[0].payload, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
      std::fprintf(stderr, "%s: payload does not decode\n", topics[side].c_str());
      return 1;
    }
    double previous = -1.0;
    for (const jo::ImageFrame& frame : frames) {
      if (!(frame.time >= previous)) {
        std::fprintf(stderr, "%s: stamps not increasing\n", topics[side].c_str());
        return 1;
      }
      previous = frame.time;
    }
    std::printf("bag_writer_test: %s: %zu frame(s), first %.9f, %dx%d\n", topics[side].c_str(),
                frames.size(), frames[0].time, image.cols, image.rows);
  }
  std::printf("bag_writer_test: PASS\n");
  return 0;
}

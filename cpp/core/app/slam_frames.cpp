// Run the SLAM core on an image folder or video: the C++ twin of `python -m slam`.
//
//   slam_frames --input data/frames --fx 718.9 --fy 718.9 --cx 607.2 --cy 185.2

#include "slam/pipeline.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <set>
#include <string>

namespace fs = std::filesystem;

namespace {

[[noreturn]] void usage(const char* msg) {
  std::cerr << msg << "\nUsage: slam_frames --input PATH --fx F --fy F --cx F --cy F "
                      "[--output DIR] [--min-parallax PX] [--min-matches N]\n";
  std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
  std::map<std::string, std::string> args{
      {"--output", "output"}, {"--min-parallax", "15"}, {"--min-matches", "50"}};
  for (int i = 1; i < argc; ++i) {
    if (i + 1 >= argc) usage("Missing value for argument");
    args[argv[i]] = argv[i + 1];
    ++i;
  }
  for (const char* key : {"--input", "--fx", "--fy", "--cx", "--cy"})
    if (!args.count(key)) usage((std::string("Missing ") + key).c_str());

  const slam::Camera camera{std::stod(args["--fx"]), std::stod(args["--fy"]),
                            std::stod(args["--cx"]), std::stod(args["--cy"])};
  slam::PipelineOptions options;
  options.min_parallax = std::stod(args["--min-parallax"]);
  options.min_matches = std::stoi(args["--min-matches"]);
  slam::Pipeline pipeline(camera, options);

  int frame_count = 0;
  auto process = [&](const cv::Mat& frame) {
    const slam::Pose pose = pipeline.process(frame);
    if (frame_count++ % 50 == 0) {
      const cv::Vec3d t = slam::translation(pose);
      std::printf("frame %d: position [%.3f %.3f %.3f]\n", frame_count - 1, t[0], t[1], t[2]);
    }
  };

  const fs::path input = args["--input"];
  if (fs::is_directory(input)) {
    const std::set<std::string> exts{".png", ".jpg", ".jpeg", ".bmp"};
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(input)) {
      std::string ext = entry.path().extension().string();
      std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
      if (exts.count(ext)) paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
    for (const auto& path : paths) {
      const cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
      if (!image.empty()) process(image);
    }
  } else {
    cv::VideoCapture cap(input.string());
    if (!cap.isOpened()) usage(("Could not open input: " + input.string()).c_str());
    cv::Mat frame;
    while (cap.read(frame)) process(frame);
  }

  const fs::path out = args["--output"];
  fs::create_directories(out);
  pipeline.save_trajectory((out / "trajectory.txt").string());
  pipeline.save_map_points((out / "map_points.txt").string());
  std::printf("Processed %zu frames, %zu keyframes, %zu map points -> %s/\n",
              pipeline.trajectory().size(), pipeline.map().keyframes.size(),
              pipeline.map().points.size(), out.string().c_str());
  return 0;
}

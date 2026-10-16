// Run the SLAM core on an image folder or video: the C++ twin of `python -m slam`.
//
//   slam_frames --input data/frames --fx 718.9 --fy 718.9 --cx 607.2 --cy 185.2

#include "slam/pipeline.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

[[noreturn]] void usage(const std::string& msg) {
  std::cerr << msg << "\nUsage: slam_frames --input PATH --fx F --fy F --cx F --cy F "
                      "[--output DIR] [--min-parallax PX] [--min-matches N]\n";
  std::exit(2);
}

std::string lower(std::string s) {
  (void)std::transform(s.begin(), s.end(), s.begin(), [](char c) {
    return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  });
  return s;
}

int run(int argc, char** argv) {
  const std::vector<std::string> argv_s(argv, std::next(argv, argc));
  std::map<std::string, std::string> args{
      {"--output", "output"}, {"--min-parallax", "15"}, {"--min-matches", "50"}};
  for (std::size_t i = 1U; i < argv_s.size(); i += 2U) {
    if ((i + 1U) >= argv_s.size()) {
      usage("Missing value for argument " + argv_s[i]);
    }
    args[argv_s[i]] = argv_s[i + 1U];
  }
  for (const char* key : {"--input", "--fx", "--fy", "--cx", "--cy"}) {
    if (args.count(key) == 0U) {
      usage(std::string("Missing ") + key);
    }
  }

  const slam::Camera camera{std::stod(args["--fx"]), std::stod(args["--fy"]),
                            std::stod(args["--cx"]), std::stod(args["--cy"])};
  slam::PipelineOptions options;
  options.min_parallax = std::stod(args["--min-parallax"]);
  options.min_matches = std::stoi(args["--min-matches"]);
  slam::Pipeline pipeline(camera, options);

  std::size_t frame_count = 0U;
  std::cout << std::fixed << std::setprecision(3);
  const auto process = [&pipeline, &frame_count](const cv::Mat& frame) {
    const slam::Pose pose = pipeline.process(frame);
    if ((frame_count % 50U) == 0U) {
      const cv::Vec3d t = slam::translation(pose);
      std::cout << "frame " << frame_count << ": position [" << t[0] << ' ' << t[1] << ' '
                << t[2] << "]\n";
    }
    ++frame_count;
  };

  const fs::path input = args["--input"];
  if (fs::is_directory(input)) {
    const std::set<std::string> exts{".png", ".jpg", ".jpeg", ".bmp"};
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(input)) {
      if (exts.count(lower(entry.path().extension().string())) != 0U) {
        paths.push_back(entry.path());
      }
    }
    std::sort(paths.begin(), paths.end());
    for (const auto& path : paths) {
      const cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
      if (!image.empty()) {
        process(image);
      }
    }
  } else {
    cv::VideoCapture cap(input.string());
    if (!cap.isOpened()) {
      usage("Could not open input: " + input.string());
    }
    cv::Mat frame;
    while (cap.read(frame)) {
      process(frame);
    }
  }

  const fs::path out = args["--output"];
  (void)fs::create_directories(out);
  pipeline.save_trajectory((out / "trajectory.txt").string());
  pipeline.save_map_points((out / "map_points.txt").string());
  std::cout << "Processed " << pipeline.trajectory().size() << " frames, "
            << pipeline.map().keyframes.size() << " keyframes, " << pipeline.map().points.size()
            << " map points -> " << out.string() << "/\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  // No exception may escape main: report it and fail instead.
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << '\n';
  } catch (...) {
    std::cerr << "Error: unknown exception\n";
  }
  return 1;
}

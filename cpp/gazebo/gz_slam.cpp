// Run the C++ SLAM core against Gazebo directly over gz-transport (no ROS).
//
// Starts a Gazebo server (`gz sim -s`), drives the camera rig around the
// circle, feeds camera frames to slam::Pipeline and, at the end, scores the
// estimated trajectory against Gazebo's ground-truth rig poses
// (similarity-aligned ATE, since monocular SLAM is only correct up to scale).
//
//   gz_slam --duration 60
//   gz_slam --headless       # no display: render camera images via EGL (Linux)
//   gz_slam --no-server      # attach to an already running `gz sim`

#include "gz_bridge.hpp"
#include "slam/eval.hpp"
#include "slam/pipeline.hpp"

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

extern char** environ;

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

std::atomic<bool> g_stop{false};

[[noreturn]] void usage(const std::string& msg) {
  std::cerr << msg << "\nUsage: gz_slam [--duration S] [--speed M/S] [--radius M] "
                      "[--min-parallax PX] [--min-matches N] [--world SDF] [--output DIR] "
                      "[--headless] [--no-server]\n";
  std::exit(2);
}

double seconds_since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

// A `gz sim` server child process, stopped (with its whole process group,
// since `gz` forks the actual server) when this goes out of scope.
class GzServer {
 public:
  GzServer(const std::string& world, bool headless) {
    if (!fs::exists(world)) usage("World not found: " + world);
    std::vector<std::string> argv_s{"gz", "sim", "-s", "-r"};
    if (headless) argv_s.push_back("--headless-rendering");
    argv_s.push_back(world);
    std::vector<char*> argv;
    for (auto& a : argv_s) argv.push_back(a.data());
    argv.push_back(nullptr);

    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    const int err = posix_spawnp(&pid_, "gz", nullptr, &attr, argv.data(), environ);
    posix_spawnattr_destroy(&attr);
    if (err) throw std::runtime_error("Could not start `gz sim`: " + std::string(strerror(err)));
  }
  ~GzServer() {
    kill(-pid_, SIGINT);
    int status;
    waitpid(pid_, &status, 0);
  }
  GzServer(const GzServer&) = delete;
  GzServer& operator=(const GzServer&) = delete;

 private:
  pid_t pid_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  std::map<std::string, std::string> args{
      {"--duration", "60"},     {"--speed", "0.5"},       {"--radius", "5.0"},
      {"--min-parallax", "15"}, {"--min-matches", "50"},  {"--world", SLAM_DEFAULT_WORLD},
      {"--output", "output/gz_cpp"}};
  bool start_server = true, headless = false;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--no-server") {
      start_server = false;
    } else if (key == "--headless") {
      headless = true;
    } else if (args.count(key) && i + 1 < argc) {
      args[key] = argv[++i];
    } else {
      usage("Unknown or incomplete argument: " + key);
    }
  }
  const double duration = std::stod(args["--duration"]);
  const double speed = std::stod(args["--speed"]);
  const double radius = std::stod(args["--radius"]);
  slam::PipelineOptions options;
  options.min_parallax = std::stod(args["--min-parallax"]);
  options.min_matches = std::stoi(args["--min-matches"]);

  std::signal(SIGINT, [](int) { g_stop = true; });

  std::unique_ptr<GzServer> server;
  if (start_server) server = std::make_unique<GzServer>(args["--world"], headless);

  slam_gz::GzBridge bridge;
  std::unique_ptr<slam::Pipeline> pipeline;
  std::vector<cv::Vec3d> est, gt;

  const auto start = Clock::now();
  auto last_drive = start, last_log = start;
  while (!g_stop && seconds_since(start) < duration) {
    if (seconds_since(last_drive) > 0.1) {
      bridge.drive(speed, radius);
      last_drive = Clock::now();
    }
    if (!pipeline) {
      if (const auto camera = bridge.camera()) {
        pipeline = std::make_unique<slam::Pipeline>(*camera, options);
        std::printf("Camera intrinsics received: fx=%.2f fy=%.2f cx=%.2f cy=%.2f\n", camera->fx,
                    camera->fy, camera->cx, camera->cy);
      }
    }
    std::optional<slam_gz::Frame> frame = pipeline ? bridge.take_frame() : std::nullopt;
    if (!frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }

    est.push_back(slam::translation(pipeline->process(frame->gray)));
    gt.push_back(frame->ground_truth);
    if (seconds_since(last_log) > 5.0) {
      const cv::Vec3d& e = est.back();
      const cv::Vec3d& g = gt.back();
      std::printf("t=%5.1fs frames=%zu keyframes=%zu points=%zu est=[%.2f %.2f %.2f] "
                  "gt=[%.2f %.2f %.2f]\n",
                  seconds_since(start), pipeline->trajectory().size(),
                  pipeline->map().keyframes.size(), pipeline->map().points.size(), e[0], e[1],
                  e[2], g[0], g[1], g[2]);
      last_log = Clock::now();
    }
  }
  bridge.drive(0.0, radius);

  if (est.empty()) {
    std::cerr << "No frames processed: is Gazebo publishing /camera/image_raw?\n";
    return 1;
  }

  const fs::path out = args["--output"];
  fs::create_directories(out);
  pipeline->save_trajectory((out / "trajectory.txt").string());
  pipeline->save_map_points((out / "map_points.txt").string());
  if (std::FILE* f = std::fopen((out / "est_vs_gt.txt").string().c_str(), "w")) {
    std::fprintf(f, "# est_x est_y est_z gt_x gt_y gt_z\n");
    for (size_t i = 0; i < est.size(); ++i)
      std::fprintf(f, "%.6f %.6f %.6f %.6f %.6f %.6f\n", est[i][0], est[i][1], est[i][2],
                   gt[i][0], gt[i][1], gt[i][2]);
    std::fclose(f);
  }

  std::printf("\nProcessed %zu frames, %zu keyframes, %zu map points -> %s/\n",
              pipeline->trajectory().size(), pipeline->map().keyframes.size(),
              pipeline->map().points.size(), out.string().c_str());
  double gt_travel = 0.0;
  for (size_t i = 1; i < gt.size(); ++i) gt_travel += cv::norm(gt[i] - gt[i - 1]);
  if (pipeline->map().keyframes.size() < 3 || gt_travel < 0.5) {
    std::printf("Too little motion/keyframes to score the trajectory.\n");
    return 0;
  }
  const slam::TrajectoryError ate = slam::absolute_trajectory_error(est, gt);
  std::printf("Ground-truth distance travelled: %.2f m\n", gt_travel);
  std::printf("ATE (sim3-aligned): RMSE %.3f m, mean %.3f m, max %.3f m, scale %.3f\n", ate.rmse,
              ate.mean, ate.max, ate.alignment.s);
  return 0;
}

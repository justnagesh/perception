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

#include <spawn.h>
#include <sys/wait.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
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

extern "C" void on_sigint(int /*signal*/) { g_stop = true; }

[[noreturn]] void usage(const std::string& msg) {
  std::cerr << msg << "\nUsage: gz_slam [--duration S] [--speed M/S] [--radius M] "
                      "[--min-parallax PX] [--min-matches N] [--world SDF] [--output DIR] "
                      "[--headless] [--no-server]\n";
  std::exit(2);
}

double seconds_since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

void check_posix(int err, const char* what) {
  if (err != 0) {
    throw std::runtime_error(std::string(what) + ": " + std::strerror(err));
  }
}

// A `gz sim` server child process, stopped (with its whole process group,
// since `gz` forks the actual server) when this goes out of scope.
class GzServer {
 public:
  GzServer(const std::string& world, bool headless) {
    if (!fs::exists(world)) {
      usage("World not found: " + world);
    }
    std::vector<std::string> argv_s{"gz", "sim", "-s", "-r"};
    if (headless) {
      argv_s.emplace_back("--headless-rendering");
    }
    argv_s.push_back(world);
    std::vector<char*> spawn_argv;
    // cppcheck-suppress constVariableReference ; posix_spawn needs char*, so data() must be non-const
    for (auto& a : argv_s) {
      spawn_argv.push_back(a.data());
    }
    spawn_argv.push_back(nullptr);

    posix_spawnattr_t attr{};
    check_posix(posix_spawnattr_init(&attr), "posix_spawnattr_init");
    check_posix(posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP), "posix_spawnattr_setflags");
    check_posix(posix_spawnattr_setpgroup(&attr, 0), "posix_spawnattr_setpgroup");
    const int err = posix_spawnp(&pid_, "gz", nullptr, &attr, spawn_argv.data(), environ);
    (void)posix_spawnattr_destroy(&attr);
    check_posix(err, "Could not start `gz sim`");
  }
  ~GzServer() {
    // Best effort on shutdown: the server may already have exited.
    (void)kill(-pid_, SIGINT);
    int status = 0;
    (void)waitpid(pid_, &status, 0);
  }
  GzServer(const GzServer&) = delete;
  GzServer& operator=(const GzServer&) = delete;
  GzServer(GzServer&&) = delete;
  GzServer& operator=(GzServer&&) = delete;

 private:
  pid_t pid_{0};
};

void write_est_vs_gt(const fs::path& path, const std::vector<cv::Vec3d>& est,
                     const std::vector<cv::Vec3d>& gt) {
  std::ofstream out(path);
  out << std::fixed << std::setprecision(6) << "# est_x est_y est_z gt_x gt_y gt_z\n";
  for (std::size_t i = 0U; i < est.size(); ++i) {
    out << est[i][0] << ' ' << est[i][1] << ' ' << est[i][2] << ' ' << gt[i][0] << ' '
        << gt[i][1] << ' ' << gt[i][2] << '\n';
  }
  if (out.fail()) {
    throw std::runtime_error("Error writing " + path.string());
  }
}

std::ostream& operator<<(std::ostream& os, const cv::Vec3d& v) {
  return os << '[' << v[0] << ' ' << v[1] << ' ' << v[2] << ']';
}

int run(int argc, char** argv) {
  const std::vector<std::string> argv_s(argv, std::next(argv, argc));
  std::map<std::string, std::string> args{
      {"--duration", "60"},     {"--speed", "0.5"},      {"--radius", "5.0"},
      {"--min-parallax", "15"}, {"--min-matches", "50"}, {"--world", SLAM_DEFAULT_WORLD},
      {"--output", "output/gz_cpp"}};
  bool start_server = true;
  bool headless = false;
  for (std::size_t i = 1U; i < argv_s.size(); ++i) {
    const std::string& key = argv_s[i];
    if (key == "--no-server") {
      start_server = false;
    } else if (key == "--headless") {
      headless = true;
    } else if ((args.count(key) != 0U) && ((i + 1U) < argv_s.size())) {
      ++i;
      args[key] = argv_s[i];
    } else {
      usage("Unknown or incomplete argument: " + key);
    }
  }
  const double duration = std::stod(args["--duration"]);
  const double speed = std::stod(args["--speed"]);
  const double radius = std::stod(args["--radius"]);
  if (!(radius > 0.0)) {  // also rejects NaN
    usage("--radius must be a positive number of metres");
  }
  slam::PipelineOptions options;
  options.min_parallax = std::stod(args["--min-parallax"]);
  options.min_matches = std::stoi(args["--min-matches"]);

  if (std::signal(SIGINT, &on_sigint) == SIG_ERR) {
    std::cerr << "Could not install SIGINT handler\n";
    return 1;
  }

  std::unique_ptr<GzServer> server;
  if (start_server) {
    server = std::make_unique<GzServer>(args["--world"], headless);
  }

  slam_gz::GzBridge bridge;
  std::unique_ptr<slam::Pipeline> pipeline;
  std::vector<cv::Vec3d> est;
  std::vector<cv::Vec3d> gt;
  std::cout << std::fixed << std::setprecision(2);

  const auto start = Clock::now();
  auto last_drive = start;
  auto last_log = start;
  while ((!g_stop) && (seconds_since(start) < duration)) {
    if (seconds_since(last_drive) > 0.1) {
      bridge.drive(speed, radius);
      last_drive = Clock::now();
    }
    if (pipeline == nullptr) {
      const std::optional<slam::Camera> camera = bridge.camera();
      if (camera.has_value()) {
        pipeline = std::make_unique<slam::Pipeline>(*camera, options);
        std::cout << "Camera intrinsics received: fx=" << camera->fx << " fy=" << camera->fy
                  << " cx=" << camera->cx << " cy=" << camera->cy << '\n';
      }
    }
    const std::optional<slam_gz::Frame> frame =
        (pipeline != nullptr) ? bridge.take_frame() : std::nullopt;
    if (!frame.has_value()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }

    est.push_back(slam::translation(pipeline->process(frame->gray)));
    gt.push_back(frame->ground_truth);
    if (seconds_since(last_log) > 5.0) {
      std::cout << "t=" << std::setw(5) << std::setprecision(1) << seconds_since(start)
                << std::setprecision(2) << "s frames=" << pipeline->trajectory().size()
                << " keyframes=" << pipeline->map().keyframes.size()
                << " points=" << pipeline->map().points.size() << " est=" << est.back()
                << " gt=" << gt.back() << '\n';
      last_log = Clock::now();
    }
  }
  bridge.drive(0.0, radius);

  if (est.empty()) {
    std::cerr << "No frames processed: is Gazebo publishing /camera/image_raw?\n";
    return 1;
  }

  const fs::path out = args["--output"];
  (void)fs::create_directories(out);
  pipeline->save_trajectory((out / "trajectory.txt").string());
  pipeline->save_map_points((out / "map_points.txt").string());
  write_est_vs_gt(out / "est_vs_gt.txt", est, gt);

  std::cout << "\nProcessed " << pipeline->trajectory().size() << " frames, "
            << pipeline->map().keyframes.size() << " keyframes, " << pipeline->map().points.size()
            << " map points -> " << out.string() << "/\n";
  double gt_travel = 0.0;
  for (std::size_t i = 1U; i < gt.size(); ++i) {
    gt_travel += cv::norm(gt[i] - gt[i - 1U]);
  }
  if ((pipeline->map().keyframes.size() < 3U) || (gt_travel < 0.5)) {
    std::cout << "Too little motion/keyframes to score the trajectory.\n";
    return 0;
  }
  const slam::TrajectoryError ate = slam::absolute_trajectory_error(est, gt);
  std::cout << "Ground-truth distance travelled: " << gt_travel << " m\n"
            << std::setprecision(3) << "ATE (sim3-aligned): RMSE " << ate.rmse << " m, mean "
            << ate.mean << " m, max " << ate.max << " m, scale " << ate.alignment.s << '\n';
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

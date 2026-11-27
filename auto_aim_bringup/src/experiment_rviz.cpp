#include <QApplication>
#include <QTimer>
#include <csignal>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <rviz_common/visualizer_app.hpp>
#include <string>
#include <vector>

namespace
{
volatile std::sig_atomic_t exit_requested = 0;

void request_exit(int) { exit_requested = 1; }

class QtRosClient : public rviz_common::ros_integration::RosClientAbstraction
{
public:
  rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr init(
    int argc, char ** argv, const std::string & name, bool anonymous_name) override
  {
    auto node = RosClientAbstraction::init(argc, argv, name, anonymous_name);
    // Stop Qt callbacks before shutting down ROS and joining the RViz/TF workers.
    rclcpp::uninstall_signal_handlers();
    std::signal(SIGINT, request_exit);
    std::signal(SIGTERM, request_exit);
    return node;
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  auto logger = rclcpp::get_logger("experiment_rviz");
  rviz_common::set_logging_handlers(
    [logger](const std::string & message, const std::string &, size_t) {
      RCLCPP_DEBUG(logger, "%s", message.c_str());
    },
    [logger](const std::string & message, const std::string &, size_t) {
      RCLCPP_INFO(logger, "%s", message.c_str());
    },
    [logger](const std::string & message, const std::string &, size_t) {
      RCLCPP_WARN(logger, "%s", message.c_str());
    },
    [logger](const std::string & message, const std::string &, size_t) {
      RCLCPP_ERROR(logger, "%s", message.c_str());
    });
  // Qt parses its own command line; ROS remapping arguments belong to the ROS client.
  auto non_ros_arguments = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> qt_arguments;
  for (auto & argument : non_ros_arguments) {
    qt_arguments.push_back(&argument[0]);
  }
  qt_arguments.push_back(nullptr);
  int qt_argc = static_cast<int>(non_ros_arguments.size());
  QApplication application(qt_argc, qt_arguments.data());
  rviz_common::VisualizerApp visualizer(std::make_unique<QtRosClient>());
  visualizer.setApp(&application);
  if (!visualizer.init(argc, argv)) {
    return 1;
  }
  QTimer timer;
  QObject::connect(&timer, &QTimer::timeout, [&application]() {
    if (exit_requested) {
      application.quit();
    }
  });
  timer.start(50);
  int result = application.exec();
  // Wake ROS workers after the GUI stops, before RViz joins them in its destructor.
  rclcpp::shutdown();
  return result;
}

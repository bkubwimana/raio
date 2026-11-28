#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "native_costmap_types.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"

#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)

namespace builtin_interfaces::msg
{
struct Time {std::int32_t sec{}; std::uint32_t nanosec{};};
}

namespace raio_mppi
{
struct Header {builtin_interfaces::msg::Time stamp; std::string frame_id;};
struct Vector3 {double x{}, y{}, z{};};
struct Quaternion {double x{}, y{}, z{}, w{1.0};};
struct Pose {geometry_msgs::msg::Point position; Quaternion orientation;};
struct Twist {Vector3 linear, angular;};
struct PoseStamped {Header header; Pose pose;};
struct TwistStamped {Header header; Twist twist;};
struct Path {Header header; std::vector<PoseStamped> poses;};
}

namespace rclcpp
{
struct Logger {};
inline Logger get_logger(const char *) {return {};}
struct Parameter
{
  double value;
  double as_double() const {return value;}
};
}

namespace rclcpp_lifecycle
{
struct LifecycleNode
{
  using WeakPtr = std::weak_ptr<LifecycleNode>;
  rclcpp::Logger get_logger() const {return {};}
};
}

namespace nav2_core
{
struct ControllerException : std::runtime_error {using std::runtime_error::runtime_error;};
struct NoValidControl : ControllerException {using ControllerException::ControllerException;};
struct GoalChecker
{
  double xy_tolerance;
  void getTolerances(raio_mppi::Pose & pose, raio_mppi::Twist &) const
  {
    pose.position.x = xy_tolerance;
  }
};
}

namespace tf2
{
inline double getYaw(const raio_mppi::Quaternion & q)
{
  // The binding accepts planar poses. Keep the general quaternion expression
  // used by tf2 for the non-singular branch.
  return std::atan2(2.0 * (q.x * q.y + q.w * q.z),
    q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
}
}

namespace angles
{
inline double normalize_angle(double angle)
{
  const double result = std::fmod(angle + M_PI, 2.0 * M_PI);
  return result <= 0.0 ? result + M_PI : result - M_PI;
}

inline double shortest_angular_distance(double from, double to)
{
  return normalize_angle(to - from);
}
}

namespace nav2_costmap_2d
{
class Costmap2DROS
{
public:
  Costmap2DROS(std::string base_frame, bool track_unknown)
  : costmap_("odom", true, track_unknown), base_frame_(std::move(base_frame)) {}

  Costmap2D * getCostmap() {return costmap_.getCostmap();}
  LayeredCostmap * getLayeredCostmap() {return &costmap_;}
  const std::string & getBaseFrameID() const {return base_frame_;}
  const auto & getRobotFootprint() {return costmap_.getFootprint();}
  bool getUseRadius() const {return true;}

private:
  LayeredCostmap costmap_;
  std::string base_frame_;
};
}

namespace mppi
{
enum class ParameterType {Dynamic, Static};

struct ParametersHandler
{
  using Value = std::variant<double, bool, std::string, std::vector<std::string>>;
  std::unordered_map<std::string, Value> values;

  auto getParamGetter(const std::string & scope) const
  {
    return [this, scope](auto & output, const std::string & name, auto fallback,
                         ParameterType = ParameterType::Dynamic) {
      const auto it = values.find(scope.empty() ? name : scope + "." + name);
      if (it == values.end()) {
        output = fallback;
        return;
      }
      using Type = std::decay_t<decltype(fallback)>;
      if constexpr (std::is_arithmetic_v<Type> && !std::is_same_v<Type, bool>) {
        output = static_cast<std::decay_t<decltype(output)>>(std::get<double>(it->second));
      } else {
        output = std::get<Type>(it->second);
      }
    };
  }

  // Configuration is immutable for one native optimizer instance.
  void addPostCallback(std::function<void()>) {}
  void addDynamicParamCallback(const std::string &, std::function<void(const rclcpp::Parameter &)>) {}
};
}

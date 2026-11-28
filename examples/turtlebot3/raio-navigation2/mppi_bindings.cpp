#include <cstring>

#include "mppi_runtime.hpp"
#include "native_footprint.hpp"
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/critics/constraint_critic.hpp"
#include "nav2_mppi_controller/critics/cost_critic.hpp"
#include "nav2_mppi_controller/critics/goal_critic.hpp"
#include "nav2_mppi_controller/critics/goal_angle_critic.hpp"
#include "nav2_mppi_controller/critics/path_align_critic.hpp"
#include "nav2_mppi_controller/critics/path_follow_critic.hpp"
#include "nav2_mppi_controller/critics/path_angle_critic.hpp"
#include "nav2_mppi_controller/critics/prefer_forward_critic.hpp"

namespace raio_mppi
{
mppi::critics::CriticFunction * createCritic(const std::string & name)
{
  namespace critics = mppi::critics;
  using Factory = critics::CriticFunction * (*)();
  static const std::unordered_map<std::string, Factory> factories{
    {"ConstraintCritic", []() -> critics::CriticFunction * {return new critics::ConstraintCritic;}},
    {"CostCritic", []() -> critics::CriticFunction * {return new critics::CostCritic;}},
    {"GoalCritic", []() -> critics::CriticFunction * {return new critics::GoalCritic;}},
    {"GoalAngleCritic", []() -> critics::CriticFunction * {return new critics::GoalAngleCritic;}},
    {"PathAlignCritic", []() -> critics::CriticFunction * {return new critics::PathAlignCritic;}},
    {"PathFollowCritic", []() -> critics::CriticFunction * {return new critics::PathFollowCritic;}},
    {"PathAngleCritic", []() -> critics::CriticFunction * {return new critics::PathAngleCritic;}},
    {"PreferForwardCritic", []() -> critics::CriticFunction * {return new critics::PreferForwardCritic;}},
  };
  const auto factory = factories.find(name);
  if (factory == factories.end()) {
    throw std::invalid_argument("Unsupported MPPI critic " + name);
  }
  return factory->second();
}

struct Controller
{
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> context =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>();
  mppi::ParametersHandler params;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  mppi::Optimizer optimizer;
  nav2_core::GoalChecker goal_checker{};
  bool initialized = false;
};

Pose poseAt(const double * xyz)
{
  return {{xyz[0], xyz[1], 0.0}, {0.0, 0.0, std::sin(xyz[2] / 2), std::cos(xyz[2] / 2)}};
}

thread_local std::string last_error;

template<class Method>
int call(Method method)
{
  last_error.clear();
  try {
    method();
    return 0;
  } catch (const nav2_core::NoValidControl & error) {
    last_error = error.what();
    return 1;
  } catch (const std::exception & error) {
    last_error = error.what();
    return -1;
  }
}

template<class Value>
int setParameter(Controller * controller, const char * key, Value value)
{
  return call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI parameters are already configured");
    }
    controller->params.values.insert_or_assign(key, std::move(value));
  });
}
}

using raio_mppi::Controller;

extern "C"
{
const char * raio_mppi_error() {return raio_mppi::last_error.c_str();}

Controller * raio_mppi_create()
{
  Controller * controller = nullptr;
  raio_mppi::call([&] {controller = new Controller;});
  return controller;
}

void raio_mppi_destroy(Controller * controller) {delete controller;}

int raio_mppi_set_number(Controller * controller, const char * key, double value)
{
  return raio_mppi::setParameter(controller, key, value);
}

int raio_mppi_set_bool(Controller * controller, const char * key, bool value)
{
  return raio_mppi::setParameter(controller, key, value);
}

int raio_mppi_set_string(Controller * controller, const char * key, const char * value)
{
  return raio_mppi::setParameter(controller, key, std::string(value));
}

int raio_mppi_set_list(Controller * controller, const char * key,
  const char * const * items, std::size_t count)
{
  return raio_mppi::call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI parameters are already configured");
    }
    std::vector<std::string> values(items, items + count);
    controller->params.values.insert_or_assign(key, std::move(values));
  });
}

int raio_mppi_initialize(Controller * controller, double resolution, double robot_radius,
  double footprint_padding, double inflation_radius, double cost_scaling,
  bool track_unknown, double xy_goal_tolerance, const char * base_frame)
{
  return raio_mppi::call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI controller is already initialized");
    }
    controller->map = std::make_shared<nav2_costmap_2d::Costmap2DROS>(base_frame, track_unknown);
    auto & layered = *controller->map->getLayeredCostmap();
    auto footprint = nav2_costmap_2d::makeFootprintFromRadius(robot_radius);
    nav2_costmap_2d::padFootprint(footprint, footprint_padding);
    layered.setFootprint(footprint);
    layered.addPlugin(nav2_costmap_2d::makeInflation(
      layered, inflation_radius, cost_scaling, layered.getInscribedRadius(), false, false));
    layered.resizeMap(1, 1, resolution, 0, 0);
    controller->goal_checker.xy_tolerance = xy_goal_tolerance;
    controller->optimizer.initialize(controller->context, "FollowPath", controller->map,
      &controller->params);
    controller->initialized = true;
  });
}

int raio_mppi_step(Controller * controller, const double * robot, const double * speed,
  const double * points, std::size_t count, const double * goal,
  const unsigned char * costs, unsigned int width, unsigned int height,
  double origin_x, double origin_y, double * command)
{
  return raio_mppi::call([&] {
    if (!controller->initialized || count < 2 || width == 0 || height == 0) {
      throw std::invalid_argument("MPPI needs an initialized controller, a path and a costmap");
    }
    auto * map = controller->map->getCostmap();
    if (map->getSizeInCellsX() != width || map->getSizeInCellsY() != height ||
      map->getOriginX() != origin_x || map->getOriginY() != origin_y)
    {
      map->resizeMap(width, height, map->getResolution(), origin_x, origin_y);
    }
    std::memcpy(map->getCharMap(), costs, static_cast<std::size_t>(width) * height);
    raio_mppi::Path plan;
    plan.poses.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      plan.poses.push_back({{}, raio_mppi::poseAt(points + i * 3)});
    }
    const raio_mppi::Twist twist{{speed[0], speed[1], 0}, {0, 0, speed[2]}};
    const auto result = controller->optimizer.evalControl({{}, raio_mppi::poseAt(robot)},
      twist, plan, raio_mppi::poseAt(goal), &controller->goal_checker);
    command[0] = result.twist.linear.x;
    command[1] = result.twist.linear.y;
    command[2] = result.twist.angular.z;
  });
}
}

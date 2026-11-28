"""Prepare Nav2's MPPI optimizer sources for the native Raio transport bindings."""
from pathlib import Path
import re
import sys

source, output = map(Path, sys.argv[1:])
mppi = source / "nav2_mppi_controller"
critics = (
    "constraint", "cost", "goal", "goal_angle", "path_align", "path_follow",
    "path_angle", "prefer_forward",
)


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Expected one occurrence of {old!r}")
    return text.replace(old, new)


def write(name, text):
    path = output / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def adapt(text):
    text = re.sub(
        r'^#include ["<](?:rclcpp(?:_lifecycle)?/|geometry_msgs/|nav_msgs/|'
        r'builtin_interfaces/|tf2/|tf2_geometry_msgs/|angles/|pluginlib/|'
        r'visualization_msgs/|nav2_util/(?:node_utils|robot_utils)|'
        r'nav2_core/|nav2_costmap_2d/inflation_layer\.hpp)[^">\n]*[">]$',
        '#include "mppi_runtime.hpp"', text, flags=re.MULTILINE,
    )
    text = text.replace("nav_msgs::msg::Path", "raio_mppi::Path")
    for name in ("Pose", "Twist", "Vector3"):
        text = text.replace(f"geometry_msgs::msg::{name}", f"raio_mppi::{name}")
    return text


headers = mppi / "include" / "nav2_mppi_controller"
for path in headers.rglob("*.hpp"):
    if path.stem in ("controller", "path_handler", "trajectory_visualizer", "parameters_handler"):
        continue
    text = path.read_text()
    if path.stem == "utils":
        # The numerical code starts with toTwistStamped. The preceding helpers
        # construct messages for the ROS marker publisher.
        start = text.index("using xt::evaluation_strategy::immediate;")
        end = text.index(" * @brief Convert data into TwistStamped", start)
        text = text[:start] + "using xt::evaluation_strategy::immediate;\n\n/**\n" + text[end:]
    if path.stem == "path_angle_critic":
        text = replace_once(text, "std::string modeToStr(", "inline std::string modeToStr(")
    if path.stem == "critic_manager":
        text, count = re.subn(r'^.*std::unique_ptr<pluginlib::ClassLoader<.*\n', '', text,
                             flags=re.MULTILINE)
        if count != 1:
            raise ValueError("Expected one pluginlib loader declaration")
    write("nav2_mppi_controller/" + str(path.relative_to(headers)), adapt(text))

write("nav2_mppi_controller/tools/parameters_handler.hpp",
      '#pragma once\n#include "mppi_runtime.hpp"\n')

for name in ("optimizer.cpp", "noise_generator.cpp", "critic_manager.cpp",
             *(f"critics/{name}_critic.cpp" for name in critics)):
    text = (mppi / "src" / name).read_text()
    if name == "critic_manager.cpp":
        start = text.index("  if (!loader_)")
        end = text.index("  critics_.clear();", start)
        text = text[:start] + text[end:]
        text = replace_once(text, "loader_->createUnmanagedInstance(fullname)",
                            "raio_mppi::createCritic(name)")
        text = text.replace('namespace mppi\n', '''namespace raio_mppi
{
mppi::critics::CriticFunction * createCritic(const std::string & name);
}

namespace mppi
''', 1)
    if name == "critics/cost_critic.cpp":
        text = replace_once(text, """  const auto inflation_layer = nav2_costmap_2d::InflationLayer::getInflationLayer(
    costmap,
    inflation_layer_name_);
  if (inflation_layer != nullptr) {
    const double resolution = costmap->getCostmap()->getResolution();
    double inflation_radius = inflation_layer->getInflationRadius();""", """  const auto inflation_layer = nav2_costmap_2d::getInflationInfo(
    *costmap->getLayeredCostmap(), inflation_layer_name_);
  if (inflation_layer) {
    double inflation_radius = inflation_layer->radius;""")
        text = replace_once(text, "inflation_layer->computeCost(circum_radius / resolution)",
                            "inflation_layer->circumscribed_cost")
    if name.startswith("critics/"):
        text = text.split("#include <pluginlib/class_list_macros.hpp>")[0]
    write(name, adapt(text))

costmap = source / "nav2_costmap_2d"
header = costmap / "include/nav2_costmap_2d/footprint_collision_checker.hpp"
write("nav2_costmap_2d/" + header.name, adapt(header.read_text()))
text = (costmap / "src/footprint_collision_checker.cpp").read_text()
write("footprint_collision_checker.cpp",
      adapt(text.replace('#include "nav2_costmap_2d/footprint.hpp"', "")))
write("nav2_costmap_2d/costmap_2d_ros.hpp",
      '#pragma once\n#include "mppi_runtime.hpp"\n')

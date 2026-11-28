"""Prepare a private launch overlay for the simulator trials."""

import ast
from pathlib import Path
from shlex import quote
import shutil
import sys

from ament_index_python.packages import get_package_share_directory


def main(prefix, mode):
    upstream = Path(get_package_share_directory("nav2_bringup"))
    share = prefix / "share"
    target = share / "nav2_bringup"
    shutil.copytree(upstream, target)
    marker = share / "ament_index/resource_index/packages/nav2_bringup"
    marker.parent.mkdir(parents=True)
    marker.touch()

    simulation = target / "launch/tb3_simulation_launch.py"
    source = simulation.read_text()
    world = "    ld.add_action(world_sdf_xacro)\n"
    server = "    ld.add_action(gazebo_server)\n"
    if source.count(world) != 1 or source.count(server) != 1:
        raise ValueError("Unexpected upstream simulation launch layout")
    source = source.replace(
        "from launch.event_handlers import OnShutdown\n",
        "from launch.event_handlers import OnProcessExit, OnShutdown\n",
    )
    source = source.replace(world,
        "    ld.add_action(RegisterEventHandler(OnProcessExit(\n"
        "        target_action=world_sdf_xacro, on_exit=[gazebo_server]\n"
        "    )))\n" + world,
    ).replace(server, "")
    gui_args = "launch_arguments={'gz_args': ['-v4 -g ']}.items(),"
    if source.count(gui_args) != 1:
        raise ValueError("Unexpected upstream Gazebo GUI launch arguments")
    profile = Path(__file__).resolve().with_name("gazebo.config")
    command = f"-v4 -g --gui-config {quote(str(profile))} "
    source = source.replace(gui_args, f"launch_arguments={{'gz_args': [{command!r}]}}.items(),")
    ast.parse(source)
    simulation.write_text(source)
    if mode == "raio":
        remove_smoother(target / "launch/navigation_launch.py")


def remove_smoother(launch):
    source = launch.read_text()
    lines = source.splitlines(keepends=True)
    blocks = []
    for call in ast.walk(ast.parse(source)):
        if isinstance(call, ast.Call) and any(
            keyword.arg == "package"
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value == "nav2_velocity_smoother"
            for keyword in call.keywords
        ):
            blocks.append((call.lineno - 1, call.end_lineno))
    if len(blocks) != 2 or source.count("        'velocity_smoother',\n") != 1:
        raise ValueError("Unexpected upstream navigation launch layout")
    for start, end in sorted(blocks, reverse=True):
        del lines[start:end]
    modified = "".join(lines).replace("        'velocity_smoother',\n", "")
    ast.parse(modified)
    launch.write_text(modified)


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2])

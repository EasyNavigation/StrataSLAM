#!/usr/bin/env bash
# Installs the system packages strataslam needs on Ubuntu 24.04, or 26.04 with ROS 2 Lyrical (single
# source of truth for the install guide, the CI and scripts/check_install.sh).
#
#   scripts/install_deps.sh ros    # full system: core, simulator, ROS 2 node, messages, CLI (needs the ROS 2 apt repo;
#                                  # the distribution is $ROS_DISTRO, set by its setup.bash and its containers: jazzy
#                                  # when unset)
#   scripts/install_deps.sh core   # core + simulator only, plain Ubuntu, no ROS at all
#   scripts/install_deps.sh runtime  # only the shared libraries a core + simulator built with `core` loads (to run
#                                    # binaries built elsewhere, as the CI's Python job does)
#
# Runs apt through sudo when not root.
set -euo pipefail

mode="${1:-}"
SUDO=""
[ "$(id -u)" -eq 0 ] || SUDO="sudo"
export DEBIAN_FRONTEND=noninteractive
# A mirror that stops answering fails the download after 30 s and is retried, instead of hanging.
apt=(apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 -o Acquire::https::Timeout=30)
# Only what the build needs: the recommended packages (GTSAM's documentation, MathJax, video drivers...) made 306 MB in
# 407 packages, more than an hour on a slow mirror in the CI.
install=("${apt[@]}" install -y --no-install-recommends)

# make and ca-certificates: cmake and git only recommend them, and without the recommended packages a clean Ubuntu had
# no build tool and could not fetch small_gicp over https (the CI's runner has both installed).
common=(cmake make g++ git ca-certificates libeigen3-dev libyaml-cpp-dev libopencv-dev libpng-dev libjpeg-dev libgtest-dev libbenchmark-dev
        python3-yaml python3-numpy python3-scipy python3-pytest)

case "$mode" in
  ros)
    r="ros-${ROS_DISTRO:-jazzy}"
    $SUDO "${apt[@]}" update
    # The launch/launch_testing packages are listed together so that apt brings them to one version:
    # a newer launch_testing_ros next to an older launch_testing breaks pytest's plugin loading.
    $SUDO "${install[@]}" "${common[@]}" python3-dev pybind11-dev "$r-gtsam" "$r-rosbag2" \
      "$r-rosbag2-storage-default-plugins" "$r-launch-ros" "$r-launch-testing" \
      "$r-launch-testing-ros" "$r-launch-testing-ament-cmake" "$r-ament-cmake-pytest" \
      python3-colcon-common-extensions python3-tk  # Tk: the viewer's question when its window is closed
    ;;
  core)
    $SUDO "${apt[@]}" update
    # libgtsam-dev's CMake export needs Boost, METIS and SuiteSparse (CCOLAMD) at configure/link
    # time, and references a libCppUnitLite.a that the Ubuntu package does not ship (ADR-0007).
    $SUDO "${install[@]}" "${common[@]}" libgtsam-dev libboost-all-dev libmetis-dev libsuitesparse-dev
    lib=/usr/lib/$(uname -m)-linux-gnu/libCppUnitLite.a
    # Empty placeholder for the missing file: it is checked for existence, never linked.
    [ -e "$lib" ] || $SUDO touch "$lib"
    ;;
  runtime)
    $SUDO "${apt[@]}" update
    # What `ldd` lists for the core's and the simulator's libraries and executables, without the -dev packages:
    # 65 MB instead of `core`'s 478 MB on a clean Ubuntu (241 MB on the CI's runner), which a slow mirror took over
    # half an hour to serve.
    $SUDO "${install[@]}" libgtsam4 libboost-filesystem1.83.0 libboost-serialization1.83.0 libboost-timer1.83.0 \
      libtbb12 libyaml-cpp0.8 libopencv-core406t64 libopencv-imgproc406t64 libopencv-flann406t64 \
      libopencv-features2d406t64 libopencv-calib3d406t64
    ;;
  *)
    echo "usage: $0 ros|core|runtime" >&2
    exit 2
    ;;
esac

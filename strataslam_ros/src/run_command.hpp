// A command run to its end beside the node (ADR-0219).
#pragma once

#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <string>
#include <vector>

namespace strataslam_ros {

/// Runs `command` (found in PATH unless it is a path), with this process' environment and output,
/// until it ends: its exit status, 128 + the signal that ended it, or -errno if it could not be
/// started. In a process group of its own, so that the Ctrl+C that ends the node does not end it
/// half way, and at a lower priority than the run.
inline int run_command(const std::vector<std::string>& command) {
  if (command.empty()) return -EINVAL;
  std::vector<char*> argv;
  argv.reserve(command.size() + 1);
  for (const auto& a : command) argv.push_back(const_cast<char*>(a.c_str()));
  argv.push_back(nullptr);
  posix_spawnattr_t attributes;
  posix_spawnattr_init(&attributes);
  posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
  posix_spawnattr_setpgroup(&attributes, 0);
  pid_t pid = 0;
  const int error = posix_spawnp(&pid, argv[0], nullptr, &attributes, argv.data(), environ);
  posix_spawnattr_destroy(&attributes);
  if (error != 0) return -error;
  setpriority(PRIO_PROCESS, static_cast<id_t>(pid), 10);
  int status = 0;
  while (waitpid(pid, &status, 0) < 0)
    if (errno != EINTR) return -errno;
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

}  // namespace strataslam_ros

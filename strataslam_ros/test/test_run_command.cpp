// A command run beside the node (ADR-0219): its exit status, or why it did not start.
#include <gtest/gtest.h>
#include <signal.h>
#include <unistd.h>

#include <cerrno>
#include <fstream>
#include <string>

#include "../src/run_command.hpp"

using strataslam_ros::run_command;

TEST(RunCommand, GivesTheExitStatus) {
  EXPECT_EQ(run_command({"true"}), 0);
  EXPECT_EQ(run_command({"sh", "-c", "exit 3"}), 3);
  EXPECT_EQ(run_command({"sh", "-c", "kill -TERM $$"}), 128 + SIGTERM);
}

TEST(RunCommand, SaysWhyItDidNotStart) {
  EXPECT_EQ(run_command({"/no/such/command"}), -ENOENT);
  EXPECT_EQ(run_command({}), -EINVAL);
}

// An argument is given as it is, whatever it holds, and the node's Ctrl+C (its group) is not the
// command's.
TEST(RunCommand, InAGroupOfItsOwnWithItsArgumentsUntouched) {
  const std::string out = ::testing::TempDir() + "/strataslam run $command";
  ASSERT_EQ(run_command({"sh", "-c", "cut -d' ' -f5 /proc/self/stat > \"$1\"", "sh", out}), 0);
  int group = 0;
  std::ifstream(out) >> group;
  EXPECT_GT(group, 0);
  EXPECT_NE(group, getpgrp());
}

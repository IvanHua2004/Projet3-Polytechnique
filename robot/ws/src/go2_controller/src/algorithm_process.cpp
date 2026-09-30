#include "go2_controller/algorithm_process.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <thread>

namespace go2_controller
{

namespace
{

constexpr auto EXIT_CHECK_PERIOD = std::chrono::milliseconds(20);
constexpr int EXEC_FAILED_EXIT_CODE = 127;

std::vector<char *> to_argv(const std::vector<std::string> & command)
{
  std::vector<char *> argv;
  for (const auto & argument : command) {
    argv.push_back(const_cast<char *>(argument.c_str()));
  }
  argv.push_back(nullptr);
  return argv;
}

} 

bool AlgorithmProcess::start(const std::vector<std::string> & command)
{
  std::vector<char *> argv = to_argv(command);

  const pid_t pid = fork();
  if (pid < 0) {
    return false;
  }

  const bool is_child = pid == 0;
  if (is_child) {
    setpgid(0, 0);
    execvp(argv[0], argv.data());
    _exit(EXEC_FAILED_EXIT_CODE);
  }

  setpgid(pid, pid);
  pid_ = pid;
  return true;
}

StopOutcome AlgorithmProcess::stop(std::chrono::duration<double> grace_period)
{
  if (!is_running()) {
    return StopOutcome::EXITED_ON_SIGINT;
  }

  signal_process_group(SIGINT);

  const auto deadline = std::chrono::steady_clock::now() + grace_period;
  while (std::chrono::steady_clock::now() < deadline) {
    if (collect_if_exited()) {
      return StopOutcome::EXITED_ON_SIGINT;
    }
    std::this_thread::sleep_for(EXIT_CHECK_PERIOD);
  }

  signal_process_group(SIGKILL);
  wait_until_exited();
  return StopOutcome::KILLED;
}

bool AlgorithmProcess::exited_on_its_own()
{
  return is_running() && collect_if_exited();
}

bool AlgorithmProcess::is_running() const
{
  return pid_ > 0;
}

pid_t AlgorithmProcess::pid() const
{
  return pid_;
}

void AlgorithmProcess::signal_process_group(int signal_number) const
{
  const pid_t process_group = -pid_;
  kill(process_group, signal_number);
}

bool AlgorithmProcess::collect_if_exited()
{
  int status = 0;
  const bool still_running = waitpid(pid_, &status, WNOHANG) == 0;
  if (still_running) {
    return false;
  }
  pid_ = -1;
  return true;
}

void AlgorithmProcess::wait_until_exited()
{
  int status = 0;
  waitpid(pid_, &status, 0);
  pid_ = -1;
}

} 

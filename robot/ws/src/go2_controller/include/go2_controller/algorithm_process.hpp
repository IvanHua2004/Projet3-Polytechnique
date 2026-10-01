#pragma once

#include <sys/types.h>

#include <chrono>
#include <string>
#include <vector>

namespace go2_controller
{

enum class StopOutcome
{
  EXITED_ON_SIGINT,
  KILLED,
};

class AlgorithmProcess
{
public:
  bool start(const std::vector<std::string> & command);
  StopOutcome stop(std::chrono::duration<double> grace_period);
  bool exited_on_its_own();

  bool is_running() const;
  pid_t pid() const;

private:
  void signal_process_group(int signal_number) const;
  bool collect_if_exited();
  void wait_until_exited();

  pid_t pid_ = -1;
};

}

#pragma once

#include "actions/Action.h"

struct StopAction : Action {
  void run(Robot &robot) override;
  void end(Robot &robot) override;
  bool completed() const override;

 private:
  bool done = false;
};

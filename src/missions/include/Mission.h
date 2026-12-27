#ifndef MISSION_H_
#define MISSION_H_

#include <optional>
#include <string>
#include <vector>

namespace missions
{

struct Goal
{
    double x;
    double y;
};

struct State
{
    std::string name;
    std::optional<Goal> goal;
    std::optional<bool> liftEnabled;
    // false moves on as soon as the actuator command is sent, without waiting for /lift_done
    bool waitForLift = true;
};

struct Mission
{
    std::string name;
    std::vector<State> states;
};

}  // namespace missions

#endif

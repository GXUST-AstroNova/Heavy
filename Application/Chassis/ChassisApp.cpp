//
// Created by kZ_Yi on 2026/12/24.
//

#include "ChassisApp.h"
#include <cstdint>
#include "m3508.hpp"
#include "vofa.h"
#include "PowerLimit/PowerLimit.hpp"

#include "MecanumChassis.hpp"

namespace {
    struct Device{
        M3508   FrontLeftMotor      {&hfdcan1, static_cast<std::uint8_t>(MecanumChassis::Wheel_ID::FL)};
        M3508   FrontRightMotor     {&hfdcan1, static_cast<std::uint8_t>(MecanumChassis::Wheel_ID::FR)};
        M3508   BackLeftMotor       {&hfdcan1, static_cast<std::uint8_t>(MecanumChassis::Wheel_ID::BL)};
        M3508   BackRightMotor      {&hfdcan1, static_cast<std::uint8_t>(MecanumChassis::Wheel_ID::BR)};
        MecanumChassis Chassis      {FrontLeftMotor,
                                     BackLeftMotor,
                                     BackRightMotor,
                                     FrontRightMotor,
                                     {1, 1, 1, 1}
                                    };

    };

};

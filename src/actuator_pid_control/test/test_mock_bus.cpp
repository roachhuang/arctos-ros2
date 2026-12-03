/**
 * @file test_mock_bus.cpp
 * @brief Sanity tests for the simulated MKS-style servo used for hardware-free tuning.
 */
#include <gtest/gtest.h>

#include <cmath>

#include "actuator_pid_control/mks_protocol.hpp"
#include "actuator_pid_control/mock_bus.hpp"

using namespace actuator_pid_control;

namespace
{
/** @brief Build a single-joint mock with the given gear ratio. */
MockBus make_bus(double gear_ratio, MockDynamics d = {})
{
  JointConfig j;
  j.name = "joint1";
  j.gear_ratio = gear_ratio;
  j.max_velocity = 10.0;
  MockBus bus({j}, d);
  bus.enable();
  return bus;
}

/** @brief Run the mock for @p seconds in 2 ms steps and return the last feedback. */
JointFeedback run(MockBus & bus, double seconds)
{
  std::vector<JointFeedback> fb(1);
  for (int i = 0; i < static_cast<int>(seconds / 0.002); ++i)
  {
    bus.read(0.002, fb);
  }
  return fb[0];
}
}  // namespace

/** @brief Velocity command is reached through the 1 RPM quantization of the motor shaft. */
TEST(MockBus, VelocityTracksWithRpmQuantization)
{
  auto bus = make_bus(10.0);
  bus.write({CommandMode::kVelocity}, {1.0});  // 95.49 RPM at the motor -> 95 RPM
  const auto fb = run(bus, 0.5);
  EXPECT_NEAR(fb.velocity, 95.0 * 2.0 * M_PI / 60.0 / 10.0, 1e-6);
}

/** @brief Velocity is clamped to max_velocity. */
TEST(MockBus, VelocityIsClamped)
{
  auto bus = make_bus(1.0);
  bus.write({CommandMode::kVelocity}, {100.0});
  EXPECT_NEAR(run(bus, 0.5).velocity, 95.0 * 2.0 * M_PI / 60.0, 1e-6);  // 95.49 RPM -> 95
}

/** @brief speed_ratio < 1 leaves a steady-state velocity error for the PID to fix. */
TEST(MockBus, SpeedRatioModelsLoad)
{
  MockDynamics d;
  d.speed_ratio = 0.9;
  d.quantize = false;
  auto bus = make_bus(1.0, d);
  bus.write({CommandMode::kVelocity}, {2.0});
  EXPECT_NEAR(run(bus, 0.5).velocity, 1.8, 1e-6);
}

/** @brief The MKS acceleration byte limits the ramp rate: acc 200 -> 1 RPM per 2.8 ms. */
TEST(MockBus, AccelerationRamp)
{
  EXPECT_TRUE(std::isinf(mks::acceleration_rpm_per_s(0)));
  EXPECT_NEAR(mks::acceleration_rpm_per_s(200), 1.0 / (56 * 50e-6), 1e-9);
}

/** @brief Position mode moves to the target and stops there (within one encoder count). */
TEST(MockBus, PositionModeReachesTarget)
{
  auto bus = make_bus(5.0);
  bus.write({CommandMode::kPosition}, {1.0});
  const auto fb = run(bus, 1.0);
  EXPECT_NEAR(fb.position, 1.0, 2.0 * M_PI / 16384.0 / 5.0);
}

/** @brief NaN or no command means zero speed. */
TEST(MockBus, NaNCommandStops)
{
  auto bus = make_bus(1.0);
  bus.write({CommandMode::kVelocity}, {std::nan("")});
  const auto fb = run(bus, 0.1);
  EXPECT_DOUBLE_EQ(fb.velocity, 0.0);
  EXPECT_DOUBLE_EQ(fb.position, 0.0);
}

/** @brief A disabled (released) servo does not move. */
TEST(MockBus, ReleasedServoDoesNotMove)
{
  auto bus = make_bus(1.0);
  bus.stop(true);
  bus.write({CommandMode::kVelocity}, {1.0});
  EXPECT_DOUBLE_EQ(run(bus, 0.1).velocity, 0.0);
}

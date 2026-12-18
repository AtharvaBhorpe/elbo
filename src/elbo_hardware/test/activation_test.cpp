#include <gtest/gtest.h>

#include <algorithm>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <iterator>
#include <string>

#include <elbo_hardware/elbo_hardware.hpp>

#include "fake_bus.hpp"

namespace elbo_hardware {
namespace {

/// Two joints that may move between -1 and 1 rad. 0 rad is tick 2048.
hardware_interface::HardwareInfo robot(const std::string& port, const bool commands = true) {
  std::string urdf = "<robot name='test'><link name='l0'/>";
  std::string control = "<ros2_control name='test' type='system'><hardware><plugin>p</plugin><param name='usb_port'>" +
                        port + "</param></hardware>";
  for (const std::string i : {"1", "2"}) {
    urdf += "<link name='l" + i + "'/><joint name='joint_" + i + "' type='revolute'><parent link='l0'/><child link='l" +
            i + "'/><axis xyz='0 0 1'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>";
    control += "<joint name='joint_" + i + "'><param name='id'>" + i + "</param>" +
               (commands ? "<command_interface name='position'/>" : "") +
               "<state_interface name='position'/><state_interface name='velocity'/></joint>";
  }
  return hardware_interface::parse_control_resources_from_urdf(urdf + control + "</ros2_control></robot>").at(0);
}

CallbackReturn start(ElboHardwareInterface& driver, const hardware_interface::HardwareInfo& info) {
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = info;
  const auto result = driver.on_init(params);
  driver.export_state_interfaces();
  driver.export_command_interfaces();
  return result;
}

int torque_on_count(FakeBus& bus) {
  const auto writes = bus.writes();
  return std::count_if(writes.begin(), writes.end(), [](const auto& write) {
    return write.address == SMS_STS_TORQUE_ENABLE && write.data.at(0) == 1;
  });
}

TEST(Activation, KeepsMotorsOffUntilTheDriverIsActivated) {
  FakeBus bus({{1, 2100}, {2, 1900}});
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  EXPECT_EQ(torque_on_count(bus), 0);
}

TEST(Activation, AimsEachMotorAtItsOwnPositionBeforeTorque) {
  FakeBus bus({{1, 2100}, {2, 1900}}, /*stale_goal=*/3000);
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  ASSERT_EQ(driver.on_activate({}), CallbackReturn::SUCCESS);

  EXPECT_EQ(bus.goal(1), 2100);
  EXPECT_EQ(bus.goal(2), 1900);
  const auto writes = bus.writes();
  for (const int id : {1, 2}) {
    EXPECT_TRUE(bus.torque(id));
    const auto torque = std::find_if(writes.begin(), writes.end(), [id](const auto& write) {
      return write.id == id && write.address == SMS_STS_TORQUE_ENABLE && write.data.at(0) == 1;
    });
    const auto goal = std::find_if(writes.begin(), writes.end(), [id](const auto& write) {
      return write.id == id && write.address <= SMS_STS_GOAL_POSITION_L &&
             write.address + static_cast<int>(write.data.size()) > SMS_STS_GOAL_POSITION_H;
    });
    EXPECT_LT(std::distance(writes.begin(), goal), std::distance(writes.begin(), torque));
  }
}

TEST(Activation, FirstCommandHoldsTheMeasuredPosition) {
  FakeBus bus({{1, 2100}, {2, 1900}});
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  ASSERT_EQ(driver.on_activate({}), CallbackReturn::SUCCESS);
  ASSERT_EQ(driver.write(rclcpp::Time{}, rclcpp::Duration::from_seconds(0)), hardware_interface::return_type::OK);
  ASSERT_EQ(driver.read(rclcpp::Time{}, rclcpp::Duration::from_seconds(0)), hardware_interface::return_type::OK);
  EXPECT_NEAR(bus.goal(1), 2100, 1);
  EXPECT_NEAR(bus.goal(2), 1900, 1);
}

TEST(Activation, AFailedPositionReadLeavesTheMotorsOff) {
  FakeBus bus({{1, 2100}, {2, 1900}});
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  bus.drop_position_reads = true;
  EXPECT_EQ(driver.on_activate({}), CallbackReturn::ERROR);
  EXPECT_EQ(torque_on_count(bus), 0);
}

TEST(Activation, AJointOutsideItsLimitsLeavesTheMotorsOff) {
  FakeBus bus({{1, 2100}, {2, 2048 + 660}});  // joint_2 is at 1.012 rad
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  EXPECT_EQ(driver.on_activate({}), CallbackReturn::ERROR);
  EXPECT_EQ(torque_on_count(bus), 0);
}

TEST(Activation, AMotorThatStopsAnsweringTurnsTheOthersOffAgain) {
  FakeBus bus({{1, 2100}, {2, 1900}});
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port())), CallbackReturn::SUCCESS);
  bus.deaf_id = 2;
  EXPECT_EQ(driver.on_activate({}), CallbackReturn::ERROR);
  usleep(50'000);  // the last command has no reply to wait for
  EXPECT_FALSE(bus.torque(1));
  EXPECT_FALSE(bus.torque(2));
}

TEST(Activation, ReadOnlyWorksOutsideTheLimitsAndNeverPowersAMotor) {
  FakeBus bus({{1, 100}, {2, 4000}}, /*stale_goal=*/3000);
  ElboHardwareInterface driver;
  ASSERT_EQ(start(driver, robot(bus.port(), /*commands=*/false)), CallbackReturn::SUCCESS);
  EXPECT_EQ(driver.on_activate({}), CallbackReturn::SUCCESS);
  EXPECT_EQ(torque_on_count(bus), 0);
  EXPECT_EQ(bus.goal(1), 3000);
}

}  // namespace
}  // namespace elbo_hardware

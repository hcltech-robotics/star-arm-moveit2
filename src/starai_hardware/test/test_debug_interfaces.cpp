// The observation interfaces (#345 in hcltech-robotics/manipulation_ws): exported only when
// declared, and a joint without them exports exactly what it did before. No bus is opened:
// on_init only parses the hardware description.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "starai_hardware/fashionstar_system.hpp"

namespace
{
const std::vector<std::string> kBase = {"position", "velocity", "current", "temperature"};
const std::vector<std::string> kDebug = {
  "servo_setpoint", "servo_goal", "servo_speed", "servo_sent", "servo_trim", "servo_measured"};

hardware_interface::ComponentInfo joint(const std::string & name, int id, bool debug)
{
  hardware_interface::ComponentInfo j;
  j.name = name;
  j.type = "joint";
  j.parameters["id"] = std::to_string(id);
  j.parameters["scale"] = "0.017453292519943295";
  j.parameters["offset_deg"] = "0";
  hardware_interface::InterfaceInfo pos_cmd;
  pos_cmd.name = "position";
  pos_cmd.min = "-1.5";
  pos_cmd.max = "1.5";
  hardware_interface::InterfaceInfo vel_cmd;
  vel_cmd.name = "velocity";
  j.command_interfaces = {pos_cmd, vel_cmd};
  std::vector<std::string> states = kBase;
  if (debug) {
    states.insert(states.end(), kDebug.begin(), kDebug.end());
  }
  for (const auto & s : states) {
    hardware_interface::InterfaceInfo si;
    si.name = s;
    j.state_interfaces.push_back(si);
  }
  return j;
}

hardware_interface::HardwareInfo info(bool debug)
{
  hardware_interface::HardwareInfo hw;
  hw.name = "test_arm";
  hw.type = "system";
  hw.hardware_plugin_name = "starai_hardware/FashionStarSystem";
  hw.hardware_parameters["port"] = "/dev/null";
  hw.hardware_parameters["baudrate"] = "1000000";
  hw.joints = {joint("joint1", 0, debug), joint("joint2", 1, false)};
  return hw;
}

std::vector<std::string> exported(bool debug)
{
  starai_hardware::FashionStarSystem sys;
#if STARAI_HW_HAS_INTERFACE_PARAMS
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = info(debug);
  EXPECT_EQ(sys.on_init(params), starai_hardware::FashionStarSystem::CallbackReturn::SUCCESS);
#else
  EXPECT_EQ(sys.on_init(info(debug)), starai_hardware::FashionStarSystem::CallbackReturn::SUCCESS);
#endif
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto states = sys.export_state_interfaces();
#pragma GCC diagnostic pop
  std::vector<std::string> names;
  for (const auto & s : states) {
    names.push_back(s.get_name());
  }
  return names;
}

std::vector<std::string> prefixed(const std::string & joint, const std::vector<std::string> & ifs)
{
  std::vector<std::string> out;
  for (const auto & i : ifs) {
    out.push_back(joint + "/" + i);
  }
  return out;
}
}  // namespace

TEST(DebugInterfaces, NotDeclaredExportsExactlyTheDiagnosticsOfBefore)
{
  std::vector<std::string> want = prefixed("joint1", kBase);
  const auto j2 = prefixed("joint2", kBase);
  want.insert(want.end(), j2.begin(), j2.end());
  EXPECT_EQ(exported(false), want);
}

TEST(DebugInterfaces, DeclaredOnAJointExportsThemThereOnly)
{
  const auto names = exported(true);
  for (const auto & n : prefixed("joint1", kDebug)) {
    EXPECT_NE(std::find(names.begin(), names.end(), n), names.end()) << n;
  }
  for (const auto & n : prefixed("joint2", kDebug)) {
    EXPECT_EQ(std::find(names.begin(), names.end(), n), names.end()) << n;
  }
  EXPECT_EQ(names.size(), 2 * kBase.size() + kDebug.size());
}

TEST(DebugInterfaces, AnUnknownStateInterfaceIsStillRefused)
{
  starai_hardware::FashionStarSystem sys;
  auto hw = info(false);
  hardware_interface::InterfaceInfo bogus;
  bogus.name = "servo_bogus";
  hw.joints[0].state_interfaces.push_back(bogus);
#if STARAI_HW_HAS_INTERFACE_PARAMS
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hw;
  EXPECT_EQ(sys.on_init(params), starai_hardware::FashionStarSystem::CallbackReturn::ERROR);
#else
  EXPECT_EQ(sys.on_init(hw), starai_hardware::FashionStarSystem::CallbackReturn::ERROR);
#endif
}

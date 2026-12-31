#include "huayan_ros2_control/impedance.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace huayan_ros2_control
{
namespace
{
using HardwareParameters = std::unordered_map<std::string, std::string>;

constexpr JointArray kJointKpDefaults {20, 20, 20, 20, 20, 20, 20};
constexpr JointArray kJointKdDefaults {5, 5, 5, 5, 5, 5, 5};
constexpr CartesianArray kCartesianKpDefaults {2500, 2500, 2500, 20, 20, 20};
constexpr CartesianArray kCartesianKdDefaults {100, 100, 100, 5, 5, 5};
constexpr JointArray kNullspaceKpDefaults {2, 2, 2, 2, 2, 2, 2};
constexpr JointArray kNullspaceKdDefaults {1, 1, 1, 1, 1, 1, 1};
constexpr std::array<int, 12> kJointLabels {1, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1};
constexpr std::array<int, 12> kCartesianLabels {1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1};

std::string trim(std::string text)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {return {};}
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

std::string lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return text;
}

std::string parameterValue(const HardwareParameters & parameters, const char * key)
{
  const auto it = parameters.find(key);
  return it == parameters.end() ? std::string{} : trim(it->second);
}

std::vector<std::string> splitList(const std::string & text)
{
  std::vector<std::string> tokens;
  std::string token;
  std::istringstream stream(text);
  while (std::getline(stream, token, ',')) {tokens.push_back(trim(token));}
  if (!text.empty() && text.back() == ',') {tokens.emplace_back();}
  return tokens;
}

bool parseNumber(const std::string & text, double & value)
{
  const auto token = trim(text);
  if (token.empty()) {return false;}
  std::istringstream stream(token);
  stream.imbue(std::locale::classic());
  if (!(stream >> value)) {return false;}
  stream >> std::ws;
  return stream.eof() && std::isfinite(value);
}

bool parseInteger(const std::string & text, int & value)
{
  const auto token = trim(text);
  if (token.empty()) {return false;}
  std::istringstream stream(token);
  stream.imbue(std::locale::classic());
  if (!(stream >> value)) {return false;}
  stream >> std::ws;
  return stream.eof();
}

bool parseBool(const std::string & text, bool & value)
{
  const auto token = lower(trim(text));
  if (token == "true" || token == "1" || token == "yes" || token == "on") {
    value = true;
    return true;
  }
  if (token == "false" || token == "0" || token == "no" || token == "off") {
    value = false;
    return true;
  }
  return false;
}

template<std::size_t N>
bool parseGainArray(
  const HardwareParameters & parameters, const char * key,
  const std::vector<unsigned> & arms, const std::array<double, N> & defaults,
  std::array<std::array<double, N>, constants::kArmCount> & output, double max_value,
  std::string & error)
{
  for (auto & gains : output) {gains = defaults;}
  const auto text = parameterValue(parameters, key);
  if (text.empty()) {return true;}

  const auto tokens = splitList(text);
  const std::size_t broadcast = N;
  const std::size_t per_arm = N * arms.size();
  if (tokens.size() != broadcast && tokens.size() != per_arm) {
    std::ostringstream message;
    message << key << " needs " << broadcast << " values for all controlled arms";
    if (per_arm != broadcast) {message << " or " << per_arm << " values (left,right)";}
    message << "; got " << tokens.size();
    error = message.str();
    return false;
  }

  std::vector<double> values;
  values.reserve(tokens.size());
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    double value = 0;
    if (!parseNumber(tokens[i], value)) {
      error = std::string(key) + " contains a non-finite or invalid value at item " +
        std::to_string(i + 1);
      return false;
    }
    if (value < 0.0 || value > max_value) {
      error = std::string(key) + " value " + tokens[i] + " is outside [0, " +
        std::to_string(max_value) + "]";
      return false;
    }
    values.push_back(value);
  }

  const std::size_t arms_in_list = tokens.size() / N;
  for (std::size_t i = 0; i < arms.size(); ++i) {
    const std::size_t slot = arms_in_list == 1 ? 0 : i;
    std::array<double, N> gains {};
    for (std::size_t k = 0; k < N; ++k) {gains[k] = values[slot * N + k];}
    if (arms[i] < constants::kArmCount) {output[arms[i]] = gains;}
  }
  return true;
}

std::string formatNumber(double value)
{
  if (std::abs(value) < 0.5e-9) {value = 0.0;}
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::fixed << std::setprecision(6) << value;
  std::string text = stream.str();
  text.erase(text.find_last_not_of('0') + 1);
  if (!text.empty() && text.back() == '.') {text.pop_back();}
  return text.empty() || text == "-0" ? "0" : text;
}

std::string commandList(const double * values, std::size_t count)
{
  std::string text;
  for (std::size_t i = 0; i < count; ++i) {
    text += ',';
    text += formatNumber(values[i]);
  }
  return text;
}

std::vector<std::string> buildStartCommands(
  const ArmControlConfig & config, unsigned arm, const JointArray & current_rad)
{
  std::vector<std::string> commands;
  const int mode = config.mode == ArmControlMode::JointImpedance ? 2 : 3;
  const auto arm_text = std::to_string(arm);
  commands.push_back("StopJointForceControlMode," + arm_text + ",;");
  commands.push_back(
    "SetImpControlMode," + arm_text + "," + std::to_string(mode) + "," +
    std::to_string(config.application) + ",;");

  const auto & labels = mode == 2 ? kJointLabels : kCartesianLabels;
  for (std::size_t label = 1; label <= labels.size(); ++label) {
    if (mode == 3 && label == 10) {continue;}
    commands.push_back(
      "SetImpControlLabel," + arm_text + "," + std::to_string(label) + "," +
      (labels[label - 1] ? "1" : "0") + ",;");
  }

  std::string parameters = "SetImpControlParams," + arm_text + "," + std::to_string(mode);
  if (mode == 2) {
    parameters += commandList(config.joint_kp[arm].data(), config.joint_kp[arm].size());
    parameters += commandList(config.joint_kd[arm].data(), config.joint_kd[arm].size());
  } else {
    parameters += commandList(
      config.cartesian_kp[arm].data(), config.cartesian_kp[arm].size());
    parameters += commandList(
      config.cartesian_kd[arm].data(), config.cartesian_kd[arm].size());
  }
  parameters += ",;";
  commands.push_back(parameters);

  if (mode == 2) {
    commands.push_back("SetJointImpFixedPosFromActual," + arm_text + ",;");
  } else {
    std::string nullspace = "SetNullSpaceImpParams," + arm_text + "," +
      (config.nullspace_enabled ? "1" : "0");
    for (const double angle : current_rad) {
      nullspace += ',';
      nullspace += formatNumber(angle / constants::kDegToRad);
    }
    nullspace += commandList(
      config.nullspace_kp[arm].data(), config.nullspace_kp[arm].size());
    nullspace += commandList(
      config.nullspace_kd[arm].data(), config.nullspace_kd[arm].size());
    nullspace += ",;";
    commands.push_back(nullspace);
    commands.push_back(
      "SetImpControlLabel," + arm_text + ",10," +
      std::string(config.nullspace_enabled ? "1" : "0") + ",;");
  }

  commands.push_back("StartJointForceControlMode," + arm_text + ",;");
  return commands;
}

}  // namespace

const char * armControlModeName(ArmControlMode mode) noexcept
{
  switch (mode) {
    case ArmControlMode::Position: return "POSITION";
    case ArmControlMode::JointImpedance: return "JOINT_IMPEDANCE";
    case ArmControlMode::CartImpedance: return "CART_IMPEDANCE";
  }
  return "POSITION";
}

bool parseArmControlConfig(
  const HardwareParameters & parameters, const std::vector<unsigned> & arms,
  ArmControlConfig & config, std::string & error)
{
  config = ArmControlConfig {};
  error.clear();
  const auto mode = lower(parameterValue(parameters, "arm_ctrl_mode"));
  if (mode.empty() || mode == "position") {return true;}
  if (mode == "joint_impedance") {
    config.mode = ArmControlMode::JointImpedance;
  } else if (mode == "cart_impedance") {
    config.mode = ArmControlMode::CartImpedance;
  } else {
    error = "arm_ctrl_mode must be POSITION, JOINT_IMPEDANCE or CART_IMPEDANCE";
    return false;
  }

  const auto app_text = parameterValue(parameters, "impedance_app");
  int app = 0;
  if (!app_text.empty() && !parseInteger(app_text, app)) {
    error = "impedance_app must be an integer";
    return false;
  }
  if (config.mode == ArmControlMode::JointImpedance) {
    if (app == 0) {app = 2002;}
    if (app != 2002) {
      error = "joint impedance supports application 2002 only";
      return false;
    }
    if (!parseGainArray(
        parameters, "joint_kp", arms, kJointKpDefaults, config.joint_kp,
        std::numeric_limits<double>::infinity(), error) ||
      !parseGainArray(
        parameters, "joint_kd", arms, kJointKdDefaults, config.joint_kd,
        std::numeric_limits<double>::infinity(), error))
    {
      return false;
    }
  } else {
    if (app == 0) {app = 3003;}
    if (app != 3001 && app != 3002 && app != 3003) {
      error = "cartesian impedance supports applications 3001, 3002 and 3003 only";
      return false;
    }
    if (!parseGainArray(
        parameters, "cartesian_kp", arms, kCartesianKpDefaults, config.cartesian_kp,
        7000.0, error) ||
      !parseGainArray(
        parameters, "cartesian_kd", arms, kCartesianKdDefaults, config.cartesian_kd,
        300.0, error) ||
      !parseGainArray(
        parameters, "nullspace_kp", arms, kNullspaceKpDefaults, config.nullspace_kp,
        std::numeric_limits<double>::infinity(), error) ||
      !parseGainArray(
        parameters, "nullspace_kd", arms, kNullspaceKdDefaults, config.nullspace_kd,
        std::numeric_limits<double>::infinity(), error))
    {
      return false;
    }
    const auto nullspace = parameterValue(parameters, "nullspace_enabled");
    if (!nullspace.empty() && !parseBool(nullspace, config.nullspace_enabled)) {
      error = "nullspace_enabled must be true or false";
      return false;
    }
  }
  config.application = app;
  return true;
}

bool ImpedanceClient::start(
  const std::string & host, std::uint16_t port, const ArmControlConfig & config,
  const std::vector<unsigned> & arms,
  const std::array<JointArray, constants::kArmCount> & current_rad,
  std::string & error)
{
  error.clear();
  started_.fill(false);
  if (config.mode == ArmControlMode::Position) {return true;}
  if (arms.empty()) {
    error = "no arm selected for impedance mode";
    return false;
  }
  for (const auto arm : arms) {
    if (arm >= constants::kArmCount) {
      error = "invalid arm id " + std::to_string(arm);
      return false;
    }
  }
  if (!raw_if_.connect(host, port, constants::kRawIfTimeout, error)) {return false;}

  for (const auto arm : arms) {
    for (const auto & command : buildStartCommands(config, arm, current_rad[arm])) {
      std::string reply;
      std::string command_error;
      if (!raw_if_.execute(command, reply, constants::kRawIfTimeout, command_error)) {
        error = "arm " + std::to_string(arm) + ": " + command + " -> " + command_error;
        std::string cleanup_error;
        if (!stopStarted(cleanup_error) && !cleanup_error.empty()) {
          error += "; cleanup: " + cleanup_error;
        }
        raw_if_.close();
        return false;
      }
    }
    started_[arm] = true;
  }
  return true;
}

bool ImpedanceClient::stopStarted(std::string & error)
{
  error.clear();
  bool ok = true;
  for (std::size_t arm = 0; arm < started_.size(); ++arm) {
    if (!started_[arm]) {continue;}
    std::string reply;
    std::string command_error;
    const std::string command = "StopJointForceControlMode," +
      std::to_string(arm) + ",;";
    if (raw_if_.execute(command, reply, constants::kRawIfTimeout, command_error))
    {
      started_[arm] = false;
    } else {
      if (ok) {error = command_error;}
      ok = false;
      started_[arm] = false;
    }
  }
  return ok;
}

bool ImpedanceClient::stop(std::string & error)
{
  const bool stopped = stopStarted(error);
  raw_if_.close();
  return stopped;
}
}  // namespace huayan_ros2_control

// Lite1 JSON-line bridge to the externally built GHand C++ SDK 3.1.0.
// status/open/grasp/stop/quit only; no automatic fault clear or reconnect.
// --describe is offline. A status-only session exits without sending Stop.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <nlohmann/json.hpp>
#include "ghand/ghand.h"
#include "ghand/logging.h"

static_assert(GHAND_VERSION_MAJOR == 3 && GHAND_VERSION_MINOR == 1 && GHAND_VERSION_PATCH == 0,
              "This bridge requires SDK 3.1.0 headers");
using json = nlohmann::json;
using namespace ghand;
struct JointSpec { const char* name; JointId id; double max; };
const JointSpec active[] = {
    {"THUMB_TMC_FE", JointId::THUMB_TMC_FE, 50},
    {"THUMB_TMC_AA", JointId::THUMB_TMC_AA, 90},
    {"FF_MCP", JointId::FF_MCP, 100}, {"MF_MCP", JointId::MF_MCP, 100},
    {"RF_MCP", JointId::RF_MCP, 100}, {"LF_MCP", JointId::LF_MCP, 100}};
long long now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
void require(const Result& result) {
  if (!result) throw std::runtime_error(result.message);
}
int percentage(const json& value, bool signed_value) {
  if (!value.is_number_integer()) throw std::runtime_error("Current/velocity must be integer percentages");
  const auto n = value.get<long long>();
  if (n == 0 || n > 100 || n < (signed_value ? -100 : 1))
    throw std::runtime_error("Set nonzero current/velocity percentages within range before motion");
  return static_cast<int>(n);
}
std::vector<JointCommand> build_commands(const json& request, bool grasp) {
  const auto& angles = request.at("open_angles_deg");
  if (!angles.is_object() || angles.size() != 6) throw std::runtime_error("Expected six pregrasp angles");
  if (grasp && (!request.at("grasp_currents_pct").is_object() || request.at("grasp_currents_pct").size() != 5))
    throw std::runtime_error("Expected five flexion currents");
  const int velocity = percentage(request.at("hand_velocity"), false);
  // POSITION uses a current limit; CURRENT flexors override it with signed targets.
  const int limit = percentage(request.at("hand_current"), false);
  std::vector<JointCommand> commands;
  for (const auto& spec : active) {
    if (!angles.at(spec.name).is_number()) throw std::runtime_error("Angle must be numeric");
    const double angle = angles.at(spec.name).get<double>();
    if (!std::isfinite(angle) || angle < 0 || angle > spec.max) throw std::runtime_error("Angle out of range");
    const bool current_mode = grasp && spec.id != JointId::THUMB_TMC_AA;
    JointCommand cmd(spec.id, current_mode ? JointControlMode::CURRENT : JointControlMode::POSITION,
                     JointLoopType::CLOSED_LOOP, JointControlState::RUNNING,
                     static_cast<float>(angle), velocity, limit);
    if (current_mode) {
      cmd.current = percentage(request.at("grasp_currents_pct").at(spec.name), true);
      cmd.velocity = 0;
    }
    commands.push_back(cmd);
  }
  return commands;
}
json describe(const std::vector<JointCommand>& commands, bool grasp) {
  json entries = json::array();
  for (size_t i = 0; i < commands.size(); ++i) {
    const auto& c = commands[i];
    entries.push_back({{"joint", active[i].name}, {"mode", static_cast<int>(c.control_mode)},
        {"state", static_cast<int>(c.control_state)}, {"loop", static_cast<int>(c.loop_type)},
        {"angle", c.angle}, {"velocity", c.velocity}, {"current", c.current}});
  }
  return {{"ok", true}, {"mode", grasp ? "CUSTOM" : "POSITION"}, {"commands", entries}};
}
json status(Master& master, GHand& hand, const std::atomic<long long>& joints_at,
            const std::atomic<long long>& hand_at) {
  if (!master.IsConnected()) throw std::runtime_error("Hand disconnected");
  if (now_ms() - joints_at.load() > 500 || now_ms() - hand_at.load() > 500)
    throw std::runtime_error("Hand feedback missing or older than 500 ms");
  auto h = hand.GetHandData();
  auto j = hand.GetJointsData();
  require(h); require(j);
  const auto nonzero = [](uint8_t b) { return b != 0; };
  const bool fault = std::any_of(h.value.error_fault.begin(), h.value.error_fault.end(), nonzero)
      || std::any_of(h.value.error_critical.begin(), h.value.error_critical.end(), nonzero);
  json joints = json::object();
  for (const auto& spec : active) {
    for (const auto& item : j.value) {
      if (item.id != spec.id) continue;
      if (!std::isfinite(item.angle)) throw std::runtime_error("Invalid joint angle");
      joints[spec.name] = {{"angle", item.angle}, {"current", item.current},
          {"state", static_cast<int>(item.state)}, {"error", static_cast<int>(item.error)},
          {"mode", static_cast<int>(item.control_mode)}};
    }
  }
  if (joints.size() != 6) throw std::runtime_error("Missing Lite1 active-joint feedback");
  // Aggregate hand fault only: raw hand fault bits and temperature are not exported.
  return {{"ok", true}, {"fault", fault}, {"enabled", static_cast<int>(h.value.joints_state)},
          {"joints", joints}};
}
void stop_and_confirm(Master& master, GHand& hand,
                      const std::atomic<long long>& joints_at,
                      const std::atomic<long long>& hand_at) {
  // SDK Stop holds position; it does not disable drive force.
  // FAULT/DISABLED do not satisfy this strict STOPPED-only acknowledgement.
  require(hand.Stop());
  const auto sent_after = now_ms();
  const auto deadline = sent_after + 1500;
  while (now_ms() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (joints_at.load() <= sent_after) continue;
    const auto snapshot = status(master, hand, joints_at, hand_at);
    bool stopped = true;
    for (const auto& spec : active)
      stopped = stopped && snapshot.at("joints").at(spec.name).at("state").get<int>()
                              == static_cast<int>(JointState::STOPPED);
    if (stopped) return;
  }
  throw std::runtime_error("Stop not confirmed by fresh joint feedback within 1500 ms");
}
int main(int argc, char** argv) {
  const bool offline = argc == 2 && std::string(argv[1]) == "--describe";
  if (!offline && !(argc == 3 && std::string(argv[1]) == "--device")) {
    std::cout << "Usage: lite1_hand_bridge --device INTERFACE | --describe\n";
    return argc == 1 || (argc == 2 && std::string(argv[1]) == "--help") ? 0 : 2;
  }
  std::signal(SIGINT, SIG_IGN); // Python owns Ctrl+C and sends quit/closes stdin.
  ConfigureConsole(LogLevel::WARNING); // SDK logs to stderr, stdout is protocol only.
  std::unique_ptr<Master> master;
  GHand* hand = nullptr;
  bool moved = false;
  int exit_code = 0;
  std::atomic<long long> joints_at{0}, hand_at{0};
  try {
    json ready = {{"ok", true}, {"sdk_version", GHAND_VERSION_STRING}, {"offline", offline}};
    if (!offline) {
      master = Master::Create(ProductType::GHandLite1, CommType::ETHERCAT);
      if (!master) throw std::runtime_error("Master::Create failed");
      auto connected = master->Connect(argv[2]);
      require(connected);
      if (connected.value.size() != 1) throw std::runtime_error("Expected exactly one Lite1 hand");
      hand = connected.value.front();
      auto info = hand->GetDeviceInfo(); require(info);
      ready["device"] = info.value.device_name;
      ready["firmware"] = info.value.software_version;
      ready["hand_type"] = ToString(hand->GetHandType());
      hand->SetJointsCallback([&](const std::vector<JointData>&) { joints_at.store(now_ms()); });
      hand->SetHandStateCallback([&](const HandData&) { hand_at.store(now_ms()); });
      const auto deadline = now_ms() + 2000;
      while ((!joints_at.load() || !hand_at.load()) && now_ms() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      status(*master, *hand, joints_at, hand_at); // No motion before valid feedback.
    }
    std::cout << ready.dump() << std::endl;
    std::string line;
    while (std::getline(std::cin, line)) {
      try {
        auto req = json::parse(line);
        const auto action = req.at("action").get<std::string>();
        if (action == "quit") { std::cout << json({{"ok", true}}).dump() << std::endl; break; }
        json reply;
        if (action == "open" || action == "grasp") {
          const bool grasp = action == "grasp";
          const auto commands = build_commands(req, grasp);
          if (!offline) {
            const auto before = status(*master, *hand, joints_at, hand_at);
            if (before.at("fault").get<bool>()) throw std::runtime_error("Hand fault before motion");
            moved = true;
            require(hand->MoveJoints(commands, grasp ? HandControlMode::CUSTOM : HandControlMode::POSITION));
          }
          reply = describe(commands, grasp);
        } else if (action == "status" && !offline) {
          reply = status(*master, *hand, joints_at, hand_at);
        } else if (action == "stop" && !offline) {
          stop_and_confirm(*master, *hand, joints_at, hand_at);
          moved = false; reply = {{"ok", true}};
        } else {
          throw std::runtime_error("Unknown action");
        }
        std::cout << reply.dump() << std::endl;
      } catch (const std::exception& exc) {
        std::cout << json({{"ok", false}, {"error", exc.what()}}).dump() << std::endl;
      }
    }
  } catch (const std::exception& exc) {
    std::cout << json({{"ok", false}, {"error", exc.what()}}).dump() << std::endl;
    exit_code = 1;
  }
  if (master) {
    if (hand && moved) {
      try {
        stop_and_confirm(*master, *hand, joints_at, hand_at);
      } catch (const std::exception& exc) {
        std::cerr << "Stop failed: " << exc.what() << '\n'; exit_code = 1;
      }
    }
    const auto closed = master->Disconnect();
    if (!closed) { std::cerr << "Disconnect failed: " << closed.message << '\n'; exit_code = 1; }
  }
  return exit_code;
}

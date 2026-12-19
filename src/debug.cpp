#include "./../include/setup.hpp"
#include <array>
#include <string>
#include <vector>

namespace {
struct DebugWatch {
  const char* label;
  mvlib::WatchHandle handle;
};

struct WatchPage {
  const char* name;
  std::vector<DebugWatch> watches;
  bool enabled = false;
};

std::array<WatchPage, 3> pages {{
    {"Claw watches", {}},
    {"Lift watches", {}},
    {"Lift controller watches", {}}
}};
screen::Manager ui;
std::size_t selectedPage = 0;

const char* clawStateName() {
  switch (getClawState()) {
    case ClawState::OPEN: return "Open";
    case ClawState::CLOSED: return "Closed";
    case ClawState::RELAXED: return "Relaxed";
  }
  return "Unknown";
}

const char* toggleStateName() {
  return getToggleState() == ToggleState::SPINNING ? "SPINNING" : "OFF";
}

const char* enabledText(bool enabled) {
  return enabled ? "ON" : "OFF";
}

void drawWatchPage() {
  auto& page = pages[selectedPage];
  std::array<std::string, 3> rows {
      "Logging is disabled.", "Tap this page's button to enable it.", ""
  };
  if (page.enabled) {
    for (std::size_t i = 0; i < page.watches.size(); ++i) {
      auto& watch = page.watches[i];
      // Evaluate without emitting an extra log sample from the screen task.
      rows[i] = fmt::format("{}: {}", watch.label, watch.handle.evaluate());
    }
  }

  pros::screen::set_pen(0xFFFFFF);
  pros::screen::set_eraser(0x000000);
  ui.drawBottomButtons();
  ui.printToScreen(false, 10, 8,
      "Debug watches\nClaw {} | Lift {} | Control {}\n{} [{}]\n{}\n{}\n{}\nClaw {} | Toggle {} (always watched)",
      enabledText(pages[0].enabled), enabledText(pages[1].enabled),
      enabledText(pages[2].enabled), page.name, enabledText(page.enabled),
      rows[0], rows[1], rows[2], clawStateName(), toggleStateName());

  const std::array<const char*, 3> labels {"Claw", "Lift", "Control"};
  constexpr int gap = (screen::Manager::SCREEN_WIDTH - 3 * screen::Manager::BTN_WIDTH) / 4;
  for (std::size_t i = 0; i < pages.size(); ++i) {
    const auto label = fmt::format("{} {}", labels[i], enabledText(pages[i].enabled));
    const int buttonX = gap * (i + 1) + screen::Manager::BTN_WIDTH * i;
    const int labelX = buttonX +
        (screen::Manager::BTN_WIDTH - static_cast<int>(label.size()) * screen::Manager::CHAR_WIDTH) / 2;
    pros::screen::print(pros::E_TEXT_SMALL, labelX, screen::Manager::BTN_Y + 14,
                        "%s", label.c_str());
  }
}
} // namespace

void initializeDebugWatches() {
  auto& logger = mvlib::Logger::getInstance();

  logger.watch("Claw State", LogLevel::INFO, WatchMode::onChange, 250_mvMs,
               [] { return clawStateName(); });
  logger.watch("Toggle State", LogLevel::INFO, WatchMode::onChange, 100_mvMs,
               [] { return toggleStateName(); });

  pages[0].watches = {
      {"Current (A)", logger.watch("Claw current (A)", LogLevel::INFO,
          WatchMode::onInterval, 100_mvMs, [] { return claw.get_current_draw() / 1000.0; })},
      {"Position (deg)", logger.watch("Claw position (deg)", LogLevel::INFO,
          WatchMode::onInterval, 100_mvMs, [] { return claw.get_position(); })},
      {"Velocity (RPM)", logger.watch("Claw velocity (RPM)", LogLevel::INFO,
          WatchMode::onInterval, 100_mvMs, [] { return claw.get_actual_velocity(); })}
  };
  pages[1].watches = {
      {"Total current (A)", logger.watch("Lift total current (A)", LogLevel::INFO,
          WatchMode::onInterval, 100_mvMs,[] {
            return (static_cast<double>(liftMech.get_current_draw(0)) +
                    liftMech.get_current_draw(1)) / 1000.0;
          })},
      {"Height (in)", logger.watch("Lift height (in)", LogLevel::INFO,
          WatchMode::onInterval, 100_mvMs, [] { return getLiftHeightInches(); })},
      {"Average temp (C)", logger.watch("Lift average temp (C)", LogLevel::INFO,
          WatchMode::onInterval, 1_mvS, [] {
            return (liftMech.get_temperature(0) + liftMech.get_temperature(1)) / 2;
          }, mvlib::LevelOverride<double>{
              .elevatedLevel = LogLevel::WARN,
              .predicate = [](const double& temperature) { return temperature > 45; },
              .label = "Lift overheating"
          })}
  };
  pages[2].watches = {
      {"Lift Lower PID", logger.watch("Lift Lower PID", LogLevel::INFO,
          WatchMode::onInterval, 20_mvMs, [] { return liftLowerPID.getOutput(); })},
      {"Downward speed (RPM)", logger.watch("Score down speed (RPM)", LogLevel::INFO,
          WatchMode::onInterval, 20_mvMs, [] { return getScoreSample().downwardSpeed; })},
      {"Sample current (mA)", logger.watch("Score current (mA)", LogLevel::INFO,
          WatchMode::onInterval, 20_mvMs, [] { return getScoreSample().current; })}
  };

  for (auto& page : pages)
    for (auto& watch : page.watches) watch.handle.setActive(false);

  static pros::Task debugUiTask {[] {
    drawWatchPage();
    while (true) {
      const auto button = ui.waitForBottomButtonTap(100);
      if (button != screen::ButtonId::NONE) {
        selectedPage = static_cast<std::size_t>(button);
        auto& page = pages[selectedPage];
        page.enabled = !page.enabled;
        for (auto& watch : page.watches) watch.handle.setActive(page.enabled);
      }
      drawWatchPage();
    }
  }, "Debug watches"};
}

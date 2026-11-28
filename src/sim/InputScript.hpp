#pragma once
#include "sim/PilotInputFrame.hpp"
#include <cstdint>
#include <string_view>

namespace Sim {

// Deterministic, tick-indexed scripted inputs (replace the M0 frame-counted --*-test hacks).
enum class InputScript : uint8_t { None, Climb, Bank, Level, Fire, Maneuver };

// Parses "climb", "bank", "level", "fire", "maneuver" (or "none"). Returns false if unknown.
bool parseInputScript(std::string_view name, InputScript& out) noexcept;

// Overrides fields of `frame` for this tick. Ticks are counted from 0 at sim start.
void applyInputScript(InputScript script, uint64_t tick, PilotInputFrame& frame) noexcept;

} // namespace Sim

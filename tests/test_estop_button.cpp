#include "drivers/estop_button.hpp"

#include <chrono>
#include <iostream>

namespace {

using cerebellum::drivers::EstopDebouncer;
using Clock = EstopDebouncer::Clock;

bool expect(bool condition, const char* message) {
    if (!condition) std::cerr << "FAILED: " << message << std::endl;
    return condition;
}

} // namespace

int main() {
    const Clock::time_point start{};
    bool ok = true;

    EstopDebouncer active_low(true, 30, 1, start);
    ok &= expect(!active_low.pressed(), "active-low HIGH starts released");

    auto state = active_low.update(0, start);
    ok &= expect(!state.pressed && !state.changed, "press needs debounce time");
    state = active_low.update(0, start + std::chrono::milliseconds(29));
    ok &= expect(!state.pressed && !state.changed, "press is rejected before 30 ms");
    state = active_low.update(0, start + std::chrono::milliseconds(30));
    ok &= expect(state.pressed && state.changed && state.raw_level == 0,
                 "stable active-low LOW becomes pressed");
    state = active_low.update(0, start + std::chrono::milliseconds(31));
    ok &= expect(state.pressed && !state.changed, "held press does not repeat transitions");

    active_low.update(1, start + std::chrono::milliseconds(40));
    state = active_low.update(0, start + std::chrono::milliseconds(55));
    ok &= expect(state.pressed && !state.changed, "short release glitch is suppressed");

    active_low.update(1, start + std::chrono::milliseconds(60));
    state = active_low.update(1, start + std::chrono::milliseconds(89));
    ok &= expect(state.pressed && !state.changed, "release needs debounce time");
    state = active_low.update(1, start + std::chrono::milliseconds(90));
    ok &= expect(!state.pressed && state.changed && state.raw_level == 1,
                 "stable active-low HIGH becomes released");

    EstopDebouncer active_high(false, 0, 0, start);
    state = active_high.update(1, start);
    ok &= expect(state.pressed && state.changed, "zero debounce accepts active-high press immediately");

    EstopDebouncer initially_pressed(true, 30, 0, start);
    ok &= expect(initially_pressed.pressed(), "initial pressed level is reported without delay");

    if (ok) std::cout << "E-stop debounce tests passed" << std::endl;
    return ok ? 0 : 1;
}

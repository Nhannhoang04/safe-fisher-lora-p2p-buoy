#ifndef SAFE_FISHER_SOS_BUTTON_H
#define SAFE_FISHER_SOS_BUTTON_H

#include <stdint.h>

namespace sfsos {

static const uint32_t DEFAULT_DEBOUNCE_MS = 50UL;
static const uint32_t DEFAULT_TRIGGER_HOLD_MS = 2000UL;
static const uint32_t DEFAULT_CLEAR_HOLD_MS = 5000UL;

enum Event : uint8_t { NONE = 0, TRIGGERED = 1, CLEARED = 2 };

// Debounced, hold-to-trigger SOS latch. Clearing requires both Mother receipt
// and a deliberate longer hold, so a bouncing or stuck button cannot silently
// cancel an emergency.
class SosButton {
public:
  SosButton(uint32_t debounceMs = DEFAULT_DEBOUNCE_MS,
            uint32_t triggerHoldMs = DEFAULT_TRIGGER_HOLD_MS,
            uint32_t clearHoldMs = DEFAULT_CLEAR_HOLD_MS)
      : debounce(debounceMs), triggerHold(triggerHoldMs), clearHold(clearHoldMs) {
    reset();
  }

  void reset() {
    rawPressed = stablePressed = false;
    latched = false;
    rawChangedAt = pressedAt = 0;
    actionConsumed = clearEligible = false;
  }

  Event update(bool pressed, bool motherConfirmed, uint32_t now) {
    if (pressed != rawPressed) {
      rawPressed = pressed;
      rawChangedAt = now;
    }
    if (rawPressed != stablePressed &&
        uint32_t(now - rawChangedAt) >= debounce) {
      stablePressed = rawPressed;
      actionConsumed = false;
      if (stablePressed) {
        pressedAt = now;
        clearEligible = latched && motherConfirmed;
      } else {
        clearEligible = false;
      }
    }
    if (!stablePressed || actionConsumed)
      return NONE;
    uint32_t held = uint32_t(now - pressedAt);
    if (!latched && held >= triggerHold) {
      latched = true;
      actionConsumed = true;
      return TRIGGERED;
    }
    if (latched && clearEligible && motherConfirmed && held >= clearHold) {
      latched = false;
      actionConsumed = true;
      return CLEARED;
    }
    return NONE;
  }

  bool isLatched() const { return latched; }
  bool isPressed() const { return stablePressed; }

private:
  uint32_t debounce, triggerHold, clearHold;
  bool rawPressed, stablePressed, latched;
  uint32_t rawChangedAt, pressedAt;
  bool actionConsumed, clearEligible;
};

} // namespace sfsos
#endif

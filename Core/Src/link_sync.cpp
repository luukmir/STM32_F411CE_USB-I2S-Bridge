/**
 * @file link_sync.cpp
 * @brief I2S LinkSync handshake state machine implementation.
 */

#include "link_sync.hpp"

namespace LinkSync {

void fillDummyPattern(int16_t *buffer, uint32_t start, uint32_t end) {
  for (uint32_t i = start; i + 1U < end; i += 2U) {
    buffer[i] = PatternWordLeft;
    buffer[i + 1U] = PatternWordRight;
  }
}

bool updateLockState(State &state, bool h723ReadyNow,
                     bool &shouldResetRxBuffer) {
  shouldResetRxBuffer = false;

  if (!h723ReadyNow && state.h723ReadyWasAsserted != 0U) {
    state.streamLockAcquired = 0U;
    state.dummyChunksWithoutLock = 0U;
    state.requestTxRestart = 1U;
    shouldResetRxBuffer = true;
  }

  if (state.streamLockAcquired == 0U && h723ReadyNow) {
    state.streamLockAcquired = 1U;
    state.dummyChunksWithoutLock = 0U;
  }

  state.h723ReadyWasAsserted = h723ReadyNow ? 1U : 0U;
  return state.streamLockAcquired != 0U;
}

void onDummyChunkRendered(State &state) {
  ++state.dummyChunksWithoutLock;
  if (state.dummyChunksWithoutLock >= RetryChunksBeforeRestart) {
    state.dummyChunksWithoutLock = 0U;
    state.requestTxRestart = 1U;
  }
}

bool consumeTxRestartRequest(State &state) {
  if (state.requestTxRestart != 0U && state.streamLockAcquired == 0U) {
    state.requestTxRestart = 0U;
    return true;
  }
  return false;
}

} // namespace LinkSync

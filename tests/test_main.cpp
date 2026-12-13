/**
 * @file test_main.cpp
 * @brief Entry point and shared hardware buffer definitions for host unit tests.
 */

#include "audio/audio_system.hpp"
#include "test_framework.hpp"

// Backing storage for LinkSync tests (normally defined in Core/Src/audio_system.cpp)
__attribute__((aligned(32)))
std::array<int32_t, AudioConfig::DMABufferSize> frontUSBRxBuffer{};
__attribute__((aligned(32)))
std::array<int32_t, AudioConfig::DMABufferSize> rearUSBRxBuffer{};

int main() { return TestFramework::runAll(); }

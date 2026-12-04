#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string_view>

namespace aero_engine {

enum class AudioBackendKind : std::uint8_t {
    Headless = 0,
    Wasapi = 1,
    WinMM = 2,
};

using AudioMixPullFn = void (*)(void* userData, float* interleavedStereoOut, std::size_t frameCount);

// Pure /GR- zero-RTTI Hardware Audio Output Backend SPI
class IAudioBackend {
public:
    virtual ~IAudioBackend() = default;

    [[nodiscard]] virtual AudioBackendKind Kind() const noexcept = 0;
    [[nodiscard]] virtual std::string_view BackendName() const noexcept = 0;

    virtual bool Start(
        std::uint32_t preferredSampleRate,
        AudioMixPullFn pullMixFn,
        void* userData,
        std::uint32_t* outActualSampleRate = nullptr) = 0;

    virtual void Stop() noexcept = 0;
    [[nodiscard]] virtual bool IsActive() const noexcept = 0;
};

[[nodiscard]] std::unique_ptr<IAudioBackend> CreateAudioBackend(AudioBackendKind kind);

} // namespace aero_engine

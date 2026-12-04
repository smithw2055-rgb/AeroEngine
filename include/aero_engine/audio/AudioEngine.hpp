#pragma once

#include "aero_engine/audio/IAudioBackend.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace aero_engine {

enum class AudioBus : std::uint8_t {
    Master = 0,
    BGM = 1,
    SFX = 2,
    Voice = 3,
    UI = 4,
};

using AudioVoiceId = std::uint64_t;

struct AudioVec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct AudioListener {
    AudioVec3 position{0.0f, 0.0f, 0.0f};
    AudioVec3 forward{0.0f, 0.0f, -1.0f};
    AudioVec3 up{0.0f, 1.0f, 0.0f};
};

struct AudioClip {
    std::string key;
    std::uint32_t sampleRate = 44100u;
    std::uint16_t channels = 1u; // 1 = mono, 2 = stereo
    std::vector<float> samples;  // Normalized [-1, 1], interleaved by channels

    [[nodiscard]] std::size_t FrameCount() const noexcept {
        return channels == 0u ? 0u : (samples.size() / channels);
    }
    [[nodiscard]] bool Valid() const noexcept {
        return sampleRate > 0u && (channels == 1u || channels == 2u) && !samples.empty();
    }
};

struct AudioPlayOptions {
    float volume = 1.0f;
    float pitch = 1.0f;
    bool loop = false;
    AudioBus bus = AudioBus::SFX;
    bool spatial = false;
    AudioVec3 position{0.0f, 0.0f, 0.0f};
    float minDistance = 1.0f;
    float maxDistance = 25.0f;
};

class AudioEngine {
public:
    AudioEngine();
    ~AudioEngine() noexcept;
    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    // Headless-safe by default (enableHardwareOutput = false).
    // When enableHardwareOutput = true on Windows, initializes low-latency WASAPI (falling back to WinMM).
    bool Initialize(
        std::uint32_t outputSampleRate = 44100u,
        bool enableHardwareOutput = false,
        AudioBackendKind preferredBackend = AudioBackendKind::Wasapi);
    void Shutdown() noexcept;

    [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }
    [[nodiscard]] bool IsHardwareOutputActive() const noexcept;
    [[nodiscard]] std::string_view ActiveBackendName() const noexcept;
    [[nodiscard]] std::uint32_t OutputSampleRate() const noexcept { return outputSampleRate_; }

    // Zero-dependency RIFF/WAV (8/16-bit PCM & 32-bit float, mono/stereo) loader
    bool LoadWavFromMemory(
        const std::uint8_t* bytes,
        std::size_t byteSize,
        const std::string& clipKey,
        std::string* outError = nullptr);
    bool LoadWavFile(
        const std::filesystem::path& filePath,
        const std::string& clipKey = {},
        std::string* outError = nullptr);

    // Ogg Vorbis (.ogg) & QOA (.qoa) Decoders/Encoders + Ring-Buffered Streaming Playback (<64KB RAM)
    bool LoadOggFromMemory(
        const std::uint8_t* bytes,
        std::size_t byteSize,
        const std::string& clipKey,
        std::string* outError = nullptr);
    bool LoadOggFile(
        const std::filesystem::path& filePath,
        const std::string& clipKey = {},
        std::string* outError = nullptr);
    AudioVoiceId PlayStreamingOggMemory(
        std::vector<std::uint8_t> oggBytes,
        const AudioPlayOptions& opts = {});
    AudioVoiceId PlayStreamingOggFile(
        const std::filesystem::path& filePath,
        const AudioPlayOptions& opts = {});

    [[nodiscard]] static std::vector<std::uint8_t> EncodeOggVorbis(
        const float* interleavedSamples,
        std::size_t frameCount,
        std::uint16_t channels,
        std::uint32_t sampleRate,
        float quality = 0.4f);

    bool LoadQoaFromMemory(
        const std::uint8_t* bytes,
        std::size_t byteSize,
        const std::string& clipKey,
        std::string* outError = nullptr);
    [[nodiscard]] static std::vector<std::uint8_t> EncodeQoaPcm16(
        const float* interleavedSamples,
        std::size_t frameCount,
        std::uint16_t channels,
        std::uint32_t sampleRate);

    // Voice-driven BGM Ducking
    void SetBgmDucking(bool enabled, float duckGain = 0.35f) noexcept;
    [[nodiscard]] bool IsBgmDuckingEnabled() const noexcept { return bgmDuckingEnabled_; }

    // Procedural sine tone / beep clip generator (useful for testing & missing-asset fallback)
    bool GenerateToneClip(
        const std::string& clipKey,
        float frequencyHz = 440.0f,
        float durationSeconds = 0.25f,
        std::uint32_t sampleRate = 44100u,
        float amplitude = 0.5f);

    // Utility to encode a valid RIFF/WAV PCM16 buffer in memory (for tests & tooling)
    [[nodiscard]] static std::vector<std::uint8_t> EncodeWavPcm16(
        const float* interleavedSamples,
        std::size_t frameCount,
        std::uint16_t channels,
        std::uint32_t sampleRate);

    [[nodiscard]] bool HasClip(const std::string& clipKey) const;
    [[nodiscard]] const AudioClip* FindClip(const std::string& clipKey) const;
    void UnloadClip(const std::string& clipKey);
    void ClearClips();

    // Audio Buses (Master, BGM, SFX)
    void SetBusVolume(AudioBus bus, float volume) noexcept;
    bool SetBusVolume(std::string_view busName, float volume) noexcept;
    [[nodiscard]] float GetBusVolume(AudioBus bus) const noexcept;
    [[nodiscard]] static bool ParseBusName(std::string_view busName, AudioBus& outBus) noexcept;

    // Listener Transform
    void SetListener(const AudioListener& listener) noexcept;
    void SetListenerTransform(AudioVec3 position, AudioVec3 forward = {0.0f, 0.0f, -1.0f}, AudioVec3 up = {0.0f, 1.0f, 0.0f}) noexcept;
    [[nodiscard]] AudioListener Listener() const noexcept;

    // Voice Playback & Control
    AudioVoiceId Play(const std::string& clipPathOrKey, const AudioPlayOptions& opts = {});
    AudioVoiceId Play(const std::string& clipPathOrKey, float volume, bool loop = false, AudioBus bus = AudioBus::SFX);
    AudioVoiceId Play2D(
        const std::string& clipPathOrKey,
        float x,
        float y,
        float volume = 1.0f,
        float maxDistance = 25.0f,
        bool loop = false,
        AudioBus bus = AudioBus::SFX);
    AudioVoiceId Play3D(
        const std::string& clipPathOrKey,
        float x,
        float y,
        float z,
        float volume = 1.0f,
        float maxDistance = 25.0f,
        bool loop = false,
        AudioBus bus = AudioBus::SFX);

    bool Stop(AudioVoiceId voiceId);
    void StopAll();
    bool SetVoiceVolume(AudioVoiceId voiceId, float volume);
    bool SetVoicePitch(AudioVoiceId voiceId, float pitch);
    bool SetVoicePosition(AudioVoiceId voiceId, AudioVec3 position);
    [[nodiscard]] bool IsVoicePlaying(AudioVoiceId voiceId) const;
    [[nodiscard]] std::size_t ActiveVoiceCount() const;

    // Deterministic headless-safe stereo float32 mixer (writes 2 * frameCount interleaved floats)
    void MixBlock(float* interleavedStereoOut, std::size_t frameCount);

private:
    struct OggStreamState;

    struct Voice {
        AudioVoiceId id = 0u;
        std::string clipKey;
        std::shared_ptr<OggStreamState> oggStream;
        double playheadFrames = 0.0;
        float volume = 1.0f;
        float pitch = 1.0f;
        bool loop = false;
        AudioBus bus = AudioBus::SFX;
        bool spatial = false;
        AudioVec3 position{0.0f, 0.0f, 0.0f};
        float minDistance = 1.0f;
        float maxDistance = 25.0f;
    };

    bool EnsureClipLoadedLocked(const std::string& clipPathOrKey);

    mutable std::mutex mutex_;
    bool initialized_ = false;
    std::uint32_t outputSampleRate_ = 44100u;
    std::array<float, 5> busVolumes_{1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    bool bgmDuckingEnabled_ = true;
    float bgmDuckGain_ = 0.35f;
    float currentBgmDuckEnvelope_ = 1.0f;
    AudioListener listener_{};
    AudioVoiceId nextVoiceId_ = 1u;
    std::unordered_map<std::string, AudioClip> clips_;
    std::vector<Voice> voices_;
    std::unique_ptr<IAudioBackend> audioBackend_;
};

} // namespace aero_engine

#include "aero_engine/audio/IAudioBackend.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
#include <mmreg.h>
#include <mmdeviceapi.h>
#include <audioclient.h>

#ifndef AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM
#define AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM 0x80000000
#endif
#ifndef AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY
#define AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY 0x08000000
#endif
#endif

namespace aero_engine {

namespace {

class HeadlessAudioBackend final : public IAudioBackend {
public:
    [[nodiscard]] AudioBackendKind Kind() const noexcept override { return AudioBackendKind::Headless; }
    [[nodiscard]] std::string_view BackendName() const noexcept override { return "HeadlessMixer"; }

    bool Start(std::uint32_t preferredSampleRate, AudioMixPullFn, void*, std::uint32_t* outActualSampleRate) override {
        if (outActualSampleRate) {
            *outActualSampleRate = preferredSampleRate == 0u ? 44100u : preferredSampleRate;
        }
        active_ = false;
        return true;
    }

    void Stop() noexcept override { active_ = false; }
    [[nodiscard]] bool IsActive() const noexcept override { return active_; }

private:
    bool active_ = false;
};

#ifdef _WIN32

class WasapiAudioBackend final : public IAudioBackend {
public:
    ~WasapiAudioBackend() override {
        Stop();
    }

    [[nodiscard]] AudioBackendKind Kind() const noexcept override { return AudioBackendKind::Wasapi; }
    [[nodiscard]] std::string_view BackendName() const noexcept override { return "WASAPI"; }

    bool Start(
        std::uint32_t preferredSampleRate,
        AudioMixPullFn pullMixFn,
        void* userData,
        std::uint32_t* outActualSampleRate) override {
        Stop();
        if (!pullMixFn) return false;

        const std::uint32_t reqRate = preferredSampleRate == 0u ? 48000u : preferredSampleRate;
        wakeEvent_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        readyEvent_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        if (!wakeEvent_ || !readyEvent_) {
            Stop();
            return false;
        }

        stopFlag_.store(false, std::memory_order_relaxed);
        initSucceeded_.store(false, std::memory_order_relaxed);
        actualRate_.store(reqRate, std::memory_order_relaxed);

        renderThread_ = std::thread([this, reqRate, pullMixFn, userData]() {
            const HRESULT hrCo = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
            const bool needUninit = SUCCEEDED(hrCo);

            IMMDeviceEnumerator* enumerator = nullptr;
            IMMDevice* device = nullptr;
            IAudioClient* audioClient = nullptr;
            IAudioRenderClient* renderClient = nullptr;

            auto cleanupCom = [&]() noexcept {
                if (renderClient) { renderClient->Release(); renderClient = nullptr; }
                if (audioClient) { audioClient->Release(); audioClient = nullptr; }
                if (device) { device->Release(); device = nullptr; }
                if (enumerator) { enumerator->Release(); enumerator = nullptr; }
                if (needUninit) CoUninitialize();
            };

            HRESULT hr = CoCreateInstance(
                __uuidof(MMDeviceEnumerator),
                nullptr,
                CLSCTX_ALL,
                __uuidof(IMMDeviceEnumerator),
                reinterpret_cast<void**>(&enumerator));
            if (FAILED(hr) || !enumerator) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            hr = enumerator->GetDefaultAudioEndpoint(eRender, eConsole, &device);
            if (FAILED(hr) || !device) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            hr = device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, reinterpret_cast<void**>(&audioClient));
            if (FAILED(hr) || !audioClient) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            WAVEFORMATEX wfx{};
            wfx.wFormatTag = WAVE_FORMAT_IEEE_FLOAT;
            wfx.nChannels = 2;
            wfx.nSamplesPerSec = reqRate;
            wfx.wBitsPerSample = 32;
            wfx.nBlockAlign = 8;
            wfx.nAvgBytesPerSec = reqRate * 8u;
            wfx.cbSize = 0;

            // 12 ms low-latency shared-mode buffer with kernel SRC auto-convert
            constexpr REFERENCE_TIME kBufferDuration = 120000; // 12 ms in 100-ns units
            hr = audioClient->Initialize(
                AUDCLNT_SHAREMODE_SHARED,
                AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                    AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM |
                    AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY,
                kBufferDuration,
                0,
                &wfx,
                nullptr);
            if (FAILED(hr)) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            UINT32 bufferFrameCount = 0u;
            hr = audioClient->GetBufferSize(&bufferFrameCount);
            if (FAILED(hr) || bufferFrameCount == 0u) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            hr = audioClient->SetEventHandle(wakeEvent_);
            if (FAILED(hr)) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            hr = audioClient->GetService(__uuidof(IAudioRenderClient), reinterpret_cast<void**>(&renderClient));
            if (FAILED(hr) || !renderClient) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            // Prime initial silence/mix buffer
            BYTE* pData = nullptr;
            if (SUCCEEDED(renderClient->GetBuffer(bufferFrameCount, &pData)) && pData) {
                pullMixFn(userData, reinterpret_cast<float*>(pData), bufferFrameCount);
                (void)renderClient->ReleaseBuffer(bufferFrameCount, 0);
            }

            hr = audioClient->Start();
            if (FAILED(hr)) {
                SetEvent(readyEvent_);
                cleanupCom();
                return;
            }

            actualRate_.store(reqRate, std::memory_order_relaxed);
            initSucceeded_.store(true, std::memory_order_release);
            active_.store(true, std::memory_order_release);
            SetEvent(readyEvent_);

            while (!stopFlag_.load(std::memory_order_acquire)) {
                const DWORD waitRes = WaitForSingleObject(wakeEvent_, 20u);
                if (stopFlag_.load(std::memory_order_acquire)) break;
                if (waitRes != WAIT_OBJECT_0 && waitRes != WAIT_TIMEOUT) break;

                UINT32 paddingFrames = 0u;
                if (FAILED(audioClient->GetCurrentPadding(&paddingFrames))) break;
                const UINT32 availFrames = bufferFrameCount > paddingFrames ? (bufferFrameCount - paddingFrames) : 0u;
                if (availFrames == 0u) continue;

                BYTE* outBytes = nullptr;
                if (SUCCEEDED(renderClient->GetBuffer(availFrames, &outBytes)) && outBytes) {
                    pullMixFn(userData, reinterpret_cast<float*>(outBytes), availFrames);
                    (void)renderClient->ReleaseBuffer(availFrames, 0);
                }
            }

            (void)audioClient->Stop();
            active_.store(false, std::memory_order_release);
            cleanupCom();
        });

        WaitForSingleObject(readyEvent_, 2000u);
        if (!initSucceeded_.load(std::memory_order_acquire)) {
            Stop();
            return false;
        }
        if (outActualSampleRate) {
            *outActualSampleRate = actualRate_.load(std::memory_order_relaxed);
        }
        return true;
    }

    void Stop() noexcept override {
        stopFlag_.store(true, std::memory_order_release);
        if (wakeEvent_) SetEvent(wakeEvent_);
        if (renderThread_.joinable()) {
            renderThread_.join();
        }
        if (wakeEvent_) {
            CloseHandle(wakeEvent_);
            wakeEvent_ = nullptr;
        }
        if (readyEvent_) {
            CloseHandle(readyEvent_);
            readyEvent_ = nullptr;
        }
        active_.store(false, std::memory_order_release);
    }

    [[nodiscard]] bool IsActive() const noexcept override {
        return active_.load(std::memory_order_acquire);
    }

private:
    HANDLE wakeEvent_ = nullptr;
    HANDLE readyEvent_ = nullptr;
    std::atomic<bool> stopFlag_{false};
    std::atomic<bool> initSucceeded_{false};
    std::atomic<bool> active_{false};
    std::atomic<std::uint32_t> actualRate_{48000u};
    std::thread renderThread_;
};

class WinMmAudioBackend final : public IAudioBackend {
public:
    ~WinMmAudioBackend() override { Stop(); }

    [[nodiscard]] AudioBackendKind Kind() const noexcept override { return AudioBackendKind::WinMM; }
    [[nodiscard]] std::string_view BackendName() const noexcept override { return "WinMM"; }

    bool Start(
        std::uint32_t preferredSampleRate,
        AudioMixPullFn pullMixFn,
        void* userData,
        std::uint32_t* outActualSampleRate) override {
        Stop();
        if (!pullMixFn) return false;
        const std::uint32_t rate = preferredSampleRate == 0u ? 44100u : preferredSampleRate;
        bufferEvent_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!bufferEvent_) return false;

        WAVEFORMATEX wfx{};
        wfx.wFormatTag = WAVE_FORMAT_PCM;
        wfx.nChannels = 2;
        wfx.nSamplesPerSec = rate;
        wfx.wBitsPerSample = 16;
        wfx.nBlockAlign = 4;
        wfx.nAvgBytesPerSec = rate * 4u;

        if (waveOutOpen(&hWaveOut_, WAVE_MAPPER, &wfx, reinterpret_cast<DWORD_PTR>(bufferEvent_), 0, CALLBACK_EVENT) != MMSYSERR_NOERROR || !hWaveOut_) {
            CloseHandle(bufferEvent_);
            bufferEvent_ = nullptr;
            hWaveOut_ = nullptr;
            return false;
        }

        floatMix_.assign(kFramesPerBuf * 2u, 0.0f);
        for (std::size_t i = 0; i < kBufCount; ++i) {
            pcm_[i].assign(kFramesPerBuf * 2u, 0);
            std::memset(&headers_[i], 0, sizeof(WAVEHDR));
            headers_[i].lpData = reinterpret_cast<LPSTR>(pcm_[i].data());
            headers_[i].dwBufferLength = static_cast<DWORD>(pcm_[i].size() * sizeof(std::int16_t));
            waveOutPrepareHeader(hWaveOut_, &headers_[i], sizeof(WAVEHDR));
            headers_[i].dwFlags |= WHDR_DONE;
        }

        stopFlag_.store(false, std::memory_order_release);
        active_.store(true, std::memory_order_release);
        if (outActualSampleRate) *outActualSampleRate = rate;

        feeder_ = std::thread([this, pullMixFn, userData]() {
            while (!stopFlag_.load(std::memory_order_acquire)) {
                bool submitted = false;
                for (std::size_t i = 0; i < kBufCount; ++i) {
                    if ((headers_[i].dwFlags & WHDR_DONE) != 0u) {
                        pullMixFn(userData, floatMix_.data(), kFramesPerBuf);
                        for (std::size_t s = 0; s < floatMix_.size(); ++s) {
                            const float c = std::clamp(floatMix_[s], -1.0f, 1.0f);
                            pcm_[i][s] = static_cast<std::int16_t>(std::lround(c * 32767.0f));
                        }
                        waveOutWrite(hWaveOut_, &headers_[i], sizeof(WAVEHDR));
                        submitted = true;
                    }
                }
                if (!submitted) {
                    WaitForSingleObject(bufferEvent_, 15u);
                }
            }
        });
        return true;
    }

    void Stop() noexcept override {
        stopFlag_.store(true, std::memory_order_release);
        if (bufferEvent_) SetEvent(bufferEvent_);
        if (feeder_.joinable()) feeder_.join();
        if (hWaveOut_) {
            waveOutReset(hWaveOut_);
            for (std::size_t i = 0; i < kBufCount; ++i) {
                if ((headers_[i].dwFlags & WHDR_PREPARED) != 0u) {
                    waveOutUnprepareHeader(hWaveOut_, &headers_[i], sizeof(WAVEHDR));
                }
            }
            waveOutClose(hWaveOut_);
            hWaveOut_ = nullptr;
        }
        if (bufferEvent_) {
            CloseHandle(bufferEvent_);
            bufferEvent_ = nullptr;
        }
        active_.store(false, std::memory_order_release);
    }

    [[nodiscard]] bool IsActive() const noexcept override { return active_.load(std::memory_order_acquire); }

private:
    static constexpr std::size_t kBufCount = 3u;
    static constexpr std::size_t kFramesPerBuf = 1024u;

    HWAVEOUT hWaveOut_ = nullptr;
    HANDLE bufferEvent_ = nullptr;
    std::array<WAVEHDR, kBufCount> headers_{};
    std::array<std::vector<std::int16_t>, kBufCount> pcm_{};
    std::vector<float> floatMix_;
    std::atomic<bool> stopFlag_{false};
    std::atomic<bool> active_{false};
    std::thread feeder_;
};

#endif

} // namespace

std::unique_ptr<IAudioBackend> CreateAudioBackend(AudioBackendKind kind) {
#ifdef _WIN32
    if (kind == AudioBackendKind::Wasapi) {
        return std::make_unique<WasapiAudioBackend>();
    }
    if (kind == AudioBackendKind::WinMM) {
        return std::make_unique<WinMmAudioBackend>();
    }
#endif
    (void)kind;
    return std::make_unique<HeadlessAudioBackend>();
}

} // namespace aero_engine

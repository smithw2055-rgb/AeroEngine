#include "aero_engine/audio/AudioEngine.hpp"

extern "C" {
#include <ogg/ogg.h>
#include <vorbis/codec.h>
#include <vorbis/vorbisenc.h>
#include <vorbis/vorbisfile.h>
#define QOA_NO_STDIO
#include "qoa.h"
}

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>

namespace aero_engine {

namespace {

constexpr float kPi = 3.14159265358979323846f;

[[nodiscard]] float ClampFloat(float v, float lo, float hi) noexcept {
    if (!std::isfinite(v)) return lo;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

[[nodiscard]] std::uint16_t ReadLe16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0]) |
           static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[1]) << 8u);
}

[[nodiscard]] std::uint32_t ReadLe32(const std::uint8_t* p) noexcept {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8u) |
           (static_cast<std::uint32_t>(p[2]) << 16u) |
           (static_cast<std::uint32_t>(p[3]) << 24u);
}

void WriteLe16(std::vector<std::uint8_t>& out, std::uint16_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
}

void WriteLe32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
}

[[nodiscard]] AudioVec3 NormalizeVec3(AudioVec3 v, AudioVec3 fallback) noexcept {
    const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len <= 1e-6f) return fallback;
    return {v.x / len, v.y / len, v.z / len};
}

[[nodiscard]] AudioVec3 CrossVec3(AudioVec3 a, AudioVec3 b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x};
}

[[nodiscard]] float DotVec3(AudioVec3 a, AudioVec3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

[[nodiscard]] bool EqualsIgnoreCase(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] bool DecodeWavBytes(
    const std::uint8_t* bytes,
    std::size_t byteSize,
    AudioClip& outClip,
    std::string* outError) {
    if (!bytes || byteSize < 12u) {
        if (outError) *outError = "WAV buffer too small";
        return false;
    }
    if (std::memcmp(bytes, "RIFF", 4u) != 0 || std::memcmp(bytes + 8u, "WAVE", 4u) != 0) {
        if (outError) *outError = "Invalid RIFF/WAVE header";
        return false;
    }

    bool foundFmt = false;
    bool foundData = false;
    std::uint16_t audioFormat = 0u;
    std::uint16_t numChannels = 0u;
    std::uint32_t sampleRate = 0u;
    std::uint16_t bitsPerSample = 0u;
    const std::uint8_t* pcmPtr = nullptr;
    std::size_t pcmBytes = 0u;

    std::size_t offset = 12u;
    while (offset + 8u <= byteSize) {
        const char* chunkId = reinterpret_cast<const char*>(bytes + offset);
        const std::uint32_t chunkSize = ReadLe32(bytes + offset + 4u);
        offset += 8u;
        if (chunkSize > byteSize - offset) {
            if (outError) *outError = "WAV chunk extends past end of buffer";
            return false;
        }

        if (std::memcmp(chunkId, "fmt ", 4u) == 0) {
            if (chunkSize < 16u) {
                if (outError) *outError = "WAV fmt chunk truncated";
                return false;
            }
            audioFormat = ReadLe16(bytes + offset + 0u);
            numChannels = ReadLe16(bytes + offset + 2u);
            sampleRate = ReadLe32(bytes + offset + 4u);
            bitsPerSample = ReadLe16(bytes + offset + 14u);
            foundFmt = true;
        } else if (std::memcmp(chunkId, "data", 4u) == 0) {
            pcmPtr = bytes + offset;
            pcmBytes = chunkSize;
            foundData = true;
        }

        offset += chunkSize;
        if ((chunkSize & 1u) != 0u && offset < byteSize) {
            ++offset; // Word alignment padding
        }
    }

    if (!foundFmt || !foundData || !pcmPtr) {
        if (outError) *outError = "WAV missing fmt or data chunk";
        return false;
    }
    if (numChannels != 1u && numChannels != 2u) {
        if (outError) *outError = "WAV only mono (1ch) and stereo (2ch) are supported";
        return false;
    }
    if (sampleRate == 0u) {
        if (outError) *outError = "WAV sample rate is zero";
        return false;
    }

    const bool isPcm8 = (audioFormat == 1u && bitsPerSample == 8u);
    const bool isPcm16 = (audioFormat == 1u && bitsPerSample == 16u);
    const bool isFloat32 = (audioFormat == 3u && bitsPerSample == 32u);
    if (!isPcm8 && !isPcm16 && !isFloat32) {
        if (outError) *outError = "WAV unsupported format (expected 8/16-bit PCM or 32-bit float)";
        return false;
    }

    const std::size_t bytesPerSample = static_cast<std::size_t>(bitsPerSample / 8u);
    const std::size_t totalSamples = pcmBytes / bytesPerSample;
    const std::size_t alignedSamples = (totalSamples / numChannels) * numChannels;
    if (alignedSamples == 0u) {
        if (outError) *outError = "WAV data chunk contains zero frames";
        return false;
    }

    outClip.sampleRate = sampleRate;
    outClip.channels = numChannels;
    outClip.samples.resize(alignedSamples);

    if (isPcm8) {
        for (std::size_t i = 0; i < alignedSamples; ++i) {
            outClip.samples[i] = (static_cast<float>(pcmPtr[i]) - 128.0f) / 128.0f;
        }
    } else if (isPcm16) {
        for (std::size_t i = 0; i < alignedSamples; ++i) {
            const std::int16_t s = static_cast<std::int16_t>(ReadLe16(pcmPtr + i * 2u));
            outClip.samples[i] = static_cast<float>(s) / 32768.0f;
        }
    } else {
        for (std::size_t i = 0; i < alignedSamples; ++i) {
            float f = 0.0f;
            std::memcpy(&f, pcmPtr + i * 4u, sizeof(f));
            outClip.samples[i] = ClampFloat(f, -1.0f, 1.0f);
        }
    }
    return true;
}

[[nodiscard]] AudioClip SynthesizeToneClip(
    std::string key,
    float frequencyHz,
    float durationSeconds,
    std::uint32_t sampleRate,
    float amplitude) {
    AudioClip clip{};
    clip.key = std::move(key);
    clip.sampleRate = sampleRate == 0u ? 44100u : sampleRate;
    clip.channels = 1u;

    const float safeFreq = ClampFloat(frequencyHz, 20.0f, 20000.0f);
    const float safeDur = ClampFloat(durationSeconds, 0.01f, 30.0f);
    const float safeAmp = ClampFloat(amplitude, 0.0f, 1.0f);
    const std::size_t frames = std::max<std::size_t>(
        1u,
        static_cast<std::size_t>(std::lround(static_cast<double>(safeDur) * static_cast<double>(clip.sampleRate))));
    clip.samples.resize(frames);

    const double phaseInc = 2.0 * static_cast<double>(kPi) * static_cast<double>(safeFreq) /
                            static_cast<double>(clip.sampleRate);
    for (std::size_t i = 0; i < frames; ++i) {
        clip.samples[i] = static_cast<float>(std::sin(phaseInc * static_cast<double>(i))) * safeAmp;
    }
    return clip;
}

} // namespace

// Ring-buffered Ogg Vorbis stream (<64 KB decoded PCM window at any time!)
struct AudioEngine::OggStreamState {
    static constexpr std::size_t kChunkFrames = 2048u; // ~16 KB float32 stereo

    std::vector<std::uint8_t> encodedBytes;
    std::size_t readCursor = 0u;
    OggVorbis_File vf{};
    bool vfOpen = false;
    std::uint32_t sampleRate = 44100u;
    std::uint16_t channels = 2u;

    std::vector<float> windowSamples; // interleaved
    std::uint64_t windowStartFrame = 0u;
    std::size_t windowFrameCount = 0u;
    bool reachedEof = false;

    ~OggStreamState() {
        if (vfOpen) {
            ov_clear(&vf);
            vfOpen = false;
        }
    }

    static std::size_t MemRead(void* ptr, std::size_t size, std::size_t nmemb, void* datasource) noexcept {
        auto* s = static_cast<OggStreamState*>(datasource);
        if (!s || size == 0u || nmemb == 0u || s->readCursor >= s->encodedBytes.size()) return 0u;
        const std::size_t avail = s->encodedBytes.size() - s->readCursor;
        const std::size_t want = size * nmemb;
        const std::size_t toCopy = ( std::min )(avail, want);
        const std::size_t items = toCopy / size;
        if (items == 0u) return 0u;
        std::memcpy(ptr, s->encodedBytes.data() + s->readCursor, items * size);
        s->readCursor += items * size;
        return items;
    }

    static int MemSeek(void* datasource, ogg_int64_t offset, int whence) noexcept {
        auto* s = static_cast<OggStreamState*>(datasource);
        if (!s) return -1;
        ogg_int64_t next = 0;
        if (whence == SEEK_SET) next = offset;
        else if (whence == SEEK_CUR) next = static_cast<ogg_int64_t>(s->readCursor) + offset;
        else if (whence == SEEK_END) next = static_cast<ogg_int64_t>(s->encodedBytes.size()) + offset;
        else return -1;
        if (next < 0 || static_cast<std::size_t>(next) > s->encodedBytes.size()) return -1;
        s->readCursor = static_cast<std::size_t>(next);
        return 0;
    }

    static int MemClose(void*) noexcept { return 0; }

    static long MemTell(void* datasource) noexcept {
        auto* s = static_cast<OggStreamState*>(datasource);
        return s ? static_cast<long>(s->readCursor) : -1L;
    }

    bool OpenFromMemory(std::vector<std::uint8_t> bytes) {
        if (vfOpen) {
            ov_clear(&vf);
            vfOpen = false;
        }
        encodedBytes = std::move(bytes);
        readCursor = 0u;
        ov_callbacks cb{};
        cb.read_func = &OggStreamState::MemRead;
        cb.seek_func = &OggStreamState::MemSeek;
        cb.close_func = &OggStreamState::MemClose;
        cb.tell_func = &OggStreamState::MemTell;
        if (ov_open_callbacks(this, &vf, nullptr, 0, cb) != 0) {
            return false;
        }
        vfOpen = true;
        const vorbis_info* vi = ov_info(&vf, -1);
        if (!vi || vi->channels <= 0 || vi->rate <= 0) {
            ov_clear(&vf);
            vfOpen = false;
            return false;
        }
        sampleRate = static_cast<std::uint32_t>(vi->rate);
        channels = static_cast<std::uint16_t>(vi->channels >= 2 ? 2 : 1);
        windowSamples.reserve(kChunkFrames * channels);
        windowStartFrame = 0u;
        windowFrameCount = 0u;
        reachedEof = false;
        return DecodeNextWindow();
    }

    bool Rewind() {
        if (!vfOpen) return false;
        if (ov_pcm_seek(&vf, 0) != 0) return false;
        windowStartFrame = 0u;
        windowFrameCount = 0u;
        reachedEof = false;
        return DecodeNextWindow();
    }

    bool DecodeNextWindow() {
        if (!vfOpen) return false;
        windowStartFrame += windowFrameCount;
        windowSamples.assign(kChunkFrames * channels, 0.0f);
        std::size_t collected = 0u;
        while (collected < kChunkFrames) {
            float** pcmChannels = nullptr;
            int bitstream = 0;
            const long got = ov_read_float(
                &vf,
                &pcmChannels,
                static_cast<int>(kChunkFrames - collected),
                &bitstream);
            if (got <= 0) {
                reachedEof = true;
                break;
            }
            const vorbis_info* vi = ov_info(&vf, bitstream);
            const int srcCh = vi ? vi->channels : static_cast<int>(channels);
            for (long i = 0; i < got; ++i) {
                if (channels == 1u) {
                    windowSamples[collected + static_cast<std::size_t>(i)] =
                        ClampFloat(pcmChannels[0][i], -1.0f, 1.0f);
                } else {
                    const float l = pcmChannels[0][i];
                    const float r = srcCh >= 2 ? pcmChannels[1][i] : l;
                    windowSamples[(collected + static_cast<std::size_t>(i)) * 2u + 0u] = ClampFloat(l, -1.0f, 1.0f);
                    windowSamples[(collected + static_cast<std::size_t>(i)) * 2u + 1u] = ClampFloat(r, -1.0f, 1.0f);
                }
            }
            collected += static_cast<std::size_t>(got);
        }
        windowFrameCount = collected;
        return collected > 0u;
    }

    bool SampleFrame(double globalFramePos, bool loop, float& outL, float& outR) {
        outL = 0.0f;
        outR = 0.0f;
        if (!vfOpen) return false;

        std::uint64_t targetFrame = static_cast<std::uint64_t>(std::max(0.0, globalFramePos));
        while (windowFrameCount > 0u && targetFrame >= windowStartFrame + windowFrameCount) {
            if (!DecodeNextWindow()) {
                if (loop && Rewind()) {
                    targetFrame = 0u;
                    break;
                }
                return false;
            }
        }
        if (windowFrameCount == 0u) {
            if (loop && Rewind()) {
                targetFrame = 0u;
            } else {
                return false;
            }
        }
        const std::size_t localIdx = (targetFrame >= windowStartFrame)
            ? static_cast<std::size_t>(std::min<std::uint64_t>(targetFrame - windowStartFrame, windowFrameCount - 1u))
            : 0u;
        if (channels == 1u) {
            outL = outR = windowSamples[localIdx];
        } else {
            outL = windowSamples[localIdx * 2u + 0u];
            outR = windowSamples[localIdx * 2u + 1u];
        }
        return true;
    }
};

AudioEngine::AudioEngine() = default;

AudioEngine::~AudioEngine() noexcept {
    Shutdown();
}

bool AudioEngine::Initialize(
    std::uint32_t outputSampleRate,
    bool enableHardwareOutput,
    AudioBackendKind preferredBackend) {
    Shutdown();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        outputSampleRate_ = outputSampleRate == 0u ? 44100u : outputSampleRate;
        currentBgmDuckEnvelope_ = 1.0f;
        initialized_ = true;
    }
    auto pullThunk = [](void* ud, float* outStereo, std::size_t frames) {
        static_cast<AudioEngine*>(ud)->MixBlock(outStereo, frames);
    };
    if (enableHardwareOutput && preferredBackend != AudioBackendKind::Headless) {
        std::uint32_t actualRate = outputSampleRate_;
        auto backend = CreateAudioBackend(preferredBackend);
        if (backend && backend->Start(outputSampleRate_, pullThunk, this, &actualRate)) {
            std::lock_guard<std::mutex> lock(mutex_);
            outputSampleRate_ = actualRate;
            audioBackend_ = std::move(backend);
            return true;
        }
        if (preferredBackend == AudioBackendKind::Wasapi) {
            auto fallback = CreateAudioBackend(AudioBackendKind::WinMM);
            if (fallback && fallback->Start(outputSampleRate_, pullThunk, this, &actualRate)) {
                std::lock_guard<std::mutex> lock(mutex_);
                outputSampleRate_ = actualRate;
                audioBackend_ = std::move(fallback);
                return true;
            }
        }
    }
    audioBackend_ = CreateAudioBackend(AudioBackendKind::Headless);
    return true;
}

void AudioEngine::Shutdown() noexcept {
    if (audioBackend_) {
        audioBackend_->Stop();
        audioBackend_.reset();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    voices_.clear();
    initialized_ = false;
}

bool AudioEngine::IsHardwareOutputActive() const noexcept {
    return audioBackend_ != nullptr && audioBackend_->IsActive();
}

std::string_view AudioEngine::ActiveBackendName() const noexcept {
    return audioBackend_ ? audioBackend_->BackendName() : std::string_view{"HeadlessMixer"};
}

bool AudioEngine::LoadWavFromMemory(
    const std::uint8_t* bytes,
    std::size_t byteSize,
    const std::string& clipKey,
    std::string* outError) {
    if (clipKey.empty()) {
        if (outError) *outError = "Clip key must not be empty";
        return false;
    }
    AudioClip clip{};
    if (!DecodeWavBytes(bytes, byteSize, clip, outError)) {
        return false;
    }
    clip.key = clipKey;
    std::lock_guard<std::mutex> lock(mutex_);
    clips_[clipKey] = std::move(clip);
    return true;
}

bool AudioEngine::LoadWavFile(
    const std::filesystem::path& filePath,
    const std::string& clipKey,
    std::string* outError) {
    std::ifstream in(filePath, std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
        if (outError) *outError = "Failed to open WAV file: " + filePath.string();
        return false;
    }
    const std::streamoff fileSize = in.tellg();
    if (fileSize < 12) {
        if (outError) *outError = "WAV file too small: " + filePath.string();
        return false;
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(fileSize));
    in.seekg(0, std::ios::beg);
    in.read(reinterpret_cast<char*>(bytes.data()), fileSize);
    if (!in.good()) {
        if (outError) *outError = "Failed reading WAV file: " + filePath.string();
        return false;
    }
    const std::string effectiveKey = clipKey.empty() ? filePath.generic_string() : clipKey;
    return LoadWavFromMemory(bytes.data(), bytes.size(), effectiveKey, outError);
}

bool AudioEngine::LoadOggFromMemory(
    const std::uint8_t* bytes,
    std::size_t byteSize,
    const std::string& clipKey,
    std::string* outError) {
    if (!bytes || byteSize < 28u || clipKey.empty()) {
        if (outError) *outError = "Invalid Ogg Vorbis input";
        return false;
    }
    OggStreamState st;
    if (!st.OpenFromMemory(std::vector<std::uint8_t>(bytes, bytes + byteSize))) {
        if (outError) *outError = "Failed to open Ogg Vorbis bitstream";
        return false;
    }
    AudioClip clip{};
    clip.key = clipKey;
    clip.sampleRate = st.sampleRate;
    clip.channels = st.channels;
    do {
        clip.samples.insert(
            clip.samples.end(),
            st.windowSamples.begin(),
            st.windowSamples.begin() + static_cast<std::ptrdiff_t>(st.windowFrameCount * st.channels));
    } while (!st.reachedEof && st.DecodeNextWindow());

    if (!clip.Valid()) {
        if (outError) *outError = "Ogg Vorbis contained zero PCM frames";
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    clips_[clipKey] = std::move(clip);
    return true;
}

bool AudioEngine::LoadOggFile(
    const std::filesystem::path& filePath,
    const std::string& clipKey,
    std::string* outError) {
    std::ifstream in(filePath, std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
        if (outError) *outError = "Failed to open OGG file: " + filePath.string();
        return false;
    }
    const std::streamoff sz = in.tellg();
    if (sz < 28) return false;
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
    in.seekg(0, std::ios::beg);
    in.read(reinterpret_cast<char*>(bytes.data()), sz);
    if (!in.good()) return false;
    return LoadOggFromMemory(bytes.data(), bytes.size(), clipKey.empty() ? filePath.generic_string() : clipKey, outError);
}

AudioVoiceId AudioEngine::PlayStreamingOggMemory(
    std::vector<std::uint8_t> oggBytes,
    const AudioPlayOptions& opts) {
    auto stream = std::make_shared<OggStreamState>();
    if (!stream->OpenFromMemory(std::move(oggBytes))) {
        return 0u;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    Voice v{};
    v.id = nextVoiceId_++;
    v.oggStream = std::move(stream);
    v.playheadFrames = 0.0;
    v.volume = ClampFloat(opts.volume, 0.0f, 4.0f);
    v.pitch = ClampFloat(opts.pitch, 0.05f, 8.0f);
    v.loop = opts.loop;
    v.bus = opts.bus;
    v.spatial = opts.spatial;
    v.position = opts.position;
    v.minDistance = std::max(0.01f, opts.minDistance);
    v.maxDistance = std::max(v.minDistance + 0.01f, opts.maxDistance);
    voices_.push_back(std::move(v));
    return voices_.back().id;
}

AudioVoiceId AudioEngine::PlayStreamingOggFile(
    const std::filesystem::path& filePath,
    const AudioPlayOptions& opts) {
    std::ifstream in(filePath, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return 0u;
    const std::streamoff sz = in.tellg();
    if (sz < 28) return 0u;
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
    in.seekg(0, std::ios::beg);
    in.read(reinterpret_cast<char*>(bytes.data()), sz);
    if (!in.good()) return 0u;
    return PlayStreamingOggMemory(std::move(bytes), opts);
}

std::vector<std::uint8_t> AudioEngine::EncodeOggVorbis(
    const float* interleavedSamples,
    std::size_t frameCount,
    std::uint16_t channels,
    std::uint32_t sampleRate,
    float quality) {
    if (!interleavedSamples || frameCount == 0u || (channels != 1u && channels != 2u) || sampleRate == 0u) {
        return {};
    }
    vorbis_info vi{};
    vorbis_info_init(&vi);
    if (vorbis_encode_init_vbr(&vi, static_cast<long>(channels), static_cast<long>(sampleRate), std::clamp(quality, -0.1f, 1.0f)) != 0) {
        vorbis_info_clear(&vi);
        return {};
    }
    vorbis_comment vc{};
    vorbis_comment_init(&vc);
    vorbis_comment_add_tag(&vc, "ENCODER", "AeroEngine");

    vorbis_dsp_state vd{};
    vorbis_block vb{};
    vorbis_analysis_init(&vd, &vi);
    vorbis_block_init(&vd, &vb);

    ogg_stream_state os{};
    ogg_stream_init(&os, 0xAE2026);

    std::vector<std::uint8_t> out;
    auto flushPages = [&](bool force) {
        ogg_page og{};
        while (force ? (ogg_stream_flush(&os, &og) != 0) : (ogg_stream_pageout(&os, &og) != 0)) {
            out.insert(out.end(), og.header, og.header + og.header_len);
            out.insert(out.end(), og.body, og.body + og.body_len);
        }
    };

    ogg_packet hdr{}, hdrComm{}, hdrCode{};
    vorbis_analysis_headerout(&vd, &vc, &hdr, &hdrComm, &hdrCode);
    ogg_stream_packetin(&os, &hdr);
    ogg_stream_packetin(&os, &hdrComm);
    ogg_stream_packetin(&os, &hdrCode);
    flushPages(true);

    std::size_t cursor = 0u;
    constexpr std::size_t kStep = 1024u;
    while (cursor < frameCount) {
        const std::size_t n = ( std::min )(kStep, frameCount - cursor);
        float** buf = vorbis_analysis_buffer(&vd, static_cast<int>(n));
        for (std::size_t i = 0; i < n; ++i) {
            if (channels == 1u) {
                buf[0][i] = interleavedSamples[cursor + i];
            } else {
                buf[0][i] = interleavedSamples[(cursor + i) * 2u + 0u];
                buf[1][i] = interleavedSamples[(cursor + i) * 2u + 1u];
            }
        }
        vorbis_analysis_wrote(&vd, static_cast<int>(n));
        cursor += n;

        while (vorbis_analysis_blockout(&vd, &vb) == 1) {
            vorbis_analysis(&vb, nullptr);
            vorbis_bitrate_addblock(&vb);
            ogg_packet op{};
            while (vorbis_bitrate_flushpacket(&vd, &op)) {
                ogg_stream_packetin(&os, &op);
                flushPages(false);
            }
        }
    }
    vorbis_analysis_wrote(&vd, 0);
    while (vorbis_analysis_blockout(&vd, &vb) == 1) {
        vorbis_analysis(&vb, nullptr);
        vorbis_bitrate_addblock(&vb);
        ogg_packet op{};
        while (vorbis_bitrate_flushpacket(&vd, &op)) {
            ogg_stream_packetin(&os, &op);
            flushPages(false);
        }
    }
    flushPages(true);

    ogg_stream_clear(&os);
    vorbis_block_clear(&vb);
    vorbis_dsp_clear(&vd);
    vorbis_comment_clear(&vc);
    vorbis_info_clear(&vi);
    return out;
}

bool AudioEngine::LoadQoaFromMemory(
    const std::uint8_t* bytes,
    std::size_t byteSize,
    const std::string& clipKey,
    std::string* outError) {
    if (!bytes || byteSize < 16u || clipKey.empty()) {
        if (outError) *outError = "QOA buffer too small";
        return false;
    }
    qoa_desc desc{};
    short* pcm = qoa_decode(bytes, static_cast<int>(byteSize), &desc);
    if (!pcm || desc.samples == 0u || (desc.channels != 1u && desc.channels != 2u)) {
        if (pcm) std::free(pcm);
        if (outError) *outError = "Failed to decode QOA audio";
        return false;
    }
    AudioClip clip{};
    clip.key = clipKey;
    clip.sampleRate = desc.samplerate;
    clip.channels = static_cast<std::uint16_t>(desc.channels);
    const std::size_t count = static_cast<std::size_t>(desc.samples) * desc.channels;
    clip.samples.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        clip.samples[i] = static_cast<float>(pcm[i]) / 32768.0f;
    }
    std::free(pcm);
    std::lock_guard<std::mutex> lock(mutex_);
    clips_[clipKey] = std::move(clip);
    return true;
}

std::vector<std::uint8_t> AudioEngine::EncodeQoaPcm16(
    const float* interleavedSamples,
    std::size_t frameCount,
    std::uint16_t channels,
    std::uint32_t sampleRate) {
    if (!interleavedSamples || frameCount == 0u || (channels != 1u && channels != 2u) || sampleRate == 0u) {
        return {};
    }
    std::vector<short> pcm(frameCount * channels);
    for (std::size_t i = 0; i < pcm.size(); ++i) {
        pcm[i] = static_cast<short>(std::lround(ClampFloat(interleavedSamples[i], -1.0f, 1.0f) * 32767.0f));
    }
    qoa_desc desc{};
    desc.channels = channels;
    desc.samplerate = sampleRate;
    desc.samples = static_cast<unsigned int>(frameCount);
    unsigned int outLen = 0u;
    void* encoded = qoa_encode(pcm.data(), &desc, &outLen);
    if (!encoded || outLen == 0u) {
        if (encoded) std::free(encoded);
        return {};
    }
    std::vector<std::uint8_t> out(
        static_cast<const std::uint8_t*>(encoded),
        static_cast<const std::uint8_t*>(encoded) + outLen);
    std::free(encoded);
    return out;
}

void AudioEngine::SetBgmDucking(bool enabled, float duckGain) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    bgmDuckingEnabled_ = enabled;
    bgmDuckGain_ = ClampFloat(duckGain, 0.05f, 1.0f);
}

bool AudioEngine::GenerateToneClip(
    const std::string& clipKey,
    float frequencyHz,
    float durationSeconds,
    std::uint32_t sampleRate,
    float amplitude) {
    if (clipKey.empty()) return false;
    AudioClip clip = SynthesizeToneClip(clipKey, frequencyHz, durationSeconds, sampleRate, amplitude);
    std::lock_guard<std::mutex> lock(mutex_);
    clips_[clipKey] = std::move(clip);
    return true;
}

std::vector<std::uint8_t> AudioEngine::EncodeWavPcm16(
    const float* interleavedSamples,
    std::size_t frameCount,
    std::uint16_t channels,
    std::uint32_t sampleRate) {
    if (!interleavedSamples || frameCount == 0u || (channels != 1u && channels != 2u) || sampleRate == 0u) {
        return {};
    }
    const std::uint32_t sampleCount = static_cast<std::uint32_t>(frameCount * channels);
    const std::uint32_t dataBytes = sampleCount * 2u;
    const std::uint32_t riffSize = 36u + dataBytes;
    const std::uint16_t blockAlign = static_cast<std::uint16_t>(channels * 2u);
    const std::uint32_t byteRate = sampleRate * blockAlign;

    std::vector<std::uint8_t> out;
    out.reserve(44u + dataBytes);
    const char riffTag[4] = {'R', 'I', 'F', 'F'};
    const char waveTag[4] = {'W', 'A', 'V', 'E'};
    const char fmtTag[4] = {'f', 'm', 't', ' '};
    const char dataTag[4] = {'d', 'a', 't', 'a'};

    out.insert(out.end(), riffTag, riffTag + 4);
    WriteLe32(out, riffSize);
    out.insert(out.end(), waveTag, waveTag + 4);

    out.insert(out.end(), fmtTag, fmtTag + 4);
    WriteLe32(out, 16u);
    WriteLe16(out, 1u); // PCM
    WriteLe16(out, channels);
    WriteLe32(out, sampleRate);
    WriteLe32(out, byteRate);
    WriteLe16(out, blockAlign);
    WriteLe16(out, 16u);

    out.insert(out.end(), dataTag, dataTag + 4);
    WriteLe32(out, dataBytes);
    for (std::size_t i = 0; i < sampleCount; ++i) {
        const float c = ClampFloat(interleavedSamples[i], -1.0f, 1.0f);
        const std::int16_t s = static_cast<std::int16_t>(std::lround(c * 32767.0f));
        WriteLe16(out, static_cast<std::uint16_t>(s));
    }
    return out;
}

bool AudioEngine::HasClip(const std::string& clipKey) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return clips_.find(clipKey) != clips_.end();
}

const AudioClip* AudioEngine::FindClip(const std::string& clipKey) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = clips_.find(clipKey);
    return it != clips_.end() ? &it->second : nullptr;
}

void AudioEngine::UnloadClip(const std::string& clipKey) {
    std::lock_guard<std::mutex> lock(mutex_);
    clips_.erase(clipKey);
}

void AudioEngine::ClearClips() {
    std::lock_guard<std::mutex> lock(mutex_);
    clips_.clear();
}

void AudioEngine::SetBusVolume(AudioBus bus, float volume) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    busVolumes_[static_cast<std::size_t>(bus)] = ClampFloat(volume, 0.0f, 2.0f);
}

bool AudioEngine::ParseBusName(std::string_view busName, AudioBus& outBus) noexcept {
    if (EqualsIgnoreCase(busName, "Master")) {
        outBus = AudioBus::Master;
        return true;
    }
    if (EqualsIgnoreCase(busName, "BGM") || EqualsIgnoreCase(busName, "Music")) {
        outBus = AudioBus::BGM;
        return true;
    }
    if (EqualsIgnoreCase(busName, "SFX") || EqualsIgnoreCase(busName, "Effects")) {
        outBus = AudioBus::SFX;
        return true;
    }
    if (EqualsIgnoreCase(busName, "Voice") || EqualsIgnoreCase(busName, "Dialogue")) {
        outBus = AudioBus::Voice;
        return true;
    }
    if (EqualsIgnoreCase(busName, "UI")) {
        outBus = AudioBus::UI;
        return true;
    }
    return false;
}

bool AudioEngine::SetBusVolume(std::string_view busName, float volume) noexcept {
    AudioBus bus = AudioBus::Master;
    if (!ParseBusName(busName, bus)) return false;
    SetBusVolume(bus, volume);
    return true;
}

float AudioEngine::GetBusVolume(AudioBus bus) const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return busVolumes_[static_cast<std::size_t>(bus)];
}

void AudioEngine::SetListener(const AudioListener& listener) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    listener_ = listener;
}

void AudioEngine::SetListenerTransform(AudioVec3 position, AudioVec3 forward, AudioVec3 up) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    listener_.position = position;
    listener_.forward = NormalizeVec3(forward, {0.0f, 0.0f, -1.0f});
    listener_.up = NormalizeVec3(up, {0.0f, 1.0f, 0.0f});
}

AudioListener AudioEngine::Listener() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return listener_;
}

bool AudioEngine::EnsureClipLoadedLocked(const std::string& clipPathOrKey) {
    if (clipPathOrKey.empty()) return false;
    if (clips_.find(clipPathOrKey) != clips_.end()) return true;

    // Procedural "tone:<freqHz>[:<durationSec>]" shortcut
    if (clipPathOrKey.rfind("tone:", 0u) == 0u) {
        const std::string spec = clipPathOrKey.substr(5u);
        const std::size_t colon = spec.find(':');
        const float freq = colon == std::string::npos
            ? static_cast<float>(std::atof(spec.c_str()))
            : static_cast<float>(std::atof(spec.substr(0u, colon).c_str()));
        const float dur = colon == std::string::npos
            ? 0.25f
            : static_cast<float>(std::atof(spec.substr(colon + 1u).c_str()));
        clips_[clipPathOrKey] = SynthesizeToneClip(
            clipPathOrKey,
            freq > 0.0f ? freq : 440.0f,
            dur > 0.0f ? dur : 0.25f,
            outputSampleRate_,
            0.5f);
        return true;
    }

    // Attempt disk WAV load if file exists
    std::error_code ec;
    const std::filesystem::path p(clipPathOrKey);
    if (std::filesystem::is_regular_file(p, ec)) {
        std::ifstream in(p, std::ios::binary | std::ios::ate);
        if (in.is_open()) {
            const std::streamoff sz = in.tellg();
            if (sz >= 12) {
                std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
                in.seekg(0, std::ios::beg);
                in.read(reinterpret_cast<char*>(bytes.data()), sz);
                AudioClip loaded{};
                if (in.good()) {
                    if (DecodeWavBytes(bytes.data(), bytes.size(), loaded, nullptr)) {
                        loaded.key = clipPathOrKey;
                        clips_[clipPathOrKey] = std::move(loaded);
                        return true;
                    }
                    if (bytes.size() >= 28u && std::memcmp(bytes.data(), "OggS", 4u) == 0) {
                        OggStreamState st;
                        if (st.OpenFromMemory(bytes)) {
                            loaded.key = clipPathOrKey;
                            loaded.sampleRate = st.sampleRate;
                            loaded.channels = st.channels;
                            do {
                                loaded.samples.insert(
                                    loaded.samples.end(),
                                    st.windowSamples.begin(),
                                    st.windowSamples.begin() + static_cast<std::ptrdiff_t>(st.windowFrameCount * st.channels));
                            } while (!st.reachedEof && st.DecodeNextWindow());
                            if (loaded.Valid()) {
                                clips_[clipPathOrKey] = std::move(loaded);
                                return true;
                            }
                        }
                    }
                    if (bytes.size() >= 16u && std::memcmp(bytes.data(), "qoaf", 4u) == 0) {
                        qoa_desc qd{};
                        short* pcm = qoa_decode(bytes.data(), static_cast<int>(bytes.size()), &qd);
                        if (pcm && qd.samples > 0u) {
                            loaded.key = clipPathOrKey;
                            loaded.sampleRate = qd.samplerate;
                            loaded.channels = static_cast<std::uint16_t>(qd.channels);
                            const std::size_t cnt = static_cast<std::size_t>(qd.samples) * qd.channels;
                            loaded.samples.resize(cnt);
                            for (std::size_t k = 0; k < cnt; ++k) loaded.samples[k] = static_cast<float>(pcm[k]) / 32768.0f;
                            std::free(pcm);
                            clips_[clipPathOrKey] = std::move(loaded);
                            return true;
                        }
                        if (pcm) std::free(pcm);
                    }
                }
            }
        }
    }

    // Fallback procedural beep so headless/script tests playing logical clip names remain deterministic
    clips_[clipPathOrKey] = SynthesizeToneClip(clipPathOrKey, 440.0f, 0.2f, outputSampleRate_, 0.35f);
    return true;
}

AudioVoiceId AudioEngine::Play(const std::string& clipPathOrKey, const AudioPlayOptions& opts) {
    if (clipPathOrKey.empty()) return 0u;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!EnsureClipLoadedLocked(clipPathOrKey)) return 0u;

    Voice v{};
    v.id = nextVoiceId_++;
    v.clipKey = clipPathOrKey;
    v.playheadFrames = 0.0;
    v.volume = ClampFloat(opts.volume, 0.0f, 4.0f);
    v.pitch = ClampFloat(opts.pitch, 0.05f, 8.0f);
    v.loop = opts.loop;
    v.bus = opts.bus;
    v.spatial = opts.spatial;
    v.position = opts.position;
    v.minDistance = std::max(0.01f, opts.minDistance);
    v.maxDistance = std::max(v.minDistance + 0.01f, opts.maxDistance);
    voices_.push_back(std::move(v));
    return voices_.back().id;
}

AudioVoiceId AudioEngine::Play(const std::string& clipPathOrKey, float volume, bool loop, AudioBus bus) {
    AudioPlayOptions opts{};
    opts.volume = volume;
    opts.loop = loop;
    opts.bus = bus;
    opts.spatial = false;
    return Play(clipPathOrKey, opts);
}

AudioVoiceId AudioEngine::Play2D(
    const std::string& clipPathOrKey,
    float x,
    float y,
    float volume,
    float maxDistance,
    bool loop,
    AudioBus bus) {
    return Play3D(clipPathOrKey, x, y, 0.0f, volume, maxDistance, loop, bus);
}

AudioVoiceId AudioEngine::Play3D(
    const std::string& clipPathOrKey,
    float x,
    float y,
    float z,
    float volume,
    float maxDistance,
    bool loop,
    AudioBus bus) {
    AudioPlayOptions opts{};
    opts.volume = volume;
    opts.loop = loop;
    opts.bus = bus;
    opts.spatial = true;
    opts.position = {x, y, z};
    opts.minDistance = 1.0f;
    opts.maxDistance = std::max(1.01f, maxDistance);
    return Play(clipPathOrKey, opts);
}

bool AudioEngine::Stop(AudioVoiceId voiceId) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = std::find_if(voices_.begin(), voices_.end(), [voiceId](const Voice& v) {
        return v.id == voiceId;
    });
    if (it == voices_.end()) return false;
    voices_.erase(it);
    return true;
}

void AudioEngine::StopAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    voices_.clear();
}

bool AudioEngine::SetVoiceVolume(AudioVoiceId voiceId, float volume) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& v : voices_) {
        if (v.id == voiceId) {
            v.volume = ClampFloat(volume, 0.0f, 4.0f);
            return true;
        }
    }
    return false;
}

bool AudioEngine::SetVoicePitch(AudioVoiceId voiceId, float pitch) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& v : voices_) {
        if (v.id == voiceId) {
            v.pitch = ClampFloat(pitch, 0.05f, 8.0f);
            return true;
        }
    }
    return false;
}

bool AudioEngine::SetVoicePosition(AudioVoiceId voiceId, AudioVec3 position) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& v : voices_) {
        if (v.id == voiceId) {
            v.position = position;
            return true;
        }
    }
    return false;
}

bool AudioEngine::IsVoicePlaying(AudioVoiceId voiceId) const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& v : voices_) {
        if (v.id == voiceId) return true;
    }
    return false;
}

std::size_t AudioEngine::ActiveVoiceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return voices_.size();
}

void AudioEngine::MixBlock(float* interleavedStereoOut, std::size_t frameCount) {
    if (!interleavedStereoOut || frameCount == 0u) return;
    std::memset(interleavedStereoOut, 0, frameCount * 2u * sizeof(float));

    std::lock_guard<std::mutex> lock(mutex_);
    if (voices_.empty()) return;

    const float masterVol = busVolumes_[static_cast<std::size_t>(AudioBus::Master)];
    bool anyVoiceBusActive = false;
    for (const auto& v : voices_) {
        if (v.bus == AudioBus::Voice && v.volume > 0.01f) {
            anyVoiceBusActive = true;
            break;
        }
    }
    const float targetDuck = (bgmDuckingEnabled_ && anyVoiceBusActive) ? bgmDuckGain_ : 1.0f;
    currentBgmDuckEnvelope_ += (targetDuck - currentBgmDuckEnvelope_) * 0.35f;

    const AudioVec3 fwd = NormalizeVec3(listener_.forward, {0.0f, 0.0f, -1.0f});
    const AudioVec3 up = NormalizeVec3(listener_.up, {0.0f, 1.0f, 0.0f});
    const AudioVec3 right = NormalizeVec3(CrossVec3(fwd, up), {1.0f, 0.0f, 0.0f});

    std::size_t writeIdx = 0u;
    for (std::size_t vi = 0; vi < voices_.size(); ++vi) {
        Voice& voice = voices_[vi];
        const AudioClip* clipPtr = nullptr;
        std::uint32_t srcRate = outputSampleRate_;
        std::uint16_t srcChannels = 2u;
        std::size_t clipFrames = 0u;

        if (voice.oggStream) {
            srcRate = voice.oggStream->sampleRate;
            srcChannels = voice.oggStream->channels;
        } else {
            const auto clipIt = clips_.find(voice.clipKey);
            if (clipIt == clips_.end() || !clipIt->second.Valid()) {
                continue;
            }
            clipPtr = &clipIt->second;
            srcRate = clipPtr->sampleRate;
            srcChannels = clipPtr->channels;
            clipFrames = clipPtr->FrameCount();
            if (clipFrames == 0u) continue;
        }

        const float busVol = (voice.bus == AudioBus::Master)
            ? 1.0f
            : busVolumes_[static_cast<std::size_t>(voice.bus)];
        const float duckMul = (voice.bus == AudioBus::BGM) ? currentBgmDuckEnvelope_ : 1.0f;
        float totalGain = voice.volume * busVol * duckMul * masterVol;
        float leftPanGain = 1.0f;
        float rightPanGain = 1.0f;

        if (voice.spatial) {
            const AudioVec3 toVoice{
                voice.position.x - listener_.position.x,
                voice.position.y - listener_.position.y,
                voice.position.z - listener_.position.z};
            const float dist = std::sqrt(DotVec3(toVoice, toVoice));

            float attenuation = 1.0f;
            if (dist >= voice.maxDistance) {
                attenuation = 0.0f;
            } else if (dist > voice.minDistance) {
                attenuation = 1.0f - (dist - voice.minDistance) / (voice.maxDistance - voice.minDistance);
            }
            totalGain *= ClampFloat(attenuation, 0.0f, 1.0f);

            float pan = 0.0f;
            if (dist > 1e-5f) {
                const AudioVec3 dir{toVoice.x / dist, toVoice.y / dist, toVoice.z / dist};
                pan = ClampFloat(DotVec3(dir, right), -1.0f, 1.0f);
            }
            // Constant-power stereo panning: pan=-1 -> (1, 0), pan=0 -> (0.707, 0.707), pan=+1 -> (0, 1)
            const float angle = (pan + 1.0f) * (kPi * 0.25f);
            leftPanGain = std::cos(angle);
            rightPanGain = std::sin(angle);
        }

        const double step = (static_cast<double>(srcRate) / static_cast<double>(outputSampleRate_)) *
                            static_cast<double>(voice.pitch);

        bool finished = false;
        if (voice.oggStream) {
            for (std::size_t f = 0; f < frameCount; ++f) {
                float sL = 0.0f;
                float sR = 0.0f;
                if (!voice.oggStream->SampleFrame(voice.playheadFrames, voice.loop, sL, sR)) {
                    finished = true;
                    break;
                }
                if (voice.loop && voice.playheadFrames > 0.0 && voice.oggStream->windowStartFrame == 0u &&
                    static_cast<std::uint64_t>(voice.playheadFrames) >= voice.oggStream->windowFrameCount) {
                    voice.playheadFrames = std::fmod(voice.playheadFrames, static_cast<double>(std::max<std::size_t>(1u, voice.oggStream->windowFrameCount)));
                }
                if (totalGain > 1e-6f) {
                    if (voice.spatial) {
                        const float mono = 0.5f * (sL + sR);
                        interleavedStereoOut[f * 2u + 0u] += mono * totalGain * leftPanGain;
                        interleavedStereoOut[f * 2u + 1u] += mono * totalGain * rightPanGain;
                    } else {
                        interleavedStereoOut[f * 2u + 0u] += sL * totalGain;
                        interleavedStereoOut[f * 2u + 1u] += sR * totalGain;
                    }
                }
                voice.playheadFrames += step;
            }
        } else {
            const AudioClip& clip = *clipPtr;
            for (std::size_t f = 0; f < frameCount; ++f) {
                if (voice.playheadFrames >= static_cast<double>(clipFrames)) {
                    if (voice.loop) {
                        voice.playheadFrames = std::fmod(voice.playheadFrames, static_cast<double>(clipFrames));
                    } else {
                        finished = true;
                        break;
                    }
                }

                if (totalGain > 1e-6f) {
                    const std::size_t i0 = static_cast<std::size_t>(voice.playheadFrames);
                    const std::size_t i1 = (i0 + 1u < clipFrames)
                        ? (i0 + 1u)
                        : (voice.loop ? 0u : i0);
                    const float frac = static_cast<float>(voice.playheadFrames - static_cast<double>(i0));

                    if (srcChannels == 1u) {
                        const float s = clip.samples[i0] * (1.0f - frac) + clip.samples[i1] * frac;
                        interleavedStereoOut[f * 2u + 0u] += s * totalGain * leftPanGain;
                        interleavedStereoOut[f * 2u + 1u] += s * totalGain * rightPanGain;
                    } else {
                        const float sL = clip.samples[i0 * 2u + 0u] * (1.0f - frac) + clip.samples[i1 * 2u + 0u] * frac;
                        const float sR = clip.samples[i0 * 2u + 1u] * (1.0f - frac) + clip.samples[i1 * 2u + 1u] * frac;
                        if (voice.spatial) {
                            const float mono = 0.5f * (sL + sR);
                            interleavedStereoOut[f * 2u + 0u] += mono * totalGain * leftPanGain;
                            interleavedStereoOut[f * 2u + 1u] += mono * totalGain * rightPanGain;
                        } else {
                            interleavedStereoOut[f * 2u + 0u] += sL * totalGain;
                            interleavedStereoOut[f * 2u + 1u] += sR * totalGain;
                        }
                    }
                }

                voice.playheadFrames += step;
            }
        }

        if (!finished) {
            if (writeIdx != vi) {
                voices_[writeIdx] = std::move(voice);
            }
            ++writeIdx;
        }
    }
    voices_.resize(writeIdx);

    for (std::size_t i = 0; i < frameCount * 2u; ++i) {
        interleavedStereoOut[i] = ClampFloat(interleavedStereoOut[i], -1.0f, 1.0f);
    }
}

} // namespace aero_engine

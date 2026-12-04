#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace aero_bridge::shm {

constexpr std::uint32_t kShmMagic = 0x4D485341u; // "ASHM"
constexpr std::uint32_t kShmProtocolVersion = 1u;
constexpr std::uint32_t kCmdRingCapacity = 1024u * 1024u; // 1 MB Studio -> Host SPSC ring
constexpr std::uint32_t kTelRingCapacity = 512u * 1024u;  // 512 KB Host -> Studio SPSC ring

enum class ShmOpCode : std::uint16_t {
    Noop             = 0,
    ResizeViewport   = 1,
    CameraInput      = 2,
    CreateEntity     = 3,
    DestroyEntity    = 4,
    ReparentEntity   = 5,
    AddComponent     = 6,
    RemoveComponent  = 7,
    PatchFieldBinary = 8,
    PatchPropertyStr = 9,
    PaintTileChunk   = 10,
    PreviewGizmoTrs  = 11,
    AssetDragUpdate  = 12,
    TransportControl = 13,
};

#pragma pack(push, 1)
struct ShmPacketHeader {
    std::uint16_t opCode = 0u;
    std::uint16_t reserved = 0u;
    std::uint32_t payloadBytes = 0u;
};

struct ShmPatchFieldBinaryPayload {
    std::uint64_t entityId = 0u;
    std::uint32_t componentTypeHash = 0u;
    std::uint16_t fieldOffset = 0u;
    std::uint16_t byteSize = 0u;
    // Followed immediately by `byteSize` raw bytes
};

struct ShmCameraInputPayload {
    std::uint8_t mode = 0u; // 1=orbit, 2=pan, 3=zoom
    std::uint8_t pad[3]{0, 0, 0};
    float dx = 0.0f;
    float dy = 0.0f;
    float wheel = 0.0f;
};

struct ShmPreviewTrsPayload {
    std::uint64_t entityId = 0u;
    float pos[3]{0.0f, 0.0f, 0.0f};
    float eulerDeg[3]{0.0f, 0.0f, 0.0f};
    float scale[3]{1.0f, 1.0f, 1.0f};
};

struct ShmAssetDragPayload {
    float normX = 0.5f;
    float normY = 0.5f;
    std::uint8_t snapEnabled = 0u;
    std::uint8_t pad[3]{0, 0, 0};
    float gridStep = 0.5f;
};

struct ShmPaintTileChunkPayload {
    std::uint64_t entityId = 0u;
    std::int32_t layerIdx = 0;
    std::int32_t chunkX = 0;
    std::int32_t chunkY = 0;
    std::int32_t chunkSize = 16;
    // Followed immediately by chunkSize * chunkSize * sizeof(std::int32_t) tile IDs
};

struct ShmTransportControlPayload {
    std::uint8_t action = 0u; // 1=Play, 2=Pause, 3=Stop, 4=ToggleEjectCamera
    std::uint8_t keepChanges = 0u;
    std::uint8_t pad[2]{0, 0};
};
#pragma pack(pop)

struct alignas(64) ShmSharedHeader {
    std::uint32_t magic = kShmMagic;
    std::uint32_t version = kShmProtocolVersion;
    std::atomic<std::uint32_t> cmdWritePos{0u};
    std::atomic<std::uint32_t> cmdReadPos{0u};
    std::atomic<std::uint32_t> telWritePos{0u};
    std::atomic<std::uint32_t> telReadPos{0u};

    std::atomic<std::uint64_t> publishedFrameRev{0u};
    std::atomic<std::uint32_t> activeSharedTexSlot{0u};
    std::atomic<std::uint32_t> viewportWidth{640u};
    std::atomic<std::uint32_t> viewportHeight{360u};
    std::atomic<std::uint32_t> runtimeFlags{0u}; // bit0=playing, bit1=paused, bit2=ortho2D, bit3=ejectedCamera

    std::atomic<std::uint64_t> sharedNtHandles[2]{{0u}, {0u}};
    std::atomic<std::uint64_t> xamlReloadGeneration{0u};
    std::atomic<std::uint64_t> processedShmCmdCount{0u};

    float viewMatrix[16]{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1};
    float projMatrix[16]{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1};
    float cameraPos[3]{0.0f, 3.5f, 8.5f};
    float selectionPivotWorld[3]{0.0f, 0.0f, 0.0f};
    float selectionAabbMin[3]{-0.5f, -0.5f, -0.5f};
    float selectionAabbMax[3]{0.5f, 0.5f, 0.5f};
    float raycastDragHitWorld[3]{0.0f, 0.0f, 0.0f};
    float raycastDragHitNormal[3]{0.0f, 1.0f, 0.0f};

    std::atomic<std::uint32_t> liveEntityCount{0u};
    std::atomic<std::uint32_t> rhiDrawCalls{0u};
    float cpuSimMs = 0.0f;
};

struct ShmMemoryLayout {
    ShmSharedHeader header;
    std::uint8_t cmdRing[kCmdRingCapacity];
    std::uint8_t telRing[kTelRingCapacity];
};

// Lock-free Single-Producer Single-Consumer ring helpers
inline bool RingTryPush(
    std::atomic<std::uint32_t>& writePos,
    const std::atomic<std::uint32_t>& readPos,
    std::uint8_t* ringBuf,
    std::uint32_t capacity,
    ShmOpCode op,
    const void* payload,
    std::uint32_t payloadBytes) noexcept {
    const std::uint32_t totalBytes = static_cast<std::uint32_t>(sizeof(ShmPacketHeader)) + payloadBytes;
    if (totalBytes + 8u >= capacity) return false;

    const std::uint32_t w = writePos.load(std::memory_order_relaxed);
    const std::uint32_t r = readPos.load(std::memory_order_acquire);
    const std::uint32_t used = w - r;
    if (used + totalBytes > capacity) return false;

    auto writeContigOrWrap = [&](std::uint32_t logicalPos, const std::uint8_t* src, std::uint32_t len) noexcept {
        const std::uint32_t off = logicalPos % capacity;
        const std::uint32_t first = (off + len <= capacity) ? len : (capacity - off);
        std::memcpy(ringBuf + off, src, first);
        if (first < len) {
            std::memcpy(ringBuf, src + first, len - first);
        }
    };

    ShmPacketHeader hdr{};
    hdr.opCode = static_cast<std::uint16_t>(op);
    hdr.payloadBytes = payloadBytes;
    writeContigOrWrap(w, reinterpret_cast<const std::uint8_t*>(&hdr), sizeof(hdr));
    if (payloadBytes > 0u && payload != nullptr) {
        writeContigOrWrap(w + static_cast<std::uint32_t>(sizeof(hdr)), static_cast<const std::uint8_t*>(payload), payloadBytes);
    }
    writePos.store(w + totalBytes, std::memory_order_release);
    return true;
}

inline bool RingTryPop(
    const std::atomic<std::uint32_t>& writePos,
    std::atomic<std::uint32_t>& readPos,
    const std::uint8_t* ringBuf,
    std::uint32_t capacity,
    ShmOpCode& outOp,
    std::vector<std::uint8_t>& outPayload) {
    const std::uint32_t r = readPos.load(std::memory_order_relaxed);
    const std::uint32_t w = writePos.load(std::memory_order_acquire);
    if (w == r || (w - r) < sizeof(ShmPacketHeader)) {
        return false;
    }

    auto readContigOrWrap = [&](std::uint32_t logicalPos, std::uint8_t* dst, std::uint32_t len) noexcept {
        const std::uint32_t off = logicalPos % capacity;
        const std::uint32_t first = (off + len <= capacity) ? len : (capacity - off);
        std::memcpy(dst, ringBuf + off, first);
        if (first < len) {
            std::memcpy(dst + first, ringBuf, len - first);
        }
    };

    ShmPacketHeader hdr{};
    readContigOrWrap(r, reinterpret_cast<std::uint8_t*>(&hdr), sizeof(hdr));
    const std::uint32_t totalBytes = static_cast<std::uint32_t>(sizeof(ShmPacketHeader)) + hdr.payloadBytes;
    if ((w - r) < totalBytes || hdr.payloadBytes > capacity) {
        readPos.store(w, std::memory_order_release);
        return false;
    }

    outOp = static_cast<ShmOpCode>(hdr.opCode);
    outPayload.resize(hdr.payloadBytes);
    if (hdr.payloadBytes > 0u) {
        readContigOrWrap(r + static_cast<std::uint32_t>(sizeof(hdr)), outPayload.data(), hdr.payloadBytes);
    }
    readPos.store(r + totalBytes, std::memory_order_release);
    return true;
}

class ShmChannel {
public:
    ShmChannel() = default;
    ~ShmChannel() noexcept { Close(); }
    ShmChannel(const ShmChannel&) = delete;
    ShmChannel& operator=(const ShmChannel&) = delete;

    bool CreateHost(std::string_view shmName) noexcept {
        Close();
        name_ = std::string(shmName);
#ifdef _WIN32
        const std::string mapName = "Local\\" + name_;
        const std::string evtName = "Local\\" + name_ + "_wake";
        hMap_ = CreateFileMappingA(
            INVALID_HANDLE_VALUE,
            nullptr,
            PAGE_READWRITE,
            0,
            static_cast<DWORD>(sizeof(ShmMemoryLayout)),
            mapName.c_str());
        if (!hMap_) return false;
        const bool alreadyExisted = (GetLastError() == ERROR_ALREADY_EXISTS);
        view_ = static_cast<ShmMemoryLayout*>(MapViewOfFile(hMap_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ShmMemoryLayout)));
        if (!view_) {
            Close();
            return false;
        }
        if (!alreadyExisted) {
            std::memset(view_, 0, sizeof(ShmMemoryLayout));
            new (&view_->header) ShmSharedHeader();
        }
        hWakeEvent_ = CreateEventA(nullptr, FALSE, FALSE, evtName.c_str());
        return true;
#else
        return false;
#endif
    }

    bool AttachClient(std::string_view shmName) noexcept {
        Close();
        name_ = std::string(shmName);
#ifdef _WIN32
        const std::string mapName = "Local\\" + name_;
        const std::string evtName = "Local\\" + name_ + "_wake";
        hMap_ = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, mapName.c_str());
        if (!hMap_) return false;
        view_ = static_cast<ShmMemoryLayout*>(MapViewOfFile(hMap_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ShmMemoryLayout)));
        if (!view_ || view_->header.magic != kShmMagic) {
            Close();
            return false;
        }
        hWakeEvent_ = OpenEventA(EVENT_MODIFY_STATE | SYNCHRONIZE, FALSE, evtName.c_str());
        return true;
#else
        return false;
#endif
    }

    void Close() noexcept {
#ifdef _WIN32
        if (hWakeEvent_) {
            CloseHandle(static_cast<HANDLE>(hWakeEvent_));
            hWakeEvent_ = nullptr;
        }
        if (view_) {
            UnmapViewOfFile(view_);
            view_ = nullptr;
        }
        if (hMap_) {
            CloseHandle(static_cast<HANDLE>(hMap_));
            hMap_ = nullptr;
        }
#endif
        name_.clear();
    }

    [[nodiscard]] bool IsOpen() const noexcept { return view_ != nullptr; }
    [[nodiscard]] const std::string& Name() const noexcept { return name_; }
    [[nodiscard]] ShmSharedHeader* Header() noexcept { return view_ ? &view_->header : nullptr; }
    [[nodiscard]] const ShmSharedHeader* Header() const noexcept { return view_ ? &view_->header : nullptr; }

    bool PushCommand(ShmOpCode op, const void* payload, std::uint32_t payloadBytes) noexcept {
        if (!view_) return false;
        const bool ok = RingTryPush(
            view_->header.cmdWritePos,
            view_->header.cmdReadPos,
            view_->cmdRing,
            kCmdRingCapacity,
            op,
            payload,
            payloadBytes);
#ifdef _WIN32
        if (ok && hWakeEvent_) {
            SetEvent(static_cast<HANDLE>(hWakeEvent_));
        }
#endif
        return ok;
    }

    bool PopCommand(ShmOpCode& outOp, std::vector<std::uint8_t>& outPayload) {
        if (!view_) return false;
        return RingTryPop(
            view_->header.cmdWritePos,
            view_->header.cmdReadPos,
            view_->cmdRing,
            kCmdRingCapacity,
            outOp,
            outPayload);
    }

    void WaitForWakeOrTimeout(std::uint32_t timeoutMs) const noexcept {
#ifdef _WIN32
        if (hWakeEvent_) {
            WaitForSingleObject(static_cast<HANDLE>(hWakeEvent_), timeoutMs);
        } else if (timeoutMs > 0u) {
            Sleep(timeoutMs);
        }
#else
        (void)timeoutMs;
#endif
    }

private:
    std::string name_;
    ShmMemoryLayout* view_ = nullptr;
#ifdef _WIN32
    void* hMap_ = nullptr;
    void* hWakeEvent_ = nullptr;
#endif
};

} // namespace aero_bridge::shm

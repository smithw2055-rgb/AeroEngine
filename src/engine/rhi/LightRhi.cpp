#include "aero_engine/rhi/LightRhi.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#include <GL/gl.h>
#endif

namespace aero_engine {

namespace {

constexpr float kEpsilon = 1e-6f;
constexpr float kPi = 3.14159265359f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr std::uint32_t kGlShadowMapRes = 2048u;
constexpr std::uint32_t kSwShadowMapRes = 512u;

[[nodiscard]] inline std::uint8_t FloatToByte(float v) noexcept {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 255u;
    return static_cast<std::uint8_t>(v * 255.0f + 0.5f);
}

[[nodiscard]] inline float Clamp01(float v) noexcept {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

[[nodiscard]] inline float SrgbToLinear(float c) noexcept {
    const float cl = Clamp01(c);
    return std::pow(cl, 2.2f);
}

[[nodiscard]] inline float LinearToSrgb(float c) noexcept {
    const float cl = Clamp01(c);
    return std::pow(cl, 1.0f / 2.2f);
}

[[nodiscard]] inline float AcesFilmic(float x) noexcept {
    const float a = 2.51f;
    const float b = 0.03f;
    const float c = 2.43f;
    const float d = 0.59f;
    const float e = 0.14f;
    const float v = std::max(0.0f, x);
    return Clamp01((v * (a * v + b)) / (v * (c * v + d) + e));
}

inline void EntityIdToDebugColor(std::uint64_t entityId, float& r, float& g, float& b) noexcept {
    if (entityId == 0u) {
        r = 0.14f; g = 0.15f; b = 0.18f;
        return;
    }
    std::uint32_t h = static_cast<std::uint32_t>(entityId ^ (entityId >> 32u));
    h = (h ^ 61u) ^ (h >> 16u);
    h = h + (h << 3u);
    h = h ^ (h >> 4u);
    h = h * 0x27d4eb2du;
    h = h ^ (h >> 15u);
    r = 0.25f + 0.72f * (static_cast<float>(h & 0xFFu) / 255.0f);
    g = 0.25f + 0.72f * (static_cast<float>((h >> 8u) & 0xFFu) / 255.0f);
    b = 0.25f + 0.72f * (static_cast<float>((h >> 16u) & 0xFFu) / 255.0f);
}

[[nodiscard]] inline float Smoothstep(float edge0, float edge1, float x) noexcept {
    const float denom = edge1 - edge0;
    if (std::fabs(denom) < kEpsilon) return x >= edge1 ? 1.0f : 0.0f;
    const float t = Clamp01((x - edge0) / denom);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] std::array<float, 9> ComputeNormalMatrix3x3(const FloatMat4& m) noexcept {
    const float a00 = m.m[0], a01 = m.m[1], a02 = m.m[2];
    const float a10 = m.m[4], a11 = m.m[5], a12 = m.m[6];
    const float a20 = m.m[8], a21 = m.m[9], a22 = m.m[10];

    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = -(a10 * a22 - a12 * a20);
    const float c02 = a10 * a21 - a11 * a20;

    const float c10 = -(a01 * a22 - a02 * a21);
    const float c11 = a00 * a22 - a02 * a20;
    const float c12 = -(a00 * a21 - a01 * a20);

    const float c20 = a01 * a12 - a02 * a11;
    const float c21 = -(a00 * a12 - a02 * a10);
    const float c22 = a00 * a11 - a01 * a10;

    const float det = a00 * c00 + a01 * c01 + a02 * c02;
    if (std::fabs(det) < 1e-8f) {
        return {1.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f,
                0.0f, 0.0f, 1.0f};
    }
    const float invDet = 1.0f / det;
    return {
        c00 * invDet, c01 * invDet, c02 * invDet,
        c10 * invDet, c11 * invDet, c12 * invDet,
        c20 * invDet, c21 * invDet, c22 * invDet};
}

[[nodiscard]] FloatMat4 ComputeDirectionalLightViewProj(
    const RhiDirectionalLight& light,
    float focusX,
    float focusY,
    float focusZ) noexcept {
    float ldx = -light.dirX;
    float ldy = -light.dirY;
    float ldz = -light.dirZ;
    const float len = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (len > kEpsilon) {
        ldx /= len; ldy /= len; ldz /= len;
    } else {
        ldx = 0.3f; ldy = 0.85f; ldz = 0.4f;
    }
    const float extent = std::max(4.0f, light.shadowOrthoExtent);
    const float dist = extent * 1.8f;
    const float eyeX = focusX + ldx * dist;
    const float eyeY = focusY + ldy * dist;
    const float eyeZ = focusZ + ldz * dist;
    const bool nearlyVertical = std::fabs(ldy) > 0.96f;
    const FloatMat4 view = FloatMat4::LookAt(
        eyeX, eyeY, eyeZ,
        focusX, focusY, focusZ,
        0.0f, nearlyVertical ? 0.0f : 1.0f, nearlyVertical ? 1.0f : 0.0f);
    const FloatMat4 proj = FloatMat4::Orthographic(extent, extent, 0.1f, dist * 2.6f);
    return proj.Multiply(view);
}

[[nodiscard]] bool ValidateGlslFragmentBasic(const std::string& src, std::string* outError) {
    if (src.empty()) {
        if (outError) *outError = "Custom fragment shader source is empty";
        return false;
    }
    if (src.find("#version") == std::string::npos) {
        if (outError) *outError = "Custom fragment shader missing #version directive";
        return false;
    }
    if (src.find("void main") == std::string::npos) {
        if (outError) *outError = "Custom fragment shader missing void main() entry point";
        return false;
    }
    int braceDepth = 0;
    int parenDepth = 0;
    for (char c : src) {
        if (c == '{') ++braceDepth;
        else if (c == '}') { --braceDepth; if (braceDepth < 0) break; }
        else if (c == '(') ++parenDepth;
        else if (c == ')') { --parenDepth; if (parenDepth < 0) break; }
    }
    if (braceDepth != 0 || parenDepth != 0) {
        if (outError) *outError = "Custom fragment shader has unbalanced braces or parentheses";
        return false;
    }
    if (src.find("out vec4") == std::string::npos) {
        if (outError) *outError = "Custom fragment shader missing out vec4 color output";
        return false;
    }
    return true;
}

[[nodiscard]] std::string AdaptCustomFragmentShaderForMrt(const std::string& fragSource) {
    if (fragSource.find("oEntityId") != std::string::npos) {
        return fragSource;
    }
    std::string adapted = fragSource;
    const std::size_t fragColorDecl = adapted.find("out vec4 FragColor;");
    if (fragColorDecl != std::string::npos) {
        adapted.replace(
            fragColorDecl,
            std::strlen("out vec4 FragColor;"),
            "layout(location = 0) out vec4 FragColor;\n"
            "layout(location = 1) out uvec2 oEntityId;\n"
            "uniform uvec2 uEntityId;");
    } else {
        const std::size_t outPos = adapted.find("out vec4 ");
        if (outPos != std::string::npos) {
            const std::size_t semi = adapted.find(';', outPos);
            if (semi != std::string::npos) {
                adapted.insert(
                    semi + 1u,
                    "\nlayout(location = 1) out uvec2 oEntityId;\n"
                    "uniform uvec2 uEntityId;");
            }
        }
    }
    const std::size_t lastBrace = adapted.rfind('}');
    if (lastBrace != std::string::npos) {
        adapted.insert(lastBrace, "\n    oEntityId = uEntityId;\n");
    }
    return adapted;
}

#ifdef _WIN32
using GlChar = char;
using GlIntptr = std::ptrdiff_t;
using GlSizeiptr = std::ptrdiff_t;

using PFNGLGENFRAMEBUFFERSPROC = void(APIENTRY*)(GLsizei, GLuint*);
using PFNGLDELETEFRAMEBUFFERSPROC = void(APIENTRY*)(GLsizei, const GLuint*);
using PFNGLBINDFRAMEBUFFERPROC = void(APIENTRY*)(GLenum, GLuint);
using PFNGLFRAMEBUFFERTEXTURE2DPROC = void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint, GLint);
using PFNGLGENRENDERBUFFERSPROC = void(APIENTRY*)(GLsizei, GLuint*);
using PFNGLDELETERENDERBUFFERSPROC = void(APIENTRY*)(GLsizei, const GLuint*);
using PFNGLBINDRENDERBUFFERPROC = void(APIENTRY*)(GLenum, GLuint);
using PFNGLRENDERBUFFERSTORAGEPROC = void(APIENTRY*)(GLenum, GLenum, GLsizei, GLsizei);
using PFNGLFRAMEBUFFERRENDERBUFFERPROC = void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint);
using PFNGLCHECKFRAMEBUFFERSTATUSPROC = GLenum(APIENTRY*)(GLenum);
using PFNGLDRAWBUFFERSPROC = void(APIENTRY*)(GLsizei, const GLenum*);
using PFNGLCLEARBUFFERUIVPROC = void(APIENTRY*)(GLenum, GLint, const GLuint*);

using PFNGLGENBUFFERSPROC = void(APIENTRY*)(GLsizei, GLuint*);
using PFNGLDELETEBUFFERSPROC = void(APIENTRY*)(GLsizei, const GLuint*);
using PFNGLBINDBUFFERPROC = void(APIENTRY*)(GLenum, GLuint);
using PFNGLBUFFERDATAPROC = void(APIENTRY*)(GLenum, GlSizeiptr, const void*, GLenum);
using PFNGLBUFFERSUBDATAPROC = void(APIENTRY*)(GLenum, GlIntptr, GlSizeiptr, const void*);

using PFNGLGENVERTEXARRAYSPROC = void(APIENTRY*)(GLsizei, GLuint*);
using PFNGLDELETEVERTEXARRAYSPROC = void(APIENTRY*)(GLsizei, const GLuint*);
using PFNGLBINDVERTEXARRAYPROC = void(APIENTRY*)(GLuint);
using PFNGLENABLEVERTEXATTRIBARRAYPROC = void(APIENTRY*)(GLuint);
using PFNGLVERTEXATTRIBPOINTERPROC = void(APIENTRY*)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);
using PFNGLVERTEXATTRIBIPOINTERPROC = void(APIENTRY*)(GLuint, GLint, GLenum, GLsizei, const void*);

using PFNGLCREATESHADERPROC = GLuint(APIENTRY*)(GLenum);
using PFNGLDELETESHADERPROC = void(APIENTRY*)(GLuint);
using PFNGLSHADERSOURCEPROC = void(APIENTRY*)(GLuint, GLsizei, const GlChar* const*, const GLint*);
using PFNGLCOMPILESHADERPROC = void(APIENTRY*)(GLuint);
using PFNGLGETSHADERIVPROC = void(APIENTRY*)(GLuint, GLenum, GLint*);
using PFNGLGETSHADERINFOLOGPROC = void(APIENTRY*)(GLuint, GLsizei, GLsizei*, GlChar*);

using PFNGLCREATEPROGRAMPROC = GLuint(APIENTRY*)();
using PFNGLDELETEPROGRAMPROC = void(APIENTRY*)(GLuint);
using PFNGLATTACHSHADERPROC = void(APIENTRY*)(GLuint, GLuint);
using PFNGLLINKPROGRAMPROC = void(APIENTRY*)(GLuint);
using PFNGLGETPROGRAMIVPROC = void(APIENTRY*)(GLuint, GLenum, GLint*);
using PFNGLGETPROGRAMINFOLOGPROC = void(APIENTRY*)(GLuint, GLsizei, GLsizei*, GlChar*);
using PFNGLUSEPROGRAMPROC = void(APIENTRY*)(GLuint);

using PFNGLGETUNIFORMLOCATIONPROC = GLint(APIENTRY*)(GLuint, const GlChar*);
using PFNGLUNIFORM1IPROC = void(APIENTRY*)(GLint, GLint);
using PFNGLUNIFORM1FPROC = void(APIENTRY*)(GLint, GLfloat);
using PFNGLUNIFORM1FVPROC = void(APIENTRY*)(GLint, GLsizei, const GLfloat*);
using PFNGLUNIFORM2UIPROC = void(APIENTRY*)(GLint, GLuint, GLuint);
using PFNGLUNIFORM3FPROC = void(APIENTRY*)(GLint, GLfloat, GLfloat, GLfloat);
using PFNGLUNIFORM3FVPROC = void(APIENTRY*)(GLint, GLsizei, const GLfloat*);
using PFNGLUNIFORM4FPROC = void(APIENTRY*)(GLint, GLfloat, GLfloat, GLfloat, GLfloat);
using PFNGLUNIFORM4FVPROC = void(APIENTRY*)(GLint, GLsizei, const GLfloat*);
using PFNGLUNIFORMMATRIX3FVPROC = void(APIENTRY*)(GLint, GLsizei, GLboolean, const GLfloat*);
using PFNGLUNIFORMMATRIX4FVPROC = void(APIENTRY*)(GLint, GLsizei, GLboolean, const GLfloat*);

using PFNGLACTIVETEXTUREPROC = void(APIENTRY*)(GLenum);
using PFNGLBLENDFUNCSEPARATEPROC = void(APIENTRY*)(GLenum, GLenum, GLenum, GLenum);

constexpr GLenum kGlFramebuffer = 0x8D40;
constexpr GLenum kGlReadFramebuffer = 0x8CA8;
constexpr GLenum kGlDrawFramebuffer = 0x8CA9;
constexpr GLenum kGlDrawFramebufferBinding = 0x8CA6;
constexpr GLenum kGlReadFramebufferBinding = 0x8CAA;
constexpr GLenum kGlRenderbuffer = 0x8D41;
constexpr GLenum kGlColorAttachment0 = 0x8CE0;
constexpr GLenum kGlColorAttachment1 = 0x8CE1;
constexpr GLenum kGlDepthAttachment = 0x8D00;
constexpr GLenum kGlDepthComponent24 = 0x81A6;
constexpr GLenum kGlFramebufferComplete = 0x8CD5;
constexpr GLenum kGlClampToEdge = 0x812F;
constexpr GLenum kGlClampToBorder = 0x812D;
constexpr GLenum kGlRg32ui = 0x823C;
constexpr GLenum kGlRgInteger = 0x8228;
constexpr GLenum kGlColor = 0x1800;

constexpr GLenum kGlVertexShader = 0x8B31;
constexpr GLenum kGlFragmentShader = 0x8B30;
constexpr GLenum kGlCompileStatus = 0x8B81;
constexpr GLenum kGlLinkStatus = 0x8B82;
constexpr GLenum kGlCurrentProgram = 0x8B8D;

constexpr GLenum kGlArrayBuffer = 0x8892;
constexpr GLenum kGlElementArrayBuffer = 0x8893;
constexpr GLenum kGlArrayBufferBinding = 0x8894;
constexpr GLenum kGlStaticDraw = 0x88E4;
constexpr GLenum kGlStreamDraw = 0x88E0;
constexpr GLenum kGlVertexArrayBinding = 0x85B5;
constexpr GLenum kGlTexture0 = 0x84C0;
constexpr GLenum kGlActiveTexture = 0x84E0;
constexpr GLenum kGlTextureBinding2D = 0x8069;
constexpr GLenum kGlBlendSrcRgb = 0x80C9;
constexpr GLenum kGlBlendDstRgb = 0x80C8;
constexpr GLenum kGlBlendSrcAlpha = 0x80CB;
constexpr GLenum kGlBlendDstAlpha = 0x80CA;

struct Gl33Procs {
    PFNGLGENFRAMEBUFFERSPROC genFramebuffers = nullptr;
    PFNGLDELETEFRAMEBUFFERSPROC deleteFramebuffers = nullptr;
    PFNGLBINDFRAMEBUFFERPROC bindFramebuffer = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2DPROC framebufferTexture2D = nullptr;
    PFNGLGENRENDERBUFFERSPROC genRenderbuffers = nullptr;
    PFNGLDELETERENDERBUFFERSPROC deleteRenderbuffers = nullptr;
    PFNGLBINDRENDERBUFFERPROC bindRenderbuffer = nullptr;
    PFNGLRENDERBUFFERSTORAGEPROC renderbufferStorage = nullptr;
    PFNGLFRAMEBUFFERRENDERBUFFERPROC framebufferRenderbuffer = nullptr;
    PFNGLCHECKFRAMEBUFFERSTATUSPROC checkFramebufferStatus = nullptr;
    PFNGLDRAWBUFFERSPROC drawBuffers = nullptr;
    PFNGLCLEARBUFFERUIVPROC clearBufferuiv = nullptr;

    PFNGLGENBUFFERSPROC genBuffers = nullptr;
    PFNGLDELETEBUFFERSPROC deleteBuffers = nullptr;
    PFNGLBINDBUFFERPROC bindBuffer = nullptr;
    PFNGLBUFFERDATAPROC bufferData = nullptr;
    PFNGLBUFFERSUBDATAPROC bufferSubData = nullptr;

    PFNGLGENVERTEXARRAYSPROC genVertexArrays = nullptr;
    PFNGLDELETEVERTEXARRAYSPROC deleteVertexArrays = nullptr;
    PFNGLBINDVERTEXARRAYPROC bindVertexArray = nullptr;
    PFNGLENABLEVERTEXATTRIBARRAYPROC enableVertexAttribArray = nullptr;
    PFNGLVERTEXATTRIBPOINTERPROC vertexAttribPointer = nullptr;
    PFNGLVERTEXATTRIBIPOINTERPROC vertexAttribIPointer = nullptr;

    PFNGLCREATESHADERPROC createShader = nullptr;
    PFNGLDELETESHADERPROC deleteShader = nullptr;
    PFNGLSHADERSOURCEPROC shaderSource = nullptr;
    PFNGLCOMPILESHADERPROC compileShader = nullptr;
    PFNGLGETSHADERIVPROC getShaderiv = nullptr;
    PFNGLGETSHADERINFOLOGPROC getShaderInfoLog = nullptr;

    PFNGLCREATEPROGRAMPROC createProgram = nullptr;
    PFNGLDELETEPROGRAMPROC deleteProgram = nullptr;
    PFNGLATTACHSHADERPROC attachShader = nullptr;
    PFNGLLINKPROGRAMPROC linkProgram = nullptr;
    PFNGLGETPROGRAMIVPROC getProgramiv = nullptr;
    PFNGLGETPROGRAMINFOLOGPROC getProgramInfoLog = nullptr;
    PFNGLUSEPROGRAMPROC useProgram = nullptr;

    PFNGLGETUNIFORMLOCATIONPROC getUniformLocation = nullptr;
    PFNGLUNIFORM1IPROC uniform1i = nullptr;
    PFNGLUNIFORM1FPROC uniform1f = nullptr;
    PFNGLUNIFORM1FVPROC uniform1fv = nullptr;
    PFNGLUNIFORM2UIPROC uniform2ui = nullptr;
    PFNGLUNIFORM3FPROC uniform3f = nullptr;
    PFNGLUNIFORM3FVPROC uniform3fv = nullptr;
    PFNGLUNIFORM4FPROC uniform4f = nullptr;
    PFNGLUNIFORM4FVPROC uniform4fv = nullptr;
    PFNGLUNIFORMMATRIX3FVPROC uniformMatrix3fv = nullptr;
    PFNGLUNIFORMMATRIX4FVPROC uniformMatrix4fv = nullptr;

    PFNGLACTIVETEXTUREPROC activeTexture = nullptr;
    PFNGLBLENDFUNCSEPARATEPROC blendFuncSeparate = nullptr;

    [[nodiscard]] bool Valid() const noexcept {
        return genFramebuffers && deleteFramebuffers && bindFramebuffer &&
               framebufferTexture2D && genRenderbuffers && deleteRenderbuffers &&
               bindRenderbuffer && renderbufferStorage && framebufferRenderbuffer &&
               checkFramebufferStatus && drawBuffers && clearBufferuiv &&
               genBuffers && deleteBuffers && bindBuffer && bufferData && bufferSubData &&
               genVertexArrays && deleteVertexArrays && bindVertexArray &&
               enableVertexAttribArray && vertexAttribPointer && vertexAttribIPointer &&
               createShader && deleteShader && shaderSource && compileShader && getShaderiv &&
               createProgram && deleteProgram && attachShader && linkProgram && getProgramiv &&
               useProgram && getUniformLocation && uniform1i && uniform1f && uniform1fv &&
               uniform2ui && uniform3f && uniform3fv && uniform4f && uniform4fv &&
               uniformMatrix3fv && uniformMatrix4fv && activeTexture && blendFuncSeparate;
    }
};

template <typename Fn>
Fn LoadGlProc(const char* name) noexcept {
    return reinterpret_cast<Fn>(wglGetProcAddress(name));
}

Gl33Procs LoadGl33Procs() noexcept {
    Gl33Procs p{};
    if (wglGetCurrentContext() == nullptr) {
        return p;
    }
    p.genFramebuffers = LoadGlProc<PFNGLGENFRAMEBUFFERSPROC>("glGenFramebuffers");
    p.deleteFramebuffers = LoadGlProc<PFNGLDELETEFRAMEBUFFERSPROC>("glDeleteFramebuffers");
    p.bindFramebuffer = LoadGlProc<PFNGLBINDFRAMEBUFFERPROC>("glBindFramebuffer");
    p.framebufferTexture2D = LoadGlProc<PFNGLFRAMEBUFFERTEXTURE2DPROC>("glFramebufferTexture2D");
    p.genRenderbuffers = LoadGlProc<PFNGLGENRENDERBUFFERSPROC>("glGenRenderbuffers");
    p.deleteRenderbuffers = LoadGlProc<PFNGLDELETERENDERBUFFERSPROC>("glDeleteRenderbuffers");
    p.bindRenderbuffer = LoadGlProc<PFNGLBINDRENDERBUFFERPROC>("glBindRenderbuffer");
    p.renderbufferStorage = LoadGlProc<PFNGLRENDERBUFFERSTORAGEPROC>("glRenderbufferStorage");
    p.framebufferRenderbuffer = LoadGlProc<PFNGLFRAMEBUFFERRENDERBUFFERPROC>("glFramebufferRenderbuffer");
    p.checkFramebufferStatus = LoadGlProc<PFNGLCHECKFRAMEBUFFERSTATUSPROC>("glCheckFramebufferStatus");
    p.drawBuffers = LoadGlProc<PFNGLDRAWBUFFERSPROC>("glDrawBuffers");
    p.clearBufferuiv = LoadGlProc<PFNGLCLEARBUFFERUIVPROC>("glClearBufferuiv");

    p.genBuffers = LoadGlProc<PFNGLGENBUFFERSPROC>("glGenBuffers");
    p.deleteBuffers = LoadGlProc<PFNGLDELETEBUFFERSPROC>("glDeleteBuffers");
    p.bindBuffer = LoadGlProc<PFNGLBINDBUFFERPROC>("glBindBuffer");
    p.bufferData = LoadGlProc<PFNGLBUFFERDATAPROC>("glBufferData");
    p.bufferSubData = LoadGlProc<PFNGLBUFFERSUBDATAPROC>("glBufferSubData");

    p.genVertexArrays = LoadGlProc<PFNGLGENVERTEXARRAYSPROC>("glGenVertexArrays");
    p.deleteVertexArrays = LoadGlProc<PFNGLDELETEVERTEXARRAYSPROC>("glDeleteVertexArrays");
    p.bindVertexArray = LoadGlProc<PFNGLBINDVERTEXARRAYPROC>("glBindVertexArray");
    p.enableVertexAttribArray = LoadGlProc<PFNGLENABLEVERTEXATTRIBARRAYPROC>("glEnableVertexAttribArray");
    p.vertexAttribPointer = LoadGlProc<PFNGLVERTEXATTRIBPOINTERPROC>("glVertexAttribPointer");
    p.vertexAttribIPointer = LoadGlProc<PFNGLVERTEXATTRIBIPOINTERPROC>("glVertexAttribIPointer");

    p.createShader = LoadGlProc<PFNGLCREATESHADERPROC>("glCreateShader");
    p.deleteShader = LoadGlProc<PFNGLDELETESHADERPROC>("glDeleteShader");
    p.shaderSource = LoadGlProc<PFNGLSHADERSOURCEPROC>("glShaderSource");
    p.compileShader = LoadGlProc<PFNGLCOMPILESHADERPROC>("glCompileShader");
    p.getShaderiv = LoadGlProc<PFNGLGETSHADERIVPROC>("glGetShaderiv");
    p.getShaderInfoLog = LoadGlProc<PFNGLGETSHADERINFOLOGPROC>("glGetShaderInfoLog");

    p.createProgram = LoadGlProc<PFNGLCREATEPROGRAMPROC>("glCreateProgram");
    p.deleteProgram = LoadGlProc<PFNGLDELETEPROGRAMPROC>("glDeleteProgram");
    p.attachShader = LoadGlProc<PFNGLATTACHSHADERPROC>("glAttachShader");
    p.linkProgram = LoadGlProc<PFNGLLINKPROGRAMPROC>("glLinkProgram");
    p.getProgramiv = LoadGlProc<PFNGLGETPROGRAMIVPROC>("glGetProgramiv");
    p.getProgramInfoLog = LoadGlProc<PFNGLGETPROGRAMINFOLOGPROC>("glGetProgramInfoLog");
    p.useProgram = LoadGlProc<PFNGLUSEPROGRAMPROC>("glUseProgram");

    p.getUniformLocation = LoadGlProc<PFNGLGETUNIFORMLOCATIONPROC>("glGetUniformLocation");
    p.uniform1i = LoadGlProc<PFNGLUNIFORM1IPROC>("glUniform1i");
    p.uniform1f = LoadGlProc<PFNGLUNIFORM1FPROC>("glUniform1f");
    p.uniform1fv = LoadGlProc<PFNGLUNIFORM1FVPROC>("glUniform1fv");
    p.uniform2ui = LoadGlProc<PFNGLUNIFORM2UIPROC>("glUniform2ui");
    p.uniform3f = LoadGlProc<PFNGLUNIFORM3FPROC>("glUniform3f");
    p.uniform3fv = LoadGlProc<PFNGLUNIFORM3FVPROC>("glUniform3fv");
    p.uniform4f = LoadGlProc<PFNGLUNIFORM4FPROC>("glUniform4f");
    p.uniform4fv = LoadGlProc<PFNGLUNIFORM4FVPROC>("glUniform4fv");
    p.uniformMatrix3fv = LoadGlProc<PFNGLUNIFORMMATRIX3FVPROC>("glUniformMatrix3fv");
    p.uniformMatrix4fv = LoadGlProc<PFNGLUNIFORMMATRIX4FVPROC>("glUniformMatrix4fv");

    p.activeTexture = LoadGlProc<PFNGLACTIVETEXTUREPROC>("glActiveTexture");
    p.blendFuncSeparate = LoadGlProc<PFNGLBLENDFUNCSEPARATEPROC>("glBlendFuncSeparate");
    return p;
}

struct GlSavedState {
    GLint drawFbo = 0;
    GLint readFbo = 0;
    GLint viewport[4] = {0, 0, 0, 0};
    GLboolean scissorEnabled = GL_FALSE;
    GLint scissorBox[4] = {0, 0, 0, 0};
    GLboolean depthTest = GL_FALSE;
    GLboolean depthMask = GL_TRUE;
    GLint depthFunc = GL_LESS;
    GLboolean cullFace = GL_FALSE;
    GLint cullFaceMode = GL_BACK;
    GLint frontFace = GL_CCW;
    GLboolean blend = GL_FALSE;
    GLint blendSrcRgb = GL_ONE;
    GLint blendDstRgb = GL_ZERO;
    GLint blendSrcAlpha = GL_ONE;
    GLint blendDstAlpha = GL_ZERO;
    GLint program = 0;
    GLint vao = 0;
    GLint arrayBuffer = 0;
    GLint activeTexture = kGlTexture0;
    GLint texture2d = 0;
    GLint packAlignment = 4;
    GLint unpackAlignment = 4;
    GLint readBuffer = GL_BACK;
    bool valid = false;

    void Capture(const Gl33Procs& p) noexcept {
        if (wglGetCurrentContext() == nullptr) {
            valid = false;
            return;
        }
        glGetIntegerv(kGlDrawFramebufferBinding, &drawFbo);
        glGetIntegerv(kGlReadFramebufferBinding, &readFbo);
        glGetIntegerv(GL_VIEWPORT, viewport);
        scissorEnabled = glIsEnabled(GL_SCISSOR_TEST);
        glGetIntegerv(GL_SCISSOR_BOX, scissorBox);
        depthTest = glIsEnabled(GL_DEPTH_TEST);
        glGetBooleanv(GL_DEPTH_WRITEMASK, &depthMask);
        glGetIntegerv(GL_DEPTH_FUNC, &depthFunc);
        cullFace = glIsEnabled(GL_CULL_FACE);
        glGetIntegerv(GL_CULL_FACE_MODE, &cullFaceMode);
        glGetIntegerv(GL_FRONT_FACE, &frontFace);
        blend = glIsEnabled(GL_BLEND);
        glGetIntegerv(kGlBlendSrcRgb, &blendSrcRgb);
        glGetIntegerv(kGlBlendDstRgb, &blendDstRgb);
        glGetIntegerv(kGlBlendSrcAlpha, &blendSrcAlpha);
        glGetIntegerv(kGlBlendDstAlpha, &blendDstAlpha);
        glGetIntegerv(kGlCurrentProgram, &program);
        glGetIntegerv(kGlVertexArrayBinding, &vao);
        glGetIntegerv(kGlArrayBufferBinding, &arrayBuffer);
        glGetIntegerv(kGlActiveTexture, &activeTexture);
        glGetIntegerv(kGlTextureBinding2D, &texture2d);
        glGetIntegerv(GL_PACK_ALIGNMENT, &packAlignment);
        glGetIntegerv(GL_UNPACK_ALIGNMENT, &unpackAlignment);
        glGetIntegerv(GL_READ_BUFFER, &readBuffer);
        (void)p;
        valid = true;
    }

    void Restore(const Gl33Procs& p) noexcept {
        if (!valid || wglGetCurrentContext() == nullptr) {
            valid = false;
            return;
        }
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        if (p.bindVertexArray) p.bindVertexArray(static_cast<GLuint>(vao));
        if (p.bindBuffer) p.bindBuffer(kGlArrayBuffer, static_cast<GLuint>(arrayBuffer));
        if (p.useProgram) p.useProgram(static_cast<GLuint>(program));
        if (p.activeTexture) p.activeTexture(static_cast<GLenum>(activeTexture));
        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture2d));

        if (p.bindFramebuffer) {
            p.bindFramebuffer(kGlDrawFramebuffer, static_cast<GLuint>(drawFbo));
            p.bindFramebuffer(kGlReadFramebuffer, static_cast<GLuint>(readFbo));
        }
        glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
        if (scissorEnabled) glEnable(GL_SCISSOR_TEST); else glDisable(GL_SCISSOR_TEST);
        glScissor(scissorBox[0], scissorBox[1], scissorBox[2], scissorBox[3]);

        if (depthTest) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
        glDepthMask(depthMask);
        glDepthFunc(static_cast<GLenum>(depthFunc));

        if (cullFace) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
        glCullFace(static_cast<GLenum>(cullFaceMode));
        glFrontFace(static_cast<GLenum>(frontFace));

        if (blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
        if (p.blendFuncSeparate) {
            p.blendFuncSeparate(
                static_cast<GLenum>(blendSrcRgb),
                static_cast<GLenum>(blendDstRgb),
                static_cast<GLenum>(blendSrcAlpha),
                static_cast<GLenum>(blendDstAlpha));
        }
        glPixelStorei(GL_PACK_ALIGNMENT, packAlignment);
        glPixelStorei(GL_UNPACK_ALIGNMENT, unpackAlignment);
        if (readFbo == 0 && (readBuffer == GL_BACK || readBuffer == GL_FRONT || readBuffer == GL_NONE)) {
            glReadBuffer(static_cast<GLenum>(readBuffer));
        }
        valid = false;
    }
};

class ScopedGlStateGuard {
public:
    explicit ScopedGlStateGuard(const Gl33Procs& p) noexcept : procs_(p) {
        saved_.Capture(procs_);
    }
    ~ScopedGlStateGuard() noexcept {
        saved_.Restore(procs_);
    }
    ScopedGlStateGuard(const ScopedGlStateGuard&) = delete;
    ScopedGlStateGuard& operator=(const ScopedGlStateGuard&) = delete;

private:
    const Gl33Procs& procs_;
    GlSavedState saved_{};
};

GLuint CompileGlShader(const Gl33Procs& p, GLenum stage, const char* src, std::string* outLog = nullptr) noexcept {
    const GLuint sh = p.createShader(stage);
    if (sh == 0) return 0;
    p.shaderSource(sh, 1, &src, nullptr);
    p.compileShader(sh);
    GLint ok = 0;
    p.getShaderiv(sh, kGlCompileStatus, &ok);
    if (ok == 0) {
        if (outLog && p.getShaderInfoLog) {
            char buf[1024]{};
            GLsizei len = 0;
            p.getShaderInfoLog(sh, static_cast<GLsizei>(sizeof(buf) - 1u), &len, buf);
            *outLog = std::string(buf, static_cast<std::size_t>(std::max<GLsizei>(0, len)));
        }
        p.deleteShader(sh);
        return 0;
    }
    return sh;
}

GLuint LinkGlProgram(const Gl33Procs& p, const char* vsSrc, const char* fsSrc, std::string* outLog = nullptr) noexcept {
    const GLuint vs = CompileGlShader(p, kGlVertexShader, vsSrc, outLog);
    if (vs == 0) return 0;
    const GLuint fs = CompileGlShader(p, kGlFragmentShader, fsSrc, outLog);
    if (fs == 0) {
        p.deleteShader(vs);
        return 0;
    }
    const GLuint prog = p.createProgram();
    if (prog == 0) {
        p.deleteShader(vs);
        p.deleteShader(fs);
        return 0;
    }
    p.attachShader(prog, vs);
    p.attachShader(prog, fs);
    p.linkProgram(prog);
    p.deleteShader(vs);
    p.deleteShader(fs);

    GLint ok = 0;
    p.getProgramiv(prog, kGlLinkStatus, &ok);
    if (ok == 0) {
        if (outLog && p.getProgramInfoLog) {
            char buf[1024]{};
            GLsizei len = 0;
            p.getProgramInfoLog(prog, static_cast<GLsizei>(sizeof(buf) - 1u), &len, buf);
            *outLog = std::string(buf, static_cast<std::size_t>(std::max<GLsizei>(0, len)));
        }
        p.deleteProgram(prog);
        return 0;
    }
    return prog;
}

struct CachedGlMesh {
    std::uintptr_t verticesPtr = 0;
    std::size_t vertexCount = 0;
    std::uintptr_t indicesPtr = 0;
    std::size_t indexCount = 0;
    float checksum = 0.0f;
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
};

struct GlLineVertex {
    float px = 0.0f;
    float py = 0.0f;
    float pz = 0.0f;
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
    std::uint32_t idLo = 0;
    std::uint32_t idHi = 0;
};

struct CustomGlProgramEntry {
    GLuint program = 0;
    GLint modelLoc = -1;
    GLint viewProjLoc = -1;
    GLint normalMatLoc = -1;
    GLint lightViewProjLoc = -1;
    GLint cameraPosLoc = -1;
    GLint baseColorLoc = -1;
    GLint lightDirLoc = -1;
    GLint sunDirLoc = -1;
    GLint timeLoc = -1;
    GLint entityIdLoc = -1;
    GLint baseColorTexLoc = -1;
};

constexpr const char* kSkyVs = R"GLSL(#version 330 core
out vec2 vUv;
void main() {
    vec2 pos = vec2(float((gl_VertexID & 1) << 2) - 1.0, float((gl_VertexID & 2) << 1) - 1.0);
    vUv = pos * 0.5 + 0.5;
    gl_Position = vec4(pos, 0.9999, 1.0);
}
)GLSL";

constexpr const char* kSkyFs = R"GLSL(#version 330 core
in vec2 vUv;
uniform vec3 uTopColor;
uniform vec3 uHorizonColor;
uniform vec3 uBottomColor;
uniform float uUseProceduralSky;
layout(location = 0) out vec4 oColor;
layout(location = 1) out uvec2 oEntityId;
void main() {
    float t = clamp(1.0 - vUv.y, 0.0, 1.0);
    vec3 col;
    if (uUseProceduralSky > 0.5) {
        if (t < 0.55) {
            col = mix(uTopColor, uHorizonColor, smoothstep(0.0, 0.55, t));
        } else {
            col = mix(uHorizonColor, uBottomColor, smoothstep(0.55, 1.0, t));
        }
    } else {
        col = mix(uTopColor, uBottomColor, t);
    }
    oColor = vec4(col, 1.0);
    oEntityId = uvec2(0u, 0u);
}
)GLSL";

constexpr const char* kShadowVs = R"GLSL(#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uModel;
uniform mat4 uLightViewProj;
void main() {
    gl_Position = uLightViewProj * (uModel * vec4(aPos, 1.0));
}
)GLSL";

constexpr const char* kShadowFs = R"GLSL(#version 330 core
void main() {
}
)GLSL";

constexpr const char* kMeshVs = R"GLSL(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
layout(location = 3) in vec4 aColor;

uniform mat4 uModel;
uniform mat4 uViewProj;
uniform mat3 uNormalMat;
uniform mat4 uLightViewProj;
uniform vec3 uCameraPos;

out vec3 vWorldPos;
out vec3 vWorldNormal;
out vec2 vUv;
out vec4 vColor;
out vec3 vViewDir;
out vec4 vLightSpacePos;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vWorldNormal = normalize(uNormalMat * aNormal);
    vUv = aUv;
    vColor = aColor;
    vViewDir = normalize(uCameraPos - wp.xyz);
    vLightSpacePos = uLightViewProj * wp;
    gl_Position = uViewProj * wp;
}
)GLSL";

constexpr const char* kMeshFs = R"GLSL(#version 330 core
in vec3 vWorldPos;
in vec3 vWorldNormal;
in vec2 vUv;
in vec4 vColor;
in vec3 vViewDir;
in vec4 vLightSpacePos;

uniform vec4 uBaseColor;
uniform vec3 uEmissiveColor;
uniform vec4 uMatParams;   // x=metallic, y=roughness, z=unlit, w=alphaBlend
uniform vec4 uHasTextures; // x=baseColor, y=normal, z=metallicRoughness, w=emissive
uniform vec3 uLightDir;    // normalized toward light
uniform vec4 uLightColorInt;
uniform vec3 uAmbient;
uniform vec3 uCameraPos;
uniform uvec2 uEntityId;

uniform sampler2D uBaseColorTex;
uniform sampler2D uNormalTex;
uniform sampler2D uMetallicRoughnessTex;
uniform sampler2D uEmissiveTex;
uniform sampler2D uShadowMap;
uniform vec4 uShadowParams; // x=enabled, y=bias, z=invShadowRes, w=packedSpriteMaps
uniform vec4 uSpriteMaskTint;

uniform int uPointLightCount;
uniform vec4 uPointLightPosRange[8];
uniform vec4 uPointLightColorInt[8];

uniform int uSpotLightCount;
uniform vec4 uSpotLightPosRange[4];
uniform vec4 uSpotLightDirInner[4];
uniform vec4 uSpotLightColorInt[4];
uniform float uSpotLightOuterCos[4];

uniform vec3 uSkyTop;
uniform vec3 uSkyHorizon;
uniform vec3 uGroundColor;
uniform vec4 uFogColorDensity; // rgb=fogColor, w=fogDensity
uniform vec4 uEnvParams;       // x=exposure, y=enableTonemap, z=shadingMode, w=time

layout(location = 0) out vec4 oColor;
layout(location = 1) out uvec2 oEntityId;

const float PI = 3.14159265359;

vec3 AcesFilmic(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

float DistributionGgx(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    return a2 / max(PI * denom * denom, 0.0001);
}

float GeometrySchlickGgx(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) * 0.125;
    return NdotV / max(NdotV * (1.0 - k) + k, 0.0001);
}

vec3 EvalPbrDirect(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedoLin, float metallic, float roughness) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0001) return vec3(0.0);
    vec3 H = normalize(V + L);
    vec3 F0 = mix(vec3(0.04), albedoLin, metallic);
    vec3 F = F0 + (1.0 - F0) * pow(clamp(1.0 - max(dot(H, V), 0.0), 0.0, 1.0), 5.0);
    float NDF = DistributionGgx(N, H, roughness);
    float NdotV = max(dot(N, V), 0.001);
    float G = GeometrySchlickGgx(NdotV, roughness) * GeometrySchlickGgx(NdotL, roughness);
    vec3 spec = (NDF * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
    return (kD * albedoLin / PI + spec) * radiance * NdotL * 2.2;
}

vec3 PerturbNormal(vec3 N, vec3 worldPos, vec2 uv, vec3 mapN) {
    vec3 dp1 = dFdx(worldPos);
    vec3 dp2 = dFdy(worldPos);
    vec2 duv1 = dFdx(uv);
    vec2 duv2 = dFdy(uv);
    vec3 dp2perp = cross(dp2, N);
    vec3 dp1perp = cross(N, dp1);
    vec3 T = dp2perp * duv1.x + dp1perp * duv2.x;
    vec3 B = dp2perp * duv1.y + dp1perp * duv2.y;
    float invMax = inversesqrt(max(dot(T, T), dot(B, B)) + 1e-6);
    mat3 TBN = mat3(T * invMax, B * invMax, N);
    return normalize(TBN * mapN);
}

float ComputeShadowPcf(vec4 lightSpacePos, vec3 N, vec3 L) {
    if (uShadowParams.x < 0.5) return 0.0;
    vec3 projCoords = lightSpacePos.xyz / max(lightSpacePos.w, 0.0001);
    projCoords = projCoords * 0.5 + 0.5;
    if (projCoords.z > 1.0 || projCoords.x < 0.0 || projCoords.x > 1.0 || projCoords.y < 0.0 || projCoords.y > 1.0) {
        return 0.0;
    }
    float bias = max(uShadowParams.y * (1.0 - max(dot(N, L), 0.0)), uShadowParams.y * 0.4);
    float texel = uShadowParams.z;
    float shadow = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcfDepth = texture(uShadowMap, projCoords.xy + vec2(float(x), float(y)) * texel).r;
            shadow += (projCoords.z - bias > pcfDepth) ? 1.0 : 0.0;
        }
    }
    return shadow / 9.0;
}

vec3 HashEntityColor(uvec2 id) {
    if (id.x == 0u && id.y == 0u) return vec3(0.14, 0.15, 0.18);
    uint h = id.x ^ id.y;
    h = (h ^ 61u) ^ (h >> 16u);
    h = h + (h << 3u);
    h = h ^ (h >> 4u);
    h = h * 0x27d4eb2du;
    h = h ^ (h >> 15u);
    return vec3(
        0.25 + 0.72 * float(h & 0xFFu) / 255.0,
        0.25 + 0.72 * float((h >> 8u) & 0xFFu) / 255.0,
        0.25 + 0.72 * float((h >> 16u) & 0xFFu) / 255.0);
}

void main() {
    int mode = int(uEnvParams.z + 0.5);
    vec4 baseCol = clamp(vColor * uBaseColor, 0.0, 1.0);
    if (uHasTextures.x > 0.5) {
        baseCol *= texture(uBaseColorTex, vUv);
    }
    if (uMatParams.w > 0.5 && baseCol.a <= 0.01) {
        discard;
    }

    vec3 N = normalize(vWorldNormal);
    bool packedSprite = (uShadowParams.w > 0.5);
    if (packedSprite) {
        if (uHasTextures.y > 0.5) {
            vec4 nta = texture(uNormalTex, vUv);
            vec2 nxy = nta.rg * 2.0 - 1.0;
            float nz = sqrt(clamp(1.0 - dot(nxy, nxy), 0.0, 1.0));
            N = normalize(vec3(nxy.x, nxy.y, nz));
            float maskW = nta.b * clamp(uSpriteMaskTint.w, 0.0, 1.0);
            if (maskW > 0.005) {
                float luma = clamp(dot(baseCol.rgb, vec3(0.299, 0.587, 0.114)), 0.28, 1.0);
                vec3 tinted = clamp(uSpriteMaskTint.rgb * (luma * 1.45), 0.0, 1.0);
                baseCol.rgb = mix(baseCol.rgb, tinted, maskW);
            }
            baseCol.rgb *= (0.72 + 0.28 * nta.a);
            float relief = clamp(0.84 + 0.26 * dot(N, normalize(vec3(-0.35, 0.55, 0.76))), 0.70, 1.16);
            baseCol.rgb = clamp(baseCol.rgb * relief, 0.0, 1.0);
        } else if (uSpriteMaskTint.w > 0.005) {
            baseCol.rgb = mix(baseCol.rgb, clamp(baseCol.rgb * uSpriteMaskTint.rgb, 0.0, 1.0), clamp(uSpriteMaskTint.w, 0.0, 1.0));
        }
    } else if (uHasTextures.y > 0.5) {
        vec3 mapN = texture(uNormalTex, vUv).xyz * 2.0 - 1.0;
        N = PerturbNormal(N, vWorldPos, vUv, mapN);
    }

    if (mode == 3) {
        oColor = vec4(N * 0.5 + 0.5, 1.0);
        oEntityId = uEntityId;
        return;
    }
    if (mode == 4) {
        oColor = vec4(HashEntityColor(uEntityId), 1.0);
        oEntityId = uEntityId;
        return;
    }

    vec3 emissiveSrgb = uEmissiveColor;
    if (packedSprite) {
        if (uHasTextures.w > 0.5) {
            vec4 se = texture(uEmissiveTex, vUv);
            float spec = pow(max(dot(N, normalize(vec3(-0.25, 0.45, 0.86))), 0.0), 16.0) * se.r * 0.28;
            emissiveSrgb += se.gba * 0.75 + vec3(spec);
        }
    } else if (uHasTextures.w > 0.5) {
        vec3 eTex = texture(uEmissiveTex, vUv).rgb;
        float eMag = max(emissiveSrgb.r, max(emissiveSrgb.g, emissiveSrgb.b));
        emissiveSrgb = (eMag > 0.001) ? (emissiveSrgb * eTex) : eTex;
    }

    if (mode == 1 || mode == 2 || uMatParams.z > 0.5) {
        vec3 flatCol = clamp(baseCol.rgb + emissiveSrgb, 0.0, 1.0);
        oColor = vec4(flatCol, baseCol.a);
        oEntityId = uEntityId;
        return;
    }

    float metallic = clamp(uMatParams.x, 0.0, 1.0);
    float roughness = clamp(uMatParams.y, 0.06, 1.0);
    if (uHasTextures.z > 0.5) {
        vec4 mrSample = texture(uMetallicRoughnessTex, vUv);
        roughness = clamp(roughness * mrSample.g, 0.06, 1.0);
        metallic = clamp(metallic * mrSample.b, 0.0, 1.0);
    }

    bool doTonemap = (uEnvParams.y > 0.5);
    vec3 albedoLin = doTonemap ? pow(clamp(baseCol.rgb, 0.0, 1.0), vec3(2.2)) : baseCol.rgb;
    vec3 emissiveLin = doTonemap ? pow(clamp(emissiveSrgb, 0.0, 1.0), vec3(2.2)) : emissiveSrgb;

    vec3 V = normalize(uCameraPos - vWorldPos);
    vec3 L = normalize(uLightDir);
    float shadow = ComputeShadowPcf(vLightSpacePos, N, L);

    vec3 dirRad = uLightColorInt.rgb * uLightColorInt.w * (1.0 - shadow * 0.85);
    vec3 Lo = EvalPbrDirect(N, V, L, dirRad, albedoLin, metallic, roughness);

    for (int i = 0; i < uPointLightCount && i < 8; ++i) {
        vec3 toL = uPointLightPosRange[i].xyz - vWorldPos;
        float dist = length(toL);
        float range = max(uPointLightPosRange[i].w, 0.01);
        if (dist < range) {
            float ratio = clamp(dist / range, 0.0, 1.0);
            float win = pow(clamp(1.0 - ratio * ratio * ratio * ratio, 0.0, 1.0), 2.0);
            float atten = win / (dist * dist + 0.5);
            vec3 pRad = uPointLightColorInt[i].rgb * uPointLightColorInt[i].w * atten;
            Lo += EvalPbrDirect(N, V, toL / max(dist, 0.0001), pRad, albedoLin, metallic, roughness);
        }
    }

    for (int i = 0; i < uSpotLightCount && i < 4; ++i) {
        vec3 toL = uSpotLightPosRange[i].xyz - vWorldPos;
        float dist = length(toL);
        float range = max(uSpotLightPosRange[i].w, 0.01);
        if (dist < range) {
            vec3 Ldir = toL / max(dist, 0.0001);
            float cosTheta = dot(-Ldir, normalize(uSpotLightDirInner[i].xyz));
            float innerCos = uSpotLightDirInner[i].w;
            float outerCos = uSpotLightOuterCos[i];
            float spot = smoothstep(outerCos, max(innerCos, outerCos + 0.001), cosTheta);
            if (spot > 0.001) {
                float ratio = clamp(dist / range, 0.0, 1.0);
                float win = pow(clamp(1.0 - ratio * ratio * ratio * ratio, 0.0, 1.0), 2.0);
                float atten = (win / (dist * dist + 0.5)) * spot;
                vec3 sRad = uSpotLightColorInt[i].rgb * uSpotLightColorInt[i].w * atten;
                Lo += EvalPbrDirect(N, V, Ldir, sRad, albedoLin, metallic, roughness);
            }
        }
    }

    float hemi = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 envAmb = mix(uGroundColor, mix(uSkyHorizon, uSkyTop, hemi), hemi);
    vec3 ambCol = mix(uAmbient, envAmb, 0.35);
    vec3 ambient = ambCol * (0.65 + 0.45 * hemi) * albedoLin;
    vec3 color = ambient + Lo + emissiveLin;

    if (uFogColorDensity.w > 0.0001) {
        float camDist = length(uCameraPos - vWorldPos);
        float fogF = clamp(exp(-pow(camDist * uFogColorDensity.w, 2.0)), 0.0, 1.0);
        vec3 fogLin = doTonemap ? pow(clamp(uFogColorDensity.rgb, 0.0, 1.0), vec3(2.2)) : uFogColorDensity.rgb;
        color = mix(fogLin, color, fogF);
    }

    if (doTonemap) {
        color = AcesFilmic(color * max(uEnvParams.x, 0.01));
        color = pow(clamp(color, 0.0, 1.0), vec3(1.0 / 2.2));
    } else {
        color = clamp(color, 0.0, 1.0);
    }

    oColor = vec4(color, baseCol.a);
    oEntityId = uEntityId;
}
)GLSL";

constexpr const char* kLineVs = R"GLSL(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;
layout(location = 2) in uvec2 aId;

uniform mat4 uViewProj;

out vec4 vColor;
flat out uvec2 vId;

void main() {
    vColor = aColor;
    vId = aId;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

constexpr const char* kLineFs = R"GLSL(#version 330 core
in vec4 vColor;
flat in uvec2 vId;
layout(location = 0) out vec4 oColor;
layout(location = 1) out uvec2 oEntityId;
void main() {
    if (vColor.a <= 0.005) discard;
    oColor = vColor;
    oEntityId = vId;
}
)GLSL";
#endif

} // namespace

struct LightRhiTarget::GlPipelineState {
#ifdef _WIN32
    Gl33Procs procs{};
    GlSavedState frameSavedState{};
    GlSavedState shadowSavedState{};

    GLuint skyProgram = 0;
    GLint skyTopLoc = -1;
    GLint skyHorizonLoc = -1;
    GLint skyBottomLoc = -1;
    GLint skyUseProcLoc = -1;
    GLuint skyVao = 0;

    GLuint shadowProgram = 0;
    GLint shadowModelLoc = -1;
    GLint shadowLightVpLoc = -1;
    GLuint shadowFbo = 0;
    GLuint shadowDepthTex = 0;

    GLuint whiteTex = 0;

    GLuint meshProgram = 0;
    GLint meshModelLoc = -1;
    GLint meshViewProjLoc = -1;
    GLint meshNormalMatLoc = -1;
    GLint meshLightViewProjLoc = -1;
    GLint meshBaseColorLoc = -1;
    GLint meshEmissiveColorLoc = -1;
    GLint meshMatParamsLoc = -1;
    GLint meshHasTexturesLoc = -1;
    GLint meshLightDirLoc = -1;
    GLint meshLightColorIntLoc = -1;
    GLint meshAmbientLoc = -1;
    GLint meshCameraPosLoc = -1;
    GLint meshEntityIdLoc = -1;
    GLint meshBaseColorTexLoc = -1;
    GLint meshNormalTexLoc = -1;
    GLint meshMetRoughTexLoc = -1;
    GLint meshEmissiveTexLoc = -1;
    GLint meshShadowMapLoc = -1;
    GLint meshShadowParamsLoc = -1;
    GLint meshSpriteMaskTintLoc = -1;
    GLint meshPointCountLoc = -1;
    GLint meshPointPosRangeLoc = -1;
    GLint meshPointColorIntLoc = -1;
    GLint meshSpotCountLoc = -1;
    GLint meshSpotPosRangeLoc = -1;
    GLint meshSpotDirInnerLoc = -1;
    GLint meshSpotColorIntLoc = -1;
    GLint meshSpotOuterCosLoc = -1;
    GLint meshSkyTopLoc = -1;
    GLint meshSkyHorizonLoc = -1;
    GLint meshGroundColorLoc = -1;
    GLint meshFogColorDensityLoc = -1;
    GLint meshEnvParamsLoc = -1;

    std::unordered_map<std::string, CustomGlProgramEntry> customShaders;

    GLuint dynMeshVao = 0;
    GLuint dynMeshVbo = 0;
    GLuint dynMeshEbo = 0;
    std::vector<CachedGlMesh> meshCache;

    GLuint lineProgram = 0;
    GLint lineViewProjLoc = -1;
    GLuint lineVao = 0;
    GLuint lineVbo = 0;
    std::size_t lineVboCapacityBytes = 0;

    bool hasLineViewProj = false;
    FloatMat4 lineViewProj{};
    std::vector<GlLineVertex> depthLines;
    std::vector<GlLineVertex> overlayLines;
#else
    int unused = 0;
#endif
};

LightRhiTarget::LightRhiTarget() = default;

FloatMat4 FloatMat4::Identity() noexcept {
    return FloatMat4{};
}

FloatMat4 FloatMat4::Perspective(float fovYRadians, float aspect, float zNear, float zFar) noexcept {
    FloatMat4 out{};
    out.m.fill(0.0f);
    const float safeAspect = aspect > 0.001f ? aspect : 1.0f;
    const float f = 1.0f / std::tan(fovYRadians * 0.5f);
    const float invDepth = 1.0f / (zNear - zFar);
    out.m[0] = f / safeAspect;
    out.m[5] = f;
    out.m[10] = (zFar + zNear) * invDepth;
    out.m[11] = (2.0f * zFar * zNear) * invDepth;
    out.m[14] = -1.0f;
    return out;
}

FloatMat4 FloatMat4::Orthographic(float halfWidth, float halfHeight, float zNear, float zFar) noexcept {
    FloatMat4 out{};
    out.m.fill(0.0f);
    const float hw = halfWidth > 0.001f ? halfWidth : 1.0f;
    const float hh = halfHeight > 0.001f ? halfHeight : 1.0f;
    const float invDepth = 1.0f / (zFar - zNear);
    out.m[0] = 1.0f / hw;
    out.m[5] = 1.0f / hh;
    out.m[10] = -2.0f * invDepth;
    out.m[11] = -(zFar + zNear) * invDepth;
    out.m[15] = 1.0f;
    return out;
}

FloatMat4 FloatMat4::LookAt(
    float eyeX, float eyeY, float eyeZ,
    float targetX, float targetY, float targetZ,
    float upX, float upY, float upZ) noexcept {
    float fx = targetX - eyeX;
    float fy = targetY - eyeY;
    float fz = targetZ - eyeZ;
    const float flen = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (flen > kEpsilon) {
        fx /= flen; fy /= flen; fz /= flen;
    } else {
        fx = 0.0f; fy = 0.0f; fz = -1.0f;
    }

    float sx = fy * upZ - fz * upY;
    float sy = fz * upX - fx * upZ;
    float sz = fx * upY - fy * upX;
    const float slen = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (slen > kEpsilon) {
        sx /= slen; sy /= slen; sz /= slen;
    } else {
        sx = 1.0f; sy = 0.0f; sz = 0.0f;
    }

    const float ux = sy * fz - sz * fy;
    const float uy = sz * fx - sx * fz;
    const float uz = sx * fy - sy * fx;

    FloatMat4 out = Identity();
    out.m[0] = sx;  out.m[1] = sy;  out.m[2] = sz;  out.m[3] = -(sx * eyeX + sy * eyeY + sz * eyeZ);
    out.m[4] = ux;  out.m[5] = uy;  out.m[6] = uz;  out.m[7] = -(ux * eyeX + uy * eyeY + uz * eyeZ);
    out.m[8] = -fx; out.m[9] = -fy; out.m[10] = -fz; out.m[11] = (fx * eyeX + fy * eyeY + fz * eyeZ);
    return out;
}

FloatMat4 FloatMat4::Trs(
    float tx, float ty, float tz,
    float qx, float qy, float qz, float qw,
    float sx, float sy, float sz) noexcept {
    const float x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
    const float xx = qx * x2, xy = qx * y2, xz = qx * z2;
    const float yy = qy * y2, yz = qy * z2, zz = qz * z2;
    const float wx = qw * x2, wy = qw * y2, wz = qw * z2;

    FloatMat4 out = Identity();
    out.m[0] = (1.0f - (yy + zz)) * sx;
    out.m[1] = (xy - wz) * sy;
    out.m[2] = (xz + wy) * sz;
    out.m[3] = tx;

    out.m[4] = (xy + wz) * sx;
    out.m[5] = (1.0f - (xx + zz)) * sy;
    out.m[6] = (yz - wx) * sz;
    out.m[7] = ty;

    out.m[8] = (xz - wy) * sx;
    out.m[9] = (yz + wx) * sy;
    out.m[10] = (1.0f - (xx + yy)) * sz;
    out.m[11] = tz;
    return out;
}

Float4 FloatMat4::TransformVec4(float x, float y, float z, float w) const noexcept {
    return Float4{
        m[0] * x + m[1] * y + m[2] * z + m[3] * w,
        m[4] * x + m[5] * y + m[6] * z + m[7] * w,
        m[8] * x + m[9] * y + m[10] * z + m[11] * w,
        m[12] * x + m[13] * y + m[14] * z + m[15] * w};
}

FloatMat4 FloatMat4::Multiply(const FloatMat4& rhs) const noexcept {
    FloatMat4 out{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += m[r * 4 + k] * rhs.m[k * 4 + c];
            }
            out.m[r * 4 + c] = sum;
        }
    }
    return out;
}

LightRhiTarget::~LightRhiTarget() noexcept {
    Shutdown();
}

const char* LightRhiTarget::BackendName() const noexcept {
    if (backend_ == LightRhiBackendKind::D3D11) {
        return "D3D11";
    }
    return backend_ == LightRhiBackendKind::OpenGL33 ? "OpenGL 3.3" : "Software";
}

bool LightRhiTarget::InitializeD3D11(
    std::uint32_t width,
    std::uint32_t height,
    void* externalDevice,
    void* externalImmediateContext) {
    Shutdown();
    ++targetGeneration_;
    width_ = std::max<std::uint32_t>(1u, width);
    height_ = std::max<std::uint32_t>(1u, height);
    if (TryInitD3D11Target(externalDevice, externalImmediateContext)) {
        backend_ = LightRhiBackendKind::D3D11;
        shadowMapRes_ = kGlShadowMapRes;
        return true;
    }
    width_ = 0;
    height_ = 0;
    return false;
}

bool LightRhiTarget::Initialize(std::uint32_t width, std::uint32_t height, bool preferOpenGlFbo) {
    Shutdown();
    ++targetGeneration_;
    width_ = std::max<std::uint32_t>(1u, width);
    height_ = std::max<std::uint32_t>(1u, height);

    if (preferOpenGlFbo && TryInitOpenGlFbo()) {
        backend_ = LightRhiBackendKind::OpenGL33;
        shadowMapRes_ = kGlShadowMapRes;
        return true;
    }

    backend_ = LightRhiBackendKind::Software;
    shadowMapRes_ = kSwShadowMapRes;
    const std::size_t pixelCount = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    colorRgba_.assign(pixelCount * 4u, 0u);
    depthBuffer_.assign(pixelCount, 1.0f);
    entityIds_.assign(pixelCount, 0u);
    return true;
}

bool LightRhiTarget::Resize(std::uint32_t width, std::uint32_t height) {
    const std::uint32_t nw = std::max<std::uint32_t>(1u, width);
    const std::uint32_t nh = std::max<std::uint32_t>(1u, height);
    if (backend_ == LightRhiBackendKind::D3D11) {
        if (nw == width_ && nh == height_ && D3D11ColorSrv() != nullptr) {
            return true;
        }
        if (TryResizeD3D11Attachments(nw, nh)) {
            width_ = nw;
            height_ = nh;
            ++targetGeneration_;
            return true;
        }
        return false;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33 && nw == width_ && nh == height_ && glFbo_ != 0u) {
        return true;
    }
    if (backend_ == LightRhiBackendKind::Software && nw == width_ && nh == height_ && !colorRgba_.empty()) {
        return true;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33 && gl_ && glFbo_ != 0u) {
        if (TryResizeOpenGlAttachments(nw, nh)) {
            width_ = nw;
            height_ = nh;
            ++targetGeneration_;
            return true;
        }
        return false;
    }
    // Software resize preserves uploaded textures & shaders!
    width_ = nw;
    height_ = nh;
    ++targetGeneration_;
    const std::size_t pixelCount = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    colorRgba_.assign(pixelCount * 4u, 0u);
    depthBuffer_.assign(pixelCount, 1.0f);
    entityIds_.assign(pixelCount, 0u);
    return true;
}

void LightRhiTarget::Shutdown() noexcept {
    ++targetGeneration_;
    for (auto& [h, rec] : textures_) {
        (void)h;
        DestroyD3D11TextureRecord(rec);
    }
#ifdef _WIN32
    if (wglGetCurrentContext() != nullptr) {
        for (const auto& [h, rec] : textures_) {
            (void)h;
            if (rec.glTextureId != 0u) {
                const GLuint t = rec.glTextureId;
                glDeleteTextures(1, &t);
            }
        }
    }
#endif
    textures_.clear();
    nextTextureHandle_ = 1u;
    pointLights_.clear();
    spotLights_.clear();
    swValidatedCustomShaders_.clear();
    shadowDepthBuffer_.clear();
    inShadowPass_ = false;
    shadowMapValid_ = false;

    DestroyD3D11Target();
    DestroyOpenGlFbo();
    colorRgba_.clear();
    depthBuffer_.clear();
    entityIds_.clear();
    width_ = 0;
    height_ = 0;
    drawCalls_ = 0;
    triangles_ = 0;
    backend_ = LightRhiBackendKind::Software;
}

RhiTextureHandle LightRhiTarget::UploadTexture2D(
    std::uint32_t width,
    std::uint32_t height,
    const std::uint8_t* rgbaPixels,
    bool linearFilter,
    bool repeatWrap,
    bool keepCpuPixels) {
    if (width == 0u || height == 0u || !rgbaPixels) {
        return kInvalidRhiTexture;
    }
    const std::size_t byteCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    CpuTextureRecord rec{};
    rec.width = width;
    rec.height = height;
    rec.linearFilter = linearFilter;
    rec.repeatWrap = repeatWrap;
    if (backend_ == LightRhiBackendKind::D3D11) {
        UploadD3D11TextureRecord(rec, rgbaPixels);
    }
    if (keepCpuPixels || !rec.d3dSrv) {
        rec.rgba.assign(rgbaPixels, rgbaPixels + byteCount);
    }
#ifdef _WIN32
    if (backend_ == LightRhiBackendKind::OpenGL33 && gl_ && wglGetCurrentContext() != nullptr) {
        ScopedGlStateGuard guard(gl_->procs);
        GLuint texId = 0;
        glGenTextures(1, &texId);
        if (texId != 0u) {
            glBindTexture(GL_TEXTURE_2D, texId);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, linearFilter ? GL_LINEAR : GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, linearFilter ? GL_LINEAR : GL_NEAREST);
            const GLenum wrap = repeatWrap ? kGlClampToEdge ^ (kGlClampToEdge ^ GL_REPEAT) : kGlClampToEdge;
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(wrap));
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(wrap));
            glTexImage2D(
                GL_TEXTURE_2D, 0, GL_RGBA8,
                static_cast<GLsizei>(width), static_cast<GLsizei>(height),
                0, GL_RGBA, GL_UNSIGNED_BYTE, rgbaPixels);
            rec.glTextureId = texId;
        }
    }
#endif

    const RhiTextureHandle handle = nextTextureHandle_++;
    textures_.emplace(handle, std::move(rec));
    return handle;
}

bool LightRhiTarget::UpdateTexture2D(
    RhiTextureHandle handle,
    std::uint32_t width,
    std::uint32_t height,
    const std::uint8_t* rgbaPixels) {
    if (handle == kInvalidRhiTexture || width == 0u || height == 0u || !rgbaPixels) {
        return false;
    }
    const auto it = textures_.find(handle);
    if (it == textures_.end() || it->second.width != width || it->second.height != height) {
        return false;
    }
    if (backend_ == LightRhiBackendKind::D3D11 && it->second.rgba.empty()) {
        return UpdateD3D11TextureRecord(it->second, rgbaPixels);
    }
    const std::size_t byteCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    if (it->second.rgba.size() != byteCount) {
        it->second.rgba.resize(byteCount);
    }
    std::memcpy(it->second.rgba.data(), rgbaPixels, byteCount);

    if (backend_ == LightRhiBackendKind::D3D11) {
        return UpdateD3D11TextureRecord(it->second, rgbaPixels);
    }
#ifdef _WIN32
    if (backend_ == LightRhiBackendKind::OpenGL33 && gl_ && it->second.glTextureId != 0u &&
        wglGetCurrentContext() != nullptr) {
        ScopedGlStateGuard guard(gl_->procs);
        glBindTexture(GL_TEXTURE_2D, it->second.glTextureId);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexSubImage2D(
            GL_TEXTURE_2D,
            0,
            0,
            0,
            static_cast<GLsizei>(width),
            static_cast<GLsizei>(height),
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            rgbaPixels);
        return true;
    }
#endif
    return true;
}

void LightRhiTarget::DestroyTexture(RhiTextureHandle handle) noexcept {
    if (handle == kInvalidRhiTexture) return;
    const auto it = textures_.find(handle);
    if (it == textures_.end()) return;
    DestroyD3D11TextureRecord(it->second);
#ifdef _WIN32
    if (it->second.glTextureId != 0u && wglGetCurrentContext() != nullptr) {
        const GLuint t = it->second.glTextureId;
        glDeleteTextures(1, &t);
    }
#endif
    textures_.erase(it);
}

bool LightRhiTarget::HasTexture(RhiTextureHandle handle) const noexcept {
    return handle != kInvalidRhiTexture && textures_.find(handle) != textures_.end();
}

std::size_t LightRhiTarget::TextureStorageBytes(RhiTextureHandle handle) const noexcept {
    const auto it = textures_.find(handle);
    if (it == textures_.end()) return 0u;
    const auto& texture = it->second;
    const bool gpuResident = texture.d3dTexture2D != nullptr || texture.glTextureId != 0u;
    return texture.rgba.size() + (gpuResident ? static_cast<std::size_t>(texture.width) * texture.height * 4u : 0u);
}

void LightRhiTarget::SampleCpuTexture(
    RhiTextureHandle handle,
    float u,
    float v,
    float& outR,
    float& outG,
    float& outB,
    float& outA) const noexcept {
    const auto it = textures_.find(handle);
    if (it == textures_.end() || it->second.width == 0u || it->second.height == 0u || it->second.rgba.empty()) {
        outR = outG = outB = outA = 1.0f;
        return;
    }
    const CpuTextureRecord& tex = it->second;
    auto wrapCoord = [&](float c) noexcept -> float {
        if (tex.repeatWrap) {
            c = c - std::floor(c);
            return c < 0.0f ? (c + 1.0f) : c;
        }
        return Clamp01(c);
    };
    const float wu = wrapCoord(u);
    const float wv = wrapCoord(v);
    const float fx = wu * static_cast<float>(tex.width) - 0.5f;
    const float fy = wv * static_cast<float>(tex.height) - 0.5f;

    auto fetch = [&](int x, int y, float& r, float& g, float& b, float& a) noexcept {
        const int w = static_cast<int>(tex.width);
        const int h = static_cast<int>(tex.height);
        if (tex.repeatWrap) {
            x = ((x % w) + w) % w;
            y = ((y % h) + h) % h;
        } else {
            x = std::clamp(x, 0, w - 1);
            y = std::clamp(y, 0, h - 1);
        }
        const std::size_t idx = (static_cast<std::size_t>(y) * tex.width + static_cast<std::size_t>(x)) * 4u;
        constexpr float kInv255 = 1.0f / 255.0f;
        r = static_cast<float>(tex.rgba[idx + 0u]) * kInv255;
        g = static_cast<float>(tex.rgba[idx + 1u]) * kInv255;
        b = static_cast<float>(tex.rgba[idx + 2u]) * kInv255;
        a = static_cast<float>(tex.rgba[idx + 3u]) * kInv255;
    };

    if (!tex.linearFilter || (tex.width == 1u && tex.height == 1u)) {
        const int ix = static_cast<int>(std::floor(wu * static_cast<float>(tex.width)));
        const int iy = static_cast<int>(std::floor(wv * static_cast<float>(tex.height)));
        fetch(ix, iy, outR, outG, outB, outA);
        return;
    }

    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const float tx = fx - static_cast<float>(x0);
    const float ty = fy - static_cast<float>(y0);

    float r00, g00, b00, a00;
    float r10, g10, b10, a10;
    float r01, g01, b01, a01;
    float r11, g11, b11, a11;
    fetch(x0, y0, r00, g00, b00, a00);
    fetch(x0 + 1, y0, r10, g10, b10, a10);
    fetch(x0, y0 + 1, r01, g01, b01, a01);
    fetch(x0 + 1, y0 + 1, r11, g11, b11, a11);

    const float r0 = r00 + (r10 - r00) * tx;
    const float g0 = g00 + (g10 - g00) * tx;
    const float b0 = b00 + (b10 - b00) * tx;
    const float a0 = a00 + (a10 - a00) * tx;

    const float r1 = r01 + (r11 - r01) * tx;
    const float g1 = g01 + (g11 - g01) * tx;
    const float b1 = b01 + (b11 - b01) * tx;
    const float a1 = a01 + (a11 - a01) * tx;

    outR = r0 + (r1 - r0) * ty;
    outG = g0 + (g1 - g0) * ty;
    outB = b0 + (b1 - b0) * ty;
    outA = a0 + (a1 - a0) * ty;
}

void LightRhiTarget::SetPointLights(const RhiPointLight* lights, std::size_t count) {
    pointLights_.clear();
    if (!lights || count == 0u) return;
    const std::size_t n = std::min(count, kMaxRhiPointLights);
    pointLights_.assign(lights, lights + n);
}

void LightRhiTarget::SetSpotLights(const RhiSpotLight* lights, std::size_t count) {
    spotLights_.clear();
    if (!lights || count == 0u) return;
    const std::size_t n = std::min(count, kMaxRhiSpotLights);
    spotLights_.assign(lights, lights + n);
}

void LightRhiTarget::ClearDynamicLights() noexcept {
    pointLights_.clear();
    spotLights_.clear();
}

void LightRhiTarget::SetEnvironment(const RhiEnvironmentSettings& env) noexcept {
    env_ = env;
}

bool LightRhiTarget::CompileCustomMaterialShader(
    const std::string& key,
    const std::string& fragSource,
    std::string* outError) {
    if (key.empty()) {
        if (outError) *outError = "Custom shader key cannot be empty";
        return false;
    }

#ifdef _WIN32
    if (backend_ == LightRhiBackendKind::OpenGL33 && gl_ && wglGetCurrentContext() != nullptr) {
        const Gl33Procs& p = gl_->procs;
        const std::string adaptedFs = AdaptCustomFragmentShaderForMrt(fragSource);
        std::string compileLog;
        const GLuint prog = LinkGlProgram(p, kMeshVs, adaptedFs.c_str(), &compileLog);
        if (prog == 0u) {
            if (outError) *outError = compileLog.empty() ? "GLSL custom fragment shader compilation failed" : compileLog;
            // Remove any stale program for this key so draws safely fall back to default PBR shader
            auto oldIt = gl_->customShaders.find(key);
            if (oldIt != gl_->customShaders.end()) {
                if (oldIt->second.program) p.deleteProgram(oldIt->second.program);
                gl_->customShaders.erase(oldIt);
            }
            return false;
        }
        auto oldIt = gl_->customShaders.find(key);
        if (oldIt != gl_->customShaders.end() && oldIt->second.program) {
            p.deleteProgram(oldIt->second.program);
        }
        CustomGlProgramEntry entry{};
        entry.program = prog;
        entry.modelLoc = p.getUniformLocation(prog, "uModel");
        entry.viewProjLoc = p.getUniformLocation(prog, "uViewProj");
        entry.normalMatLoc = p.getUniformLocation(prog, "uNormalMat");
        entry.lightViewProjLoc = p.getUniformLocation(prog, "uLightViewProj");
        entry.cameraPosLoc = p.getUniformLocation(prog, "uCameraPos");
        entry.baseColorLoc = p.getUniformLocation(prog, "uBaseColor");
        entry.lightDirLoc = p.getUniformLocation(prog, "uLightDir");
        entry.sunDirLoc = p.getUniformLocation(prog, "uSunDir");
        entry.timeLoc = p.getUniformLocation(prog, "uTime");
        entry.entityIdLoc = p.getUniformLocation(prog, "uEntityId");
        entry.baseColorTexLoc = p.getUniformLocation(prog, "uBaseColorTex");
        gl_->customShaders[key] = entry;
        swValidatedCustomShaders_[key] = fragSource;
        return true;
    }
#endif

    if (!ValidateGlslFragmentBasic(fragSource, outError)) {
        swValidatedCustomShaders_.erase(key);
        return false;
    }
    swValidatedCustomShaders_[key] = fragSource;
    return true;
}

bool LightRhiTarget::HasCustomMaterialShader(const std::string& key) const noexcept {
    if (key.empty()) return false;
#ifdef _WIN32
    if (backend_ == LightRhiBackendKind::OpenGL33 && gl_) {
        return gl_->customShaders.find(key) != gl_->customShaders.end();
    }
#endif
    return swValidatedCustomShaders_.find(key) != swValidatedCustomShaders_.end();
}

void LightRhiTarget::ClearCustomMaterialShaders() noexcept {
#ifdef _WIN32
    if (gl_ && wglGetCurrentContext() != nullptr) {
        const Gl33Procs& p = gl_->procs;
        for (const auto& [k, entry] : gl_->customShaders) {
            (void)k;
            if (entry.program && p.deleteProgram) p.deleteProgram(entry.program);
        }
        gl_->customShaders.clear();
    }
#endif
    swValidatedCustomShaders_.clear();
}

void SkinVerticesCpuScratch(
    const RhiVertex* srcVertices,
    const RhiSkinInfluence* influences,
    std::size_t vertexCount,
    const FloatMat4* jointMatrices,
    std::size_t jointCount,
    std::vector<RhiVertex>& outVerts) {
    outVerts.resize(vertexCount);
    if (!srcVertices || vertexCount == 0u) return;
    if (!influences || !jointMatrices || jointCount == 0u) {
        std::memcpy(outVerts.data(), srcVertices, vertexCount * sizeof(RhiVertex));
        return;
    }
    for (std::size_t vi = 0u; vi < vertexCount; ++vi) {
        const RhiVertex& sv = srcVertices[vi];
        const RhiSkinInfluence& inf = influences[vi];
        float px = 0.0f, py = 0.0f, pz = 0.0f;
        float nx = 0.0f, ny = 0.0f, nz = 0.0f;
        float wSum = 0.0f;
        for (int k = 0; k < 4; ++k) {
            const float w = inf.weights[k];
            if (w <= 1e-6f) continue;
            const std::size_t jIdx = static_cast<std::size_t>(inf.joints[k]);
            if (jIdx >= jointCount) continue;
            const FloatMat4& jm = jointMatrices[jIdx];
            const Float4 tp = jm.TransformVec4(sv.px, sv.py, sv.pz, 1.0f);
            const Float4 tn = jm.TransformVec4(sv.nx, sv.ny, sv.nz, 0.0f);
            px += tp.x * w; py += tp.y * w; pz += tp.z * w;
            nx += tn.x * w; ny += tn.y * w; nz += tn.z * w;
            wSum += w;
        }
        RhiVertex dv = sv;
        if (wSum > 1e-5f) {
            const float invW = 1.0f / wSum;
            dv.px = px * invW; dv.py = py * invW; dv.pz = pz * invW;
            const float nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nLen > 1e-6f) {
                dv.nx = nx / nLen; dv.ny = ny / nLen; dv.nz = nz / nLen;
            }
        }
        outVerts[vi] = dv;
    }
}

void LightRhiTarget::BeginShadowPass(
    const RhiDirectionalLight& light,
    float focusX,
    float focusY,
    float focusZ) {
    BeginShadowCascadePass(0u, 1u, light, focusX, focusY, focusZ, light.shadowOrthoExtent);
}

void LightRhiTarget::BeginShadowCascadePass(
    std::uint32_t cascadeIndex,
    std::uint32_t totalCascades,
    const RhiDirectionalLight& light,
    float focusX,
    float focusY,
    float focusZ,
    float cascadeOrthoExtent) {
    const std::uint32_t clampedTotal = std::clamp<std::uint32_t>(totalCascades, 1u, kMaxRhiShadowCascades);
    const std::uint32_t clampedIdx = std::min<std::uint32_t>(cascadeIndex, clampedTotal - 1u);
    RhiDirectionalLight cascadeLight = light;
    cascadeLight.shadowOrthoExtent = std::max(2.0f, cascadeOrthoExtent);
    const FloatMat4 vp = ComputeDirectionalLightViewProj(cascadeLight, focusX, focusY, focusZ);
    if (clampedIdx == 0u) {
        lightViewProj_ = vp;
        lightViewProjCascade1_ = vp;
        shadowMapValid_ = false;
    } else {
        lightViewProjCascade1_ = vp;
    }
    activeShadowCascade_ = clampedIdx;
    shadowCascadeCount_ = clampedTotal;
    inShadowPass_ = true;

    if (backend_ == LightRhiBackendKind::D3D11) {
        BeginD3D11ShadowPass();
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        if (clampedIdx == 0u) {
            BeginGlShadowPass();
        }
        return;
    }

    shadowMapRes_ = kSwShadowMapRes;
    const std::size_t atlasWidth = static_cast<std::size_t>(shadowMapRes_) * kMaxRhiShadowCascades;
    if (clampedIdx == 0u || shadowDepthBuffer_.size() != atlasWidth * shadowMapRes_) {
        shadowDepthBuffer_.assign(atlasWidth * static_cast<std::size_t>(shadowMapRes_), 1.0f);
    }
}

void LightRhiTarget::DrawShadowCaster(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix) {
    if (!inShadowPass_ || !vertices || !indices || vertexCount == 0u || indexCount < 3u) {
        return;
    }
    if (backend_ == LightRhiBackendKind::D3D11) {
        DrawD3D11ShadowCaster(vertices, vertexCount, indices, indexCount, modelMatrix);
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        if (activeShadowCascade_ == 0u) {
            DrawGlShadowCaster(vertices, vertexCount, indices, indexCount, modelMatrix);
        }
        return;
    }

    const FloatMat4& activeVp = (activeShadowCascade_ == 0u) ? lightViewProj_ : lightViewProjCascade1_;
    const FloatMat4 lightMvp = activeVp.Multiply(modelMatrix);
    const float fRes = static_cast<float>(shadowMapRes_);
    const std::size_t atlasWidth = static_cast<std::size_t>(shadowMapRes_) * kMaxRhiShadowCascades;
    const std::size_t xBase = static_cast<std::size_t>(activeShadowCascade_) * static_cast<std::size_t>(shadowMapRes_);

    struct ShadowVert {
        float sx = 0.0f;
        float sy = 0.0f;
        float ndcZ = 1.0f;
        bool valid = false;
    };
    std::vector<ShadowVert> proj(vertexCount);
    for (std::size_t i = 0; i < vertexCount; ++i) {
        const RhiVertex& v = vertices[i];
        const Float4 clip = lightMvp.TransformVec4(v.px, v.py, v.pz, 1.0f);
        if (std::fabs(clip.w) < kEpsilon) continue;
        const float invW = 1.0f / clip.w;
        const float ndcX = clip.x * invW;
        const float ndcY = clip.y * invW;
        const float ndcZ = clip.z * invW * 0.5f + 0.5f;
        proj[i].sx = (ndcX * 0.5f + 0.5f) * fRes;
        proj[i].sy = (0.5f - ndcY * 0.5f) * fRes;
        proj[i].ndcZ = ndcZ;
        proj[i].valid = true;
    }

    const int maxIdx = static_cast<int>(shadowMapRes_) - 1;
    for (std::size_t t = 0; t + 2 < indexCount; t += 3) {
        const std::uint32_t i0 = indices[t];
        const std::uint32_t i1 = indices[t + 1];
        const std::uint32_t i2 = indices[t + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        const ShadowVert& v0 = proj[i0];
        const ShadowVert& v1 = proj[i1];
        const ShadowVert& v2 = proj[i2];
        if (!v0.valid || !v1.valid || !v2.valid) continue;

        const float area = (v1.sx - v0.sx) * (v2.sy - v0.sy) - (v1.sy - v0.sy) * (v2.sx - v0.sx);
        if (std::fabs(area) < 0.001f) continue;

        const int minX = std::max(0, static_cast<int>(std::floor(std::min({v0.sx, v1.sx, v2.sx}))));
        const int maxX = std::min(maxIdx, static_cast<int>(std::ceil(std::max({v0.sx, v1.sx, v2.sx}))));
        const int minY = std::max(0, static_cast<int>(std::floor(std::min({v0.sy, v1.sy, v2.sy}))));
        const int maxY = std::min(maxIdx, static_cast<int>(std::ceil(std::max({v0.sy, v1.sy, v2.sy}))));
        if (minX > maxX || minY > maxY) continue;

        const float invArea = 1.0f / area;
        for (int py = minY; py <= maxY; ++py) {
            const float cy = static_cast<float>(py) + 0.5f;
            for (int px = minX; px <= maxX; ++px) {
                const float cx = static_cast<float>(px) + 0.5f;
                const float w0 = ((v1.sx - cx) * (v2.sy - cy) - (v1.sy - cy) * (v2.sx - cx)) * invArea;
                const float w1 = ((v2.sx - cx) * (v0.sy - cy) - (v2.sy - cy) * (v0.sx - cx)) * invArea;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < -0.0001f || w1 < -0.0001f || w2 < -0.0001f) continue;

                const float z = w0 * v0.ndcZ + w1 * v1.ndcZ + w2 * v2.ndcZ;
                if (z < 0.0f || z > 1.0f) continue;
                const std::size_t idx = static_cast<std::size_t>(py) * atlasWidth + xBase + static_cast<std::size_t>(px);
                if (idx < shadowDepthBuffer_.size() && z < shadowDepthBuffer_[idx]) {
                    shadowDepthBuffer_[idx] = z;
                }
            }
        }
    }
}

void LightRhiTarget::DrawSkinnedShadowCaster(
    const RhiVertex* vertices,
    const RhiSkinInfluence* skinInfluences,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4* jointMatrices,
    std::size_t jointCount) {
    if (!inShadowPass_ || !vertices || !indices || vertexCount == 0u || indexCount < 3u) {
        return;
    }
    if (!skinInfluences || !jointMatrices || jointCount == 0u) {
        DrawShadowCaster(vertices, vertexCount, indices, indexCount, modelMatrix);
        return;
    }
    if (backend_ == LightRhiBackendKind::D3D11) {
        DrawD3D11SkinnedShadowCaster(
            vertices, skinInfluences, vertexCount, indices, indexCount, modelMatrix, jointMatrices, jointCount);
        return;
    }
    SkinVerticesCpuScratch(vertices, skinInfluences, vertexCount, jointMatrices, jointCount, cpuSkinnedScratch_);
    DrawShadowCaster(cpuSkinnedScratch_.data(), cpuSkinnedScratch_.size(), indices, indexCount, modelMatrix);
}

void LightRhiTarget::EndShadowPass() {
    if (!inShadowPass_) return;
    inShadowPass_ = false;
    shadowMapValid_ = true;
    if (backend_ == LightRhiBackendKind::D3D11) {
        EndD3D11ShadowPass();
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        if (activeShadowCascade_ == 0u) {
            EndGlShadowPass();
        }
    }
}

float LightRhiTarget::SampleShadowMapSw(float worldX, float worldY, float worldZ, float bias) const noexcept {
    if (!shadowMapValid_ || shadowDepthBuffer_.empty() || shadowMapRes_ == 0u) {
        return 0.0f;
    }
    const std::size_t atlasWidth = static_cast<std::size_t>(shadowMapRes_) * kMaxRhiShadowCascades;
    auto sampleCascade = [&](const FloatMat4& vp, std::uint32_t cascadeIdx, float& outShadow, float& outMaxAbsNdc) -> bool {
        const Float4 lp = vp.TransformVec4(worldX, worldY, worldZ, 1.0f);
        if (std::fabs(lp.w) < kEpsilon) return false;
        const float invW = 1.0f / lp.w;
        const float ndcX = lp.x * invW;
        const float ndcY = lp.y * invW;
        const float ndcZ = lp.z * invW;
        outMaxAbsNdc = std::max({std::fabs(ndcX), std::fabs(ndcY), std::fabs(ndcZ)});
        const float u = ndcX * 0.5f + 0.5f;
        const float v = 0.5f - ndcY * 0.5f;
        const float curZ = ndcZ * 0.5f + 0.5f;
        if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f || curZ > 1.0f || curZ < 0.0f) {
            return false;
        }
        const int cx = static_cast<int>(u * static_cast<float>(shadowMapRes_));
        const int cy = static_cast<int>(v * static_cast<float>(shadowMapRes_));
        const int maxC = static_cast<int>(shadowMapRes_) - 1;
        const std::size_t xBase = static_cast<std::size_t>(cascadeIdx) * static_cast<std::size_t>(shadowMapRes_);
        float occluded = 0.0f;
        for (int dy = -1; dy <= 1; ++dy) {
            const int sy = std::clamp(cy + dy, 0, maxC);
            for (int dx = -1; dx <= 1; ++dx) {
                const int sx = std::clamp(cx + dx, 0, maxC);
                const std::size_t idx = static_cast<std::size_t>(sy) * atlasWidth + xBase + static_cast<std::size_t>(sx);
                if (idx < shadowDepthBuffer_.size() && curZ - bias > shadowDepthBuffer_[idx]) {
                    occluded += 1.0f;
                }
            }
        }
        outShadow = occluded / 9.0f;
        return true;
    };

    float s0 = 0.0f, max0 = 2.0f;
    const bool in0 = sampleCascade(lightViewProj_, 0u, s0, max0);
    if (shadowCascadeCount_ <= 1u) {
        return in0 ? s0 : 0.0f;
    }
    if (in0 && max0 < 0.80f) {
        return s0;
    }
    float s1 = 0.0f, max1 = 2.0f;
    const bool in1 = sampleCascade(lightViewProjCascade1_, 1u, s1, max1);
    if (in0 && in1 && max0 < 0.96f) {
        const float blend = Smoothstep(0.80f, 0.96f, max0);
        return s0 + (s1 - s0) * blend;
    }
    if (in1) return s1;
    return in0 ? s0 : 0.0f;
}

bool LightRhiTarget::TryInitOpenGlFbo() {
#ifdef _WIN32
    if (wglGetCurrentContext() == nullptr || glGetString(GL_VERSION) == nullptr) {
        return false;
    }
    const Gl33Procs procs = LoadGl33Procs();
    if (!procs.Valid()) {
        return false;
    }

    auto state = std::make_unique<GlPipelineState>();
    state->procs = procs;
    ScopedGlStateGuard guard(state->procs);

    // 1. Compile all four GLSL 330 Core shaders
    state->skyProgram = LinkGlProgram(procs, kSkyVs, kSkyFs);
    state->shadowProgram = LinkGlProgram(procs, kShadowVs, kShadowFs);
    state->meshProgram = LinkGlProgram(procs, kMeshVs, kMeshFs);
    state->lineProgram = LinkGlProgram(procs, kLineVs, kLineFs);
    if (state->skyProgram == 0 || state->shadowProgram == 0 || state->meshProgram == 0 || state->lineProgram == 0) {
        if (state->skyProgram) procs.deleteProgram(state->skyProgram);
        if (state->shadowProgram) procs.deleteProgram(state->shadowProgram);
        if (state->meshProgram) procs.deleteProgram(state->meshProgram);
        if (state->lineProgram) procs.deleteProgram(state->lineProgram);
        return false;
    }

    state->skyTopLoc = procs.getUniformLocation(state->skyProgram, "uTopColor");
    state->skyHorizonLoc = procs.getUniformLocation(state->skyProgram, "uHorizonColor");
    state->skyBottomLoc = procs.getUniformLocation(state->skyProgram, "uBottomColor");
    state->skyUseProcLoc = procs.getUniformLocation(state->skyProgram, "uUseProceduralSky");

    state->shadowModelLoc = procs.getUniformLocation(state->shadowProgram, "uModel");
    state->shadowLightVpLoc = procs.getUniformLocation(state->shadowProgram, "uLightViewProj");

    state->meshModelLoc = procs.getUniformLocation(state->meshProgram, "uModel");
    state->meshViewProjLoc = procs.getUniformLocation(state->meshProgram, "uViewProj");
    state->meshNormalMatLoc = procs.getUniformLocation(state->meshProgram, "uNormalMat");
    state->meshLightViewProjLoc = procs.getUniformLocation(state->meshProgram, "uLightViewProj");
    state->meshBaseColorLoc = procs.getUniformLocation(state->meshProgram, "uBaseColor");
    state->meshEmissiveColorLoc = procs.getUniformLocation(state->meshProgram, "uEmissiveColor");
    state->meshMatParamsLoc = procs.getUniformLocation(state->meshProgram, "uMatParams");
    state->meshHasTexturesLoc = procs.getUniformLocation(state->meshProgram, "uHasTextures");
    state->meshLightDirLoc = procs.getUniformLocation(state->meshProgram, "uLightDir");
    state->meshLightColorIntLoc = procs.getUniformLocation(state->meshProgram, "uLightColorInt");
    state->meshAmbientLoc = procs.getUniformLocation(state->meshProgram, "uAmbient");
    state->meshCameraPosLoc = procs.getUniformLocation(state->meshProgram, "uCameraPos");
    state->meshEntityIdLoc = procs.getUniformLocation(state->meshProgram, "uEntityId");
    state->meshBaseColorTexLoc = procs.getUniformLocation(state->meshProgram, "uBaseColorTex");
    state->meshNormalTexLoc = procs.getUniformLocation(state->meshProgram, "uNormalTex");
    state->meshMetRoughTexLoc = procs.getUniformLocation(state->meshProgram, "uMetallicRoughnessTex");
    state->meshEmissiveTexLoc = procs.getUniformLocation(state->meshProgram, "uEmissiveTex");
    state->meshShadowMapLoc = procs.getUniformLocation(state->meshProgram, "uShadowMap");
    state->meshShadowParamsLoc = procs.getUniformLocation(state->meshProgram, "uShadowParams");
    state->meshSpriteMaskTintLoc = procs.getUniformLocation(state->meshProgram, "uSpriteMaskTint");
    state->meshPointCountLoc = procs.getUniformLocation(state->meshProgram, "uPointLightCount");
    state->meshPointPosRangeLoc = procs.getUniformLocation(state->meshProgram, "uPointLightPosRange");
    state->meshPointColorIntLoc = procs.getUniformLocation(state->meshProgram, "uPointLightColorInt");
    state->meshSpotCountLoc = procs.getUniformLocation(state->meshProgram, "uSpotLightCount");
    state->meshSpotPosRangeLoc = procs.getUniformLocation(state->meshProgram, "uSpotLightPosRange");
    state->meshSpotDirInnerLoc = procs.getUniformLocation(state->meshProgram, "uSpotLightDirInner");
    state->meshSpotColorIntLoc = procs.getUniformLocation(state->meshProgram, "uSpotLightColorInt");
    state->meshSpotOuterCosLoc = procs.getUniformLocation(state->meshProgram, "uSpotLightOuterCos");
    state->meshSkyTopLoc = procs.getUniformLocation(state->meshProgram, "uSkyTop");
    state->meshSkyHorizonLoc = procs.getUniformLocation(state->meshProgram, "uSkyHorizon");
    state->meshGroundColorLoc = procs.getUniformLocation(state->meshProgram, "uGroundColor");
    state->meshFogColorDensityLoc = procs.getUniformLocation(state->meshProgram, "uFogColorDensity");
    state->meshEnvParamsLoc = procs.getUniformLocation(state->meshProgram, "uEnvParams");

    state->lineViewProjLoc = procs.getUniformLocation(state->lineProgram, "uViewProj");

    // 2. Allocate 1x1 white fallback texture
    glGenTextures(1, &state->whiteTex);
    glBindTexture(GL_TEXTURE_2D, state->whiteTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    const std::uint8_t whitePx[4] = {255u, 255u, 255u, 255u};
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, whitePx);

    // 3. Allocate 2048x2048 directional shadow map FBO + depth texture
    glGenTextures(1, &state->shadowDepthTex);
    glBindTexture(GL_TEXTURE_2D, state->shadowDepthTex);
    glTexImage2D(
        GL_TEXTURE_2D, 0, kGlDepthComponent24,
        static_cast<GLsizei>(kGlShadowMapRes), static_cast<GLsizei>(kGlShadowMapRes),
        0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(kGlClampToBorder));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(kGlClampToBorder));
    const float borderCol[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, borderCol);

    procs.genFramebuffers(1, &state->shadowFbo);
    procs.bindFramebuffer(kGlFramebuffer, state->shadowFbo);
    procs.framebufferTexture2D(kGlFramebuffer, kGlDepthAttachment, GL_TEXTURE_2D, state->shadowDepthTex, 0);
    const GLenum noneBuf = GL_NONE;
    procs.drawBuffers(1, &noneBuf);
    glReadBuffer(GL_NONE);
    const GLenum shadowStatus = procs.checkFramebufferStatus(kGlFramebuffer);

    // 4. Allocate VAOs/VBOs/EBOs
    procs.genVertexArrays(1, &state->skyVao);
    procs.genVertexArrays(1, &state->dynMeshVao);
    procs.genBuffers(1, &state->dynMeshVbo);
    procs.genBuffers(1, &state->dynMeshEbo);
    procs.bindVertexArray(state->dynMeshVao);
    procs.bindBuffer(kGlArrayBuffer, state->dynMeshVbo);
    procs.bindBuffer(kGlElementArrayBuffer, state->dynMeshEbo);
    const GLsizei meshStride = static_cast<GLsizei>(sizeof(RhiVertex));
    procs.enableVertexAttribArray(0);
    procs.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, px)));
    procs.enableVertexAttribArray(1);
    procs.vertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, nx)));
    procs.enableVertexAttribArray(2);
    procs.vertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, u)));
    procs.enableVertexAttribArray(3);
    procs.vertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, r)));

    procs.genVertexArrays(1, &state->lineVao);
    procs.genBuffers(1, &state->lineVbo);
    procs.bindVertexArray(state->lineVao);
    procs.bindBuffer(kGlArrayBuffer, state->lineVbo);
    const GLsizei lineStride = static_cast<GLsizei>(sizeof(GlLineVertex));
    procs.enableVertexAttribArray(0);
    procs.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, lineStride, reinterpret_cast<const void*>(offsetof(GlLineVertex, px)));
    procs.enableVertexAttribArray(1);
    procs.vertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, lineStride, reinterpret_cast<const void*>(offsetof(GlLineVertex, r)));
    procs.enableVertexAttribArray(2);
    procs.vertexAttribIPointer(2, 2, GL_UNSIGNED_INT, lineStride, reinterpret_cast<const void*>(offsetof(GlLineVertex, idLo)));

    // 5. Create MRT FBO: Color0 (RGBA8) + Color1 (RG32UI EntityID) + Depth24 RBO
    GLuint colorTex = 0;
    glGenTextures(1, &colorTex);
    glBindTexture(GL_TEXTURE_2D, colorTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(kGlClampToEdge));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(kGlClampToEdge));
    glTexImage2D(
        GL_TEXTURE_2D, 0, GL_RGBA8,
        static_cast<GLsizei>(width_), static_cast<GLsizei>(height_),
        0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);

    GLuint pickTex = 0;
    glGenTextures(1, &pickTex);
    glBindTexture(GL_TEXTURE_2D, pickTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(kGlClampToEdge));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(kGlClampToEdge));
    glTexImage2D(
        GL_TEXTURE_2D, 0, kGlRg32ui,
        static_cast<GLsizei>(width_), static_cast<GLsizei>(height_),
        0, kGlRgInteger, GL_UNSIGNED_INT, nullptr);

    GLuint rbo = 0;
    procs.genRenderbuffers(1, &rbo);
    procs.bindRenderbuffer(kGlRenderbuffer, rbo);
    procs.renderbufferStorage(
        kGlRenderbuffer, kGlDepthComponent24,
        static_cast<GLsizei>(width_), static_cast<GLsizei>(height_));

    GLuint fbo = 0;
    procs.genFramebuffers(1, &fbo);
    procs.bindFramebuffer(kGlFramebuffer, fbo);
    procs.framebufferTexture2D(kGlFramebuffer, kGlColorAttachment0, GL_TEXTURE_2D, colorTex, 0);
    procs.framebufferTexture2D(kGlFramebuffer, kGlColorAttachment1, GL_TEXTURE_2D, pickTex, 0);
    procs.framebufferRenderbuffer(kGlFramebuffer, kGlDepthAttachment, kGlRenderbuffer, rbo);

    const GLenum bufs[2] = {kGlColorAttachment0, kGlColorAttachment1};
    procs.drawBuffers(2, bufs);
    const GLenum status = procs.checkFramebufferStatus(kGlFramebuffer);

    if (colorTex == 0 || pickTex == 0 || rbo == 0 || fbo == 0 ||
        status != kGlFramebufferComplete || shadowStatus != kGlFramebufferComplete) {
        if (fbo) procs.deleteFramebuffers(1, &fbo);
        if (rbo) procs.deleteRenderbuffers(1, &rbo);
        if (colorTex) glDeleteTextures(1, &colorTex);
        if (pickTex) glDeleteTextures(1, &pickTex);
        if (state->shadowFbo) procs.deleteFramebuffers(1, &state->shadowFbo);
        if (state->shadowDepthTex) glDeleteTextures(1, &state->shadowDepthTex);
        if (state->whiteTex) glDeleteTextures(1, &state->whiteTex);
        procs.deleteVertexArrays(1, &state->skyVao);
        procs.deleteVertexArrays(1, &state->dynMeshVao);
        procs.deleteBuffers(1, &state->dynMeshVbo);
        procs.deleteBuffers(1, &state->dynMeshEbo);
        procs.deleteVertexArrays(1, &state->lineVao);
        procs.deleteBuffers(1, &state->lineVbo);
        procs.deleteProgram(state->skyProgram);
        procs.deleteProgram(state->shadowProgram);
        procs.deleteProgram(state->meshProgram);
        procs.deleteProgram(state->lineProgram);
        return false;
    }

    glFbo_ = fbo;
    glColorTex_ = colorTex;
    glPickTex_ = pickTex;
    glDepthRbo_ = rbo;
    gl_ = std::move(state);
    return true;
#else
    return false;
#endif
}

bool LightRhiTarget::TryResizeOpenGlAttachments(std::uint32_t newWidth, std::uint32_t newHeight) {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr) {
        return false;
    }
    ScopedGlStateGuard guard(gl_->procs);
    glBindTexture(GL_TEXTURE_2D, glColorTex_);
    glTexImage2D(
        GL_TEXTURE_2D, 0, GL_RGBA8,
        static_cast<GLsizei>(newWidth), static_cast<GLsizei>(newHeight),
        0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);

    glBindTexture(GL_TEXTURE_2D, glPickTex_);
    glTexImage2D(
        GL_TEXTURE_2D, 0, kGlRg32ui,
        static_cast<GLsizei>(newWidth), static_cast<GLsizei>(newHeight),
        0, kGlRgInteger, GL_UNSIGNED_INT, nullptr);

    gl_->procs.bindRenderbuffer(kGlRenderbuffer, glDepthRbo_);
    gl_->procs.renderbufferStorage(
        kGlRenderbuffer, kGlDepthComponent24,
        static_cast<GLsizei>(newWidth), static_cast<GLsizei>(newHeight));

    gl_->procs.bindFramebuffer(kGlFramebuffer, glFbo_);
    return gl_->procs.checkFramebufferStatus(kGlFramebuffer) == kGlFramebufferComplete;
#else
    (void)newWidth;
    (void)newHeight;
    return false;
#endif
}

void LightRhiTarget::DestroyOpenGlFbo() noexcept {
#ifdef _WIN32
    const bool hasCtx = (wglGetCurrentContext() != nullptr);
    if (gl_) {
        if (hasCtx) {
            if (gl_->shadowSavedState.valid) {
                gl_->shadowSavedState.Restore(gl_->procs);
            }
            if (gl_->frameSavedState.valid) {
                gl_->frameSavedState.Restore(gl_->procs);
            }
            const Gl33Procs& p = gl_->procs;
            for (const auto& [k, entry] : gl_->customShaders) {
                (void)k;
                if (entry.program && p.deleteProgram) p.deleteProgram(entry.program);
            }
            gl_->customShaders.clear();
            for (const auto& cm : gl_->meshCache) {
                if (cm.vao && p.deleteVertexArrays) p.deleteVertexArrays(1, &cm.vao);
                if (cm.vbo && p.deleteBuffers) p.deleteBuffers(1, &cm.vbo);
                if (cm.ebo && p.deleteBuffers) p.deleteBuffers(1, &cm.ebo);
            }
            if (gl_->shadowFbo && p.deleteFramebuffers) p.deleteFramebuffers(1, &gl_->shadowFbo);
            if (gl_->shadowDepthTex) glDeleteTextures(1, &gl_->shadowDepthTex);
            if (gl_->whiteTex) glDeleteTextures(1, &gl_->whiteTex);
            if (gl_->skyVao && p.deleteVertexArrays) p.deleteVertexArrays(1, &gl_->skyVao);
            if (gl_->dynMeshVao && p.deleteVertexArrays) p.deleteVertexArrays(1, &gl_->dynMeshVao);
            if (gl_->dynMeshVbo && p.deleteBuffers) p.deleteBuffers(1, &gl_->dynMeshVbo);
            if (gl_->dynMeshEbo && p.deleteBuffers) p.deleteBuffers(1, &gl_->dynMeshEbo);
            if (gl_->lineVao && p.deleteVertexArrays) p.deleteVertexArrays(1, &gl_->lineVao);
            if (gl_->lineVbo && p.deleteBuffers) p.deleteBuffers(1, &gl_->lineVbo);
            if (gl_->skyProgram && p.deleteProgram) p.deleteProgram(gl_->skyProgram);
            if (gl_->shadowProgram && p.deleteProgram) p.deleteProgram(gl_->shadowProgram);
            if (gl_->meshProgram && p.deleteProgram) p.deleteProgram(gl_->meshProgram);
            if (gl_->lineProgram && p.deleteProgram) p.deleteProgram(gl_->lineProgram);
        }
        gl_.reset();
    }
    if (hasCtx) {
        const Gl33Procs p = LoadGl33Procs();
        if (glFbo_ != 0 && p.deleteFramebuffers) {
            const GLuint f = glFbo_;
            p.deleteFramebuffers(1, &f);
        }
        if (glDepthRbo_ != 0 && p.deleteRenderbuffers) {
            const GLuint r = glDepthRbo_;
            p.deleteRenderbuffers(1, &r);
        }
        if (glColorTex_ != 0) {
            const GLuint t = glColorTex_;
            glDeleteTextures(1, &t);
        }
        if (glPickTex_ != 0) {
            const GLuint pt = glPickTex_;
            glDeleteTextures(1, &pt);
        }
    }
#endif
    glFbo_ = 0;
    glColorTex_ = 0;
    glPickTex_ = 0;
    glDepthRbo_ = 0;
}

void LightRhiTarget::BeginGlShadowPass() {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr || gl_->shadowFbo == 0u) return;
    const Gl33Procs& p = gl_->procs;
    if (!gl_->shadowSavedState.valid) {
        gl_->shadowSavedState.Capture(p);
    }
    p.bindFramebuffer(kGlFramebuffer, gl_->shadowFbo);
    glViewport(0, 0, static_cast<GLsizei>(kGlShadowMapRes), static_cast<GLsizei>(kGlShadowMapRes));
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glClearDepth(1.0);
    glClear(GL_DEPTH_BUFFER_BIT);
    p.useProgram(gl_->shadowProgram);
    p.uniformMatrix4fv(gl_->shadowLightVpLoc, 1, GL_TRUE, lightViewProj_.m.data());
#endif
}

void LightRhiTarget::DrawGlShadowCaster(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix) {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr || gl_->shadowFbo == 0u) return;
    const Gl33Procs& p = gl_->procs;
    p.useProgram(gl_->shadowProgram);
    p.uniformMatrix4fv(gl_->shadowModelLoc, 1, GL_TRUE, modelMatrix.m.data());
    p.uniformMatrix4fv(gl_->shadowLightVpLoc, 1, GL_TRUE, lightViewProj_.m.data());

    const std::uintptr_t vPtr = reinterpret_cast<std::uintptr_t>(vertices);
    const std::uintptr_t iPtr = reinterpret_cast<std::uintptr_t>(indices);
    const float checksum = vertices[0].px + vertices[vertexCount - 1].pz * 13.0f + static_cast<float>(indices[0]);
    GLuint targetVao = 0;
    for (const auto& cm : gl_->meshCache) {
        if (cm.verticesPtr == vPtr && cm.vertexCount == vertexCount &&
            cm.indicesPtr == iPtr && cm.indexCount == indexCount &&
            cm.checksum == checksum) {
            targetVao = cm.vao;
            break;
        }
    }
    if (targetVao != 0u) {
        p.bindVertexArray(targetVao);
    } else {
        p.bindVertexArray(gl_->dynMeshVao);
        p.bindBuffer(kGlArrayBuffer, gl_->dynMeshVbo);
        p.bufferData(kGlArrayBuffer, static_cast<GlSizeiptr>(vertexCount * sizeof(RhiVertex)), vertices, kGlStreamDraw);
        p.bindBuffer(kGlElementArrayBuffer, gl_->dynMeshEbo);
        p.bufferData(kGlElementArrayBuffer, static_cast<GlSizeiptr>(indexCount * sizeof(std::uint32_t)), indices, kGlStreamDraw);
    }
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(indexCount), GL_UNSIGNED_INT, nullptr);
#else
    (void)vertices; (void)vertexCount; (void)indices; (void)indexCount; (void)modelMatrix;
#endif
}

void LightRhiTarget::EndGlShadowPass() {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr) return;
    if (gl_->shadowSavedState.valid) {
        gl_->shadowSavedState.Restore(gl_->procs);
    }
#endif
}

void LightRhiTarget::BeginFrame(
    float clearTopR, float clearTopG, float clearTopB,
    float clearBottomR, float clearBottomG, float clearBottomB) {
    drawCalls_ = 0;
    triangles_ = 0;
    if (width_ == 0 || height_ == 0) return;

    if (backend_ == LightRhiBackendKind::D3D11) {
        BeginD3D11Frame(clearTopR, clearTopG, clearTopB, clearBottomR, clearBottomG, clearBottomB);
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        BeginGlFrame(clearTopR, clearTopG, clearTopB, clearBottomR, clearBottomG, clearBottomB);
        return;
    }

    std::fill(depthBuffer_.begin(), depthBuffer_.end(), 1.0f);
    std::fill(entityIds_.begin(), entityIds_.end(), 0u);

    for (std::uint32_t y = 0; y < height_; ++y) {
        const float t = height_ > 1u ? static_cast<float>(y) / static_cast<float>(height_ - 1u) : 0.0f;
        float cr = 0.0f, cg = 0.0f, cb = 0.0f;
        if (env_.useProceduralSky) {
            if (t < 0.55f) {
                const float f = Smoothstep(0.0f, 0.55f, t);
                cr = env_.skyTop[0] + (env_.skyHorizon[0] - env_.skyTop[0]) * f;
                cg = env_.skyTop[1] + (env_.skyHorizon[1] - env_.skyTop[1]) * f;
                cb = env_.skyTop[2] + (env_.skyHorizon[2] - env_.skyTop[2]) * f;
            } else {
                const float f = Smoothstep(0.55f, 1.0f, t);
                cr = env_.skyHorizon[0] + (env_.groundColor[0] - env_.skyHorizon[0]) * f;
                cg = env_.skyHorizon[1] + (env_.groundColor[1] - env_.skyHorizon[1]) * f;
                cb = env_.skyHorizon[2] + (env_.groundColor[2] - env_.skyHorizon[2]) * f;
            }
        } else {
            cr = clearTopR + (clearBottomR - clearTopR) * t;
            cg = clearTopG + (clearBottomG - clearTopG) * t;
            cb = clearTopB + (clearBottomB - clearTopB) * t;
        }
        const std::uint8_t r = FloatToByte(cr);
        const std::uint8_t g = FloatToByte(cg);
        const std::uint8_t b = FloatToByte(cb);
        std::uint8_t* row = colorRgba_.data() + static_cast<std::size_t>(y) * width_ * 4u;
        for (std::uint32_t x = 0; x < width_; ++x) {
            row[x * 4u + 0u] = r;
            row[x * 4u + 1u] = g;
            row[x * 4u + 2u] = b;
            row[x * 4u + 3u] = 255u;
        }
    }
}

void LightRhiTarget::BeginGlFrame(
    float clearTopR, float clearTopG, float clearTopB,
    float clearBottomR, float clearBottomG, float clearBottomB) {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr) return;
    const Gl33Procs& p = gl_->procs;
    if (!gl_->frameSavedState.valid) {
        gl_->frameSavedState.Capture(p);
    }
    gl_->depthLines.clear();
    gl_->overlayLines.clear();
    gl_->hasLineViewProj = false;

    p.bindFramebuffer(kGlFramebuffer, glFbo_);
    glViewport(0, 0, static_cast<GLsizei>(width_), static_cast<GLsizei>(height_));
    glDisable(GL_SCISSOR_TEST);

    const GLenum drawBufs[2] = {kGlColorAttachment0, kGlColorAttachment1};
    p.drawBuffers(2, drawBufs);

    glDepthMask(GL_TRUE);
    glClearDepth(1.0);
    glClear(GL_DEPTH_BUFFER_BIT);
    const GLuint zeroPick[4] = {0u, 0u, 0u, 0u};
    p.clearBufferuiv(kGlColor, 1, zeroPick);

    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);

    p.useProgram(gl_->skyProgram);
    if (env_.useProceduralSky) {
        p.uniform3f(gl_->skyTopLoc, env_.skyTop[0], env_.skyTop[1], env_.skyTop[2]);
        p.uniform3f(gl_->skyHorizonLoc, env_.skyHorizon[0], env_.skyHorizon[1], env_.skyHorizon[2]);
        p.uniform3f(gl_->skyBottomLoc, env_.groundColor[0], env_.groundColor[1], env_.groundColor[2]);
        p.uniform1f(gl_->skyUseProcLoc, 1.0f);
    } else {
        p.uniform3f(gl_->skyTopLoc, clearTopR, clearTopG, clearTopB);
        p.uniform3f(gl_->skyHorizonLoc, (clearTopR + clearBottomR) * 0.5f, (clearTopG + clearBottomG) * 0.5f, (clearTopB + clearBottomB) * 0.5f);
        p.uniform3f(gl_->skyBottomLoc, clearBottomR, clearBottomG, clearBottomB);
        p.uniform1f(gl_->skyUseProcLoc, 0.0f);
    }
    p.bindVertexArray(gl_->skyVao);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
#else
    (void)clearTopR; (void)clearTopG; (void)clearTopB;
    (void)clearBottomR; (void)clearBottomG; (void)clearBottomB;
#endif
}

void LightRhiTarget::DrawIndexedTriangles(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4& viewProjMatrix,
    const RhiMaterial& material,
    const RhiDirectionalLight& light,
    float cameraPosX,
    float cameraPosY,
    float cameraPosZ,
    std::uint64_t entityId) {
    if (!vertices || !indices || vertexCount == 0 || indexCount < 3 || width_ == 0 || height_ == 0) {
        return;
    }

    if (backend_ == LightRhiBackendKind::D3D11) {
        DrawD3D11IndexedTriangles(
            vertices, vertexCount, indices, indexCount,
            modelMatrix, viewProjMatrix, material, light,
            cameraPosX, cameraPosY, cameraPosZ, entityId);
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        DrawGlIndexedTriangles(
            vertices, vertexCount, indices, indexCount,
            modelMatrix, viewProjMatrix, material, light,
            cameraPosX, cameraPosY, cameraPosZ, entityId);
        return;
    }

    ++drawCalls_;

    float ldx = -light.dirX;
    float ldy = -light.dirY;
    float ldz = -light.dirZ;
    const float llen = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (llen > kEpsilon) {
        ldx /= llen; ldy /= llen; ldz /= llen;
    } else {
        ldx = 0.3f; ldy = 0.85f; ldz = 0.4f;
    }

    const FloatMat4 mvp = viewProjMatrix.Multiply(modelMatrix);
    const std::array<float, 9> nMat = ComputeNormalMatrix3x3(modelMatrix);

    struct ProjectedVert {
        float sx = 0.0f;
        float sy = 0.0f;
        float ndcZ = 0.0f;
        float invW = 1.0f;
        float wx = 0.0f, wy = 0.0f, wz = 0.0f;
        float nx = 0.0f, ny = 1.0f, nz = 0.0f;
        float u = 0.0f, v = 0.0f;
        float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
        bool valid = false;
    };

    std::vector<ProjectedVert> proj(vertexCount);
    const float fWidth = static_cast<float>(width_);
    const float fHeight = static_cast<float>(height_);

    for (std::size_t i = 0; i < vertexCount; ++i) {
        const RhiVertex& v = vertices[i];
        const Float4 clip = mvp.TransformVec4(v.px, v.py, v.pz, 1.0f);
        if (clip.w <= 1e-6f) {
            proj[i].valid = false;
            continue;
        }
        const float invW = 1.0f / clip.w;
        const float ndcX = clip.x * invW;
        const float ndcY = clip.y * invW;
        const float ndcZ = clip.z * invW * 0.5f + 0.5f;

        proj[i].sx = (ndcX * 0.5f + 0.5f) * fWidth;
        proj[i].sy = (0.5f - ndcY * 0.5f) * fHeight;
        proj[i].ndcZ = ndcZ;
        proj[i].invW = invW;
        proj[i].valid = true;

        const Float4 wp = modelMatrix.TransformVec4(v.px, v.py, v.pz, 1.0f);
        proj[i].wx = wp.x; proj[i].wy = wp.y; proj[i].wz = wp.z;

        float nx = nMat[0] * v.nx + nMat[1] * v.ny + nMat[2] * v.nz;
        float ny = nMat[3] * v.nx + nMat[4] * v.ny + nMat[5] * v.nz;
        float nz = nMat[6] * v.nx + nMat[7] * v.ny + nMat[8] * v.nz;
        const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nlen > kEpsilon) { nx /= nlen; ny /= nlen; nz /= nlen; }
        else { nx = 0.0f; ny = 1.0f; nz = 0.0f; }
        proj[i].nx = nx; proj[i].ny = ny; proj[i].nz = nz;

        proj[i].u = v.u;
        proj[i].v = v.v;
        proj[i].r = Clamp01(v.r * material.baseColor[0]);
        proj[i].g = Clamp01(v.g * material.baseColor[1]);
        proj[i].b = Clamp01(v.b * material.baseColor[2]);
        proj[i].a = Clamp01(v.a * material.baseColor[3]);
    }

    const bool hasBaseTex = HasTexture(material.baseColorTex);
    const bool hasNormalTex = HasTexture(material.normalTex);
    const bool hasMetRoughTex = HasTexture(material.metallicRoughnessTex);
    const bool hasEmissiveTex = HasTexture(material.emissiveTex);
    const bool useShadows = light.castShadows && shadowMapValid_;
    const bool doTonemap = env_.enableTonemapping;

    float entityDebugR = 0.2f, entityDebugG = 0.2f, entityDebugB = 0.2f;
    if (shadingMode_ == RhiShadingMode::EntityIdDebug) {
        EntityIdToDebugColor(entityId, entityDebugR, entityDebugG, entityDebugB);
    }

    auto evalPbrDirectSw = [](
        float nx, float ny, float nz,
        float vx, float vy, float vz,
        float lx, float ly, float lz,
        float radR, float radG, float radB,
        float albR, float albG, float albB,
        float metallic, float roughness,
        float& outR, float& outG, float& outB) noexcept {
        const float ndotl = std::max(0.0f, nx * lx + ny * ly + nz * lz);
        if (ndotl <= 0.0001f) { outR = outG = outB = 0.0f; return; }
        float hx = vx + lx, hy = vy + ly, hz = vz + lz;
        const float hlen = std::sqrt(hx * hx + hy * hy + hz * hz);
        if (hlen > kEpsilon) { hx /= hlen; hy /= hlen; hz /= hlen; }

        const float ndoth = std::max(0.0f, nx * hx + ny * hy + nz * hz);
        const float ndotv = std::max(0.001f, nx * vx + ny * vy + nz * vz);
        const float hdotv = std::max(0.0f, hx * vx + hy * vy + hz * vz);

        const float a = roughness * roughness;
        const float a2 = a * a;
        const float dDen = ndoth * ndoth * (a2 - 1.0f) + 1.0f;
        const float ndf = a2 / std::max(kPi * dDen * dDen, 0.0001f);

        const float r1 = roughness + 1.0f;
        const float k = (r1 * r1) * 0.125f;
        const float gv = ndotv / std::max(ndotv * (1.0f - k) + k, 0.0001f);
        const float gl = ndotl / std::max(ndotl * (1.0f - k) + k, 0.0001f);
        const float geom = gv * gl;

        const float fresPow = std::pow(Clamp01(1.0f - hdotv), 5.0f);
        const float f0r = 0.04f + (albR - 0.04f) * metallic;
        const float f0g = 0.04f + (albG - 0.04f) * metallic;
        const float f0b = 0.04f + (albB - 0.04f) * metallic;
        const float fr = f0r + (1.0f - f0r) * fresPow;
        const float fg = f0g + (1.0f - f0g) * fresPow;
        const float fb = f0b + (1.0f - f0b) * fresPow;

        const float specScale = (ndf * geom) / std::max(4.0f * ndotv * ndotl, 0.001f);
        const float diffFactor = (1.0f - metallic) / kPi;
        const float scale = ndotl * 2.2f;

        outR = ((1.0f - fr) * diffFactor * albR + fr * specScale) * radR * scale;
        outG = ((1.0f - fg) * diffFactor * albG + fg * specScale) * radG * scale;
        outB = ((1.0f - fb) * diffFactor * albB + fb * specScale) * radB * scale;
    };

    for (std::size_t t = 0; t + 2 < indexCount; t += 3) {
        const std::uint32_t i0 = indices[t];
        const std::uint32_t i1 = indices[t + 1];
        const std::uint32_t i2 = indices[t + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;

        const ProjectedVert& v0 = proj[i0];
        const ProjectedVert& v1 = proj[i1];
        const ProjectedVert& v2 = proj[i2];
        if (!v0.valid || !v1.valid || !v2.valid) continue;

        if (shadingMode_ == RhiShadingMode::Wireframe) {
            ++triangles_;
            const float wr = Clamp01(material.baseColor[0] * 0.75f + 0.25f);
            const float wg = Clamp01(material.baseColor[1] * 0.75f + 0.25f);
            const float wb = Clamp01(material.baseColor[2] * 0.75f + 0.25f);
            DrawLine3D(v0.wx, v0.wy, v0.wz, v1.wx, v1.wy, v1.wz, viewProjMatrix, wr, wg, wb, 1.0f, true, entityId);
            DrawLine3D(v1.wx, v1.wy, v1.wz, v2.wx, v2.wy, v2.wz, viewProjMatrix, wr, wg, wb, 1.0f, true, entityId);
            DrawLine3D(v2.wx, v2.wy, v2.wz, v0.wx, v0.wy, v0.wz, viewProjMatrix, wr, wg, wb, 1.0f, true, entityId);
            continue;
        }

        const float area = (v1.sx - v0.sx) * (v2.sy - v0.sy) - (v1.sy - v0.sy) * (v2.sx - v0.sx);
        if (std::fabs(area) < 0.001f) continue;
        if (!material.doubleSided && area > 0.0f) continue;

        const float minXf = std::min({v0.sx, v1.sx, v2.sx});
        const float maxXf = std::max({v0.sx, v1.sx, v2.sx});
        const float minYf = std::min({v0.sy, v1.sy, v2.sy});
        const float maxYf = std::max({v0.sy, v1.sy, v2.sy});
        if (maxXf < 0.0f || minXf >= fWidth || maxYf < 0.0f || minYf >= fHeight) continue;

        const int minX = std::max(0, static_cast<int>(std::floor(minXf)));
        const int maxX = std::min(static_cast<int>(width_) - 1, static_cast<int>(std::ceil(maxXf)));
        const int minY = std::max(0, static_cast<int>(std::floor(minYf)));
        const int maxY = std::min(static_cast<int>(height_) - 1, static_cast<int>(std::ceil(maxYf)));

        // Precompute triangle tangent/bitangent for normal mapping if needed
        float triTx = 1.0f, triTy = 0.0f, triTz = 0.0f;
        float triBx = 0.0f, triBy = 0.0f, triBz = 1.0f;
        bool hasValidTbn = false;
        if (hasNormalTex) {
            const float e1x = v1.wx - v0.wx, e1y = v1.wy - v0.wy, e1z = v1.wz - v0.wz;
            const float e2x = v2.wx - v0.wx, e2y = v2.wy - v0.wy, e2z = v2.wz - v0.wz;
            const float du1 = v1.u - v0.u, dv1 = v1.v - v0.v;
            const float du2 = v2.u - v0.u, dv2 = v2.v - v0.v;
            const float detUv = du1 * dv2 - du2 * dv1;
            if (std::fabs(detUv) > 1e-6f) {
                const float f = 1.0f / detUv;
                triTx = f * (dv2 * e1x - dv1 * e2x);
                triTy = f * (dv2 * e1y - dv1 * e2y);
                triTz = f * (dv2 * e1z - dv1 * e2z);
                const float tLen = std::sqrt(triTx * triTx + triTy * triTy + triTz * triTz);
                if (tLen > kEpsilon) { triTx /= tLen; triTy /= tLen; triTz /= tLen; }
                triBx = f * (-du2 * e1x + du1 * e2x);
                triBy = f * (-du2 * e1y + du1 * e2y);
                triBz = f * (-du2 * e1z + du1 * e2z);
                const float bLen = std::sqrt(triBx * triBx + triBy * triBy + triBz * triBz);
                if (bLen > kEpsilon) { triBx /= bLen; triBy /= bLen; triBz /= bLen; }
                hasValidTbn = true;
            }
        }

        const float invArea = 1.0f / area;
        ++triangles_;

        for (int py = minY; py <= maxY; ++py) {
            const float cy = static_cast<float>(py) + 0.5f;
            for (int px = minX; px <= maxX; ++px) {
                const float cx = static_cast<float>(px) + 0.5f;
                const float w0 = ((v1.sx - cx) * (v2.sy - cy) - (v1.sy - cy) * (v2.sx - cx)) * invArea;
                const float w1 = ((v2.sx - cx) * (v0.sy - cy) - (v2.sy - cy) * (v0.sx - cx)) * invArea;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < -0.0001f || w1 < -0.0001f || w2 < -0.0001f) continue;

                const float z = w0 * v0.ndcZ + w1 * v1.ndcZ + w2 * v2.ndcZ;
                if (z < 0.0f || z > 1.0f) continue;

                const std::size_t pixIdx = static_cast<std::size_t>(py) * width_ + static_cast<std::size_t>(px);
                if (z > depthBuffer_[pixIdx]) continue;

                // Perspective-correct interpolation weights
                const float pw0 = w0 * v0.invW;
                const float pw1 = w1 * v1.invW;
                const float pw2 = w2 * v2.invW;
                const float invSum = 1.0f / std::max(pw0 + pw1 + pw2, kEpsilon);
                const float p0 = pw0 * invSum;
                const float p1 = pw1 * invSum;
                const float p2 = pw2 * invSum;

                const float u = p0 * v0.u + p1 * v1.u + p2 * v2.u;
                const float v = p0 * v0.v + p1 * v1.v + p2 * v2.v;

                float baseR = p0 * v0.r + p1 * v1.r + p2 * v2.r;
                float baseG = p0 * v0.g + p1 * v1.g + p2 * v2.g;
                float baseB = p0 * v0.b + p1 * v1.b + p2 * v2.b;
                float baseA = p0 * v0.a + p1 * v1.a + p2 * v2.a;

                if (hasBaseTex) {
                    float tr, tg, tb, ta;
                    SampleCpuTexture(material.baseColorTex, u, v, tr, tg, tb, ta);
                    baseR *= tr; baseG *= tg; baseB *= tb; baseA *= ta;
                }
                if (material.alphaBlend && baseA <= 0.01f) continue;

                float nx = p0 * v0.nx + p1 * v1.nx + p2 * v2.nx;
                float ny = p0 * v0.ny + p1 * v1.ny + p2 * v2.ny;
                float nz = p0 * v0.nz + p1 * v1.nz + p2 * v2.nz;
                const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > kEpsilon) { nx /= nlen; ny /= nlen; nz /= nlen; }
                else { nx = 0.0f; ny = 1.0f; nz = 0.0f; }

                if (material.packedSpriteMaps) {
                    if (hasNormalTex) {
                        float nr, ng, nb, na;
                        SampleCpuTexture(material.normalTex, u, v, nr, ng, nb, na);
                        const float nxyX = nr * 2.0f - 1.0f;
                        const float nxyY = ng * 2.0f - 1.0f;
                        const float nxyZ = std::sqrt(Clamp01(1.0f - (nxyX * nxyX + nxyY * nxyY)));
                        const float plen = std::sqrt(nxyX * nxyX + nxyY * nxyY + nxyZ * nxyZ);
                        if (plen > kEpsilon) { nx = nxyX / plen; ny = nxyY / plen; nz = nxyZ / plen; }
                        const float maskW = nb * Clamp01(material.maskTint[3]);
                        if (maskW > 0.005f) {
                            const float luma = std::clamp(0.299f * baseR + 0.587f * baseG + 0.114f * baseB, 0.28f, 1.0f);
                            const float tR = Clamp01(material.maskTint[0] * luma * 1.45f);
                            const float tG = Clamp01(material.maskTint[1] * luma * 1.45f);
                            const float tB = Clamp01(material.maskTint[2] * luma * 1.45f);
                            baseR = baseR * (1.0f - maskW) + tR * maskW;
                            baseG = baseG * (1.0f - maskW) + tG * maskW;
                            baseB = baseB * (1.0f - maskW) + tB * maskW;
                        }
                        const float aoScale = 0.72f + 0.28f * na;
                        baseR *= aoScale; baseG *= aoScale; baseB *= aoScale;
                        const float relief = std::clamp(0.84f + 0.26f * (nx * -0.35f + ny * 0.55f + nz * 0.76f), 0.70f, 1.16f);
                        baseR = Clamp01(baseR * relief);
                        baseG = Clamp01(baseG * relief);
                        baseB = Clamp01(baseB * relief);
                    } else if (material.maskTint[3] > 0.005f) {
                        const float mw = Clamp01(material.maskTint[3]);
                        baseR = baseR * (1.0f - mw) + Clamp01(baseR * material.maskTint[0]) * mw;
                        baseG = baseG * (1.0f - mw) + Clamp01(baseG * material.maskTint[1]) * mw;
                        baseB = baseB * (1.0f - mw) + Clamp01(baseB * material.maskTint[2]) * mw;
                    }
                } else if (hasNormalTex && hasValidTbn) {
                    float nr, ng, nb, na;
                    SampleCpuTexture(material.normalTex, u, v, nr, ng, nb, na);
                    const float tx = nr * 2.0f - 1.0f;
                    const float ty = ng * 2.0f - 1.0f;
                    const float tz = nb * 2.0f - 1.0f;
                    float pnx = triTx * tx + triBx * ty + nx * tz;
                    float pny = triTy * tx + triBy * ty + ny * tz;
                    float pnz = triTz * tx + triBz * ty + nz * tz;
                    const float plen = std::sqrt(pnx * pnx + pny * pny + pnz * pnz);
                    if (plen > kEpsilon) { nx = pnx / plen; ny = pny / plen; nz = pnz / plen; }
                }

                float outR = baseR, outG = baseG, outB = baseB;

                if (shadingMode_ == RhiShadingMode::Normals) {
                    outR = nx * 0.5f + 0.5f;
                    outG = ny * 0.5f + 0.5f;
                    outB = nz * 0.5f + 0.5f;
                } else if (shadingMode_ == RhiShadingMode::EntityIdDebug) {
                    outR = entityDebugR;
                    outG = entityDebugG;
                    outB = entityDebugB;
                } else {
                    float emR = material.emissiveColor[0];
                    float emG = material.emissiveColor[1];
                    float emB = material.emissiveColor[2];
                    if (material.packedSpriteMaps) {
                        if (hasEmissiveTex) {
                            float er, eg, eb, ea;
                            SampleCpuTexture(material.emissiveTex, u, v, er, eg, eb, ea);
                            const float ndh = std::max(0.0f, nx * -0.25f + ny * 0.45f + nz * 0.86f);
                            const float spec = std::pow(ndh, 16.0f) * er * 0.28f;
                            emR += eg * 0.75f + spec;
                            emG += eb * 0.75f + spec;
                            emB += ea * 0.75f + spec;
                        }
                    } else if (hasEmissiveTex) {
                        float er, eg, eb, ea;
                        SampleCpuTexture(material.emissiveTex, u, v, er, eg, eb, ea);
                        const float eMag = std::max({emR, emG, emB});
                        if (eMag > 0.001f) { emR *= er; emG *= eg; emB *= eb; }
                        else { emR = er; emG = eg; emB = eb; }
                    }

                    if (shadingMode_ == RhiShadingMode::Unlit || material.unlit) {
                        outR = Clamp01(baseR + emR);
                        outG = Clamp01(baseG + emG);
                        outB = Clamp01(baseB + emB);
                    } else {
                        const float wx = p0 * v0.wx + p1 * v1.wx + p2 * v2.wx;
                        const float wy = p0 * v0.wy + p1 * v1.wy + p2 * v2.wy;
                        const float wz = p0 * v0.wz + p1 * v1.wz + p2 * v2.wz;

                        float metallic = Clamp01(material.metallic);
                        float roughness = std::clamp(material.roughness, 0.06f, 1.0f);
                        if (hasMetRoughTex) {
                            float mrR, mrG, mrB, mrA;
                            SampleCpuTexture(material.metallicRoughnessTex, u, v, mrR, mrG, mrB, mrA);
                            roughness = std::clamp(roughness * mrG, 0.06f, 1.0f);
                            metallic = Clamp01(metallic * mrB);
                        }

                        const float albR = doTonemap ? SrgbToLinear(baseR) : baseR;
                        const float albG = doTonemap ? SrgbToLinear(baseG) : baseG;
                        const float albB = doTonemap ? SrgbToLinear(baseB) : baseB;
                        const float emLinR = doTonemap ? SrgbToLinear(emR) : emR;
                        const float emLinG = doTonemap ? SrgbToLinear(emG) : emG;
                        const float emLinB = doTonemap ? SrgbToLinear(emB) : emB;

                        float vx = cameraPosX - wx;
                        float vy = cameraPosY - wy;
                        float vz = cameraPosZ - wz;
                        const float camDist = std::sqrt(vx * vx + vy * vy + vz * vz);
                        if (camDist > kEpsilon) { vx /= camDist; vy /= camDist; vz /= camDist; }

                        float shadow = 0.0f;
                        if (useShadows) {
                            const float ndl = std::max(0.0f, nx * ldx + ny * ldy + nz * ldz);
                            const float effBias = std::max(light.shadowBias * (1.0f - ndl), light.shadowBias * 0.4f);
                            shadow = SampleShadowMapSw(wx, wy, wz, effBias);
                        }
                        const float dirAtten = light.intensity * (1.0f - shadow * 0.85f);
                        float accR = 0.0f, accG = 0.0f, accB = 0.0f;
                        if (material.stylizedToon) {
                            const float rawNdl = std::max(0.0f, nx * ldx + ny * ldy + nz * ldz) * (1.0f - shadow * 0.85f);
                            const float steps = std::max(2.0f, material.toonSteps);
                            const float cel = std::floor(rawNdl * steps + 0.35f) / steps;
                            const float ndv = std::max(0.001f, nx * vx + ny * vy + nz * vz);
                            const float rim = std::pow(Clamp01(1.0f - ndv), 3.0f) * material.rimStrength * Clamp01(rawNdl + 0.25f);
                            const float shade = 0.25f + 0.85f * cel;
                            accR = (albR * shade + rim) * light.colorR * light.intensity;
                            accG = (albG * shade + rim) * light.colorG * light.intensity;
                            accB = (albB * shade + rim) * light.colorB * light.intensity;
                        } else {
                            evalPbrDirectSw(
                                nx, ny, nz, vx, vy, vz, ldx, ldy, ldz,
                                light.colorR * dirAtten, light.colorG * dirAtten, light.colorB * dirAtten,
                                albR, albG, albB, metallic, roughness, accR, accG, accB);
                        }

                        for (const auto& pl : pointLights_) {
                            const float dx = pl.posX - wx;
                            const float dy = pl.posY - wy;
                            const float dz = pl.posZ - wz;
                            const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                            const float range = std::max(pl.range, 0.01f);
                            if (dist < range) {
                                const float ratio = Clamp01(dist / range);
                                const float r4 = ratio * ratio * ratio * ratio;
                                const float win = Clamp01(1.0f - r4);
                                const float atten = (win * win) / (dist * dist + 0.5f);
                                const float invD = 1.0f / std::max(dist, 0.0001f);
                                float pr = 0.0f, pg = 0.0f, pb = 0.0f;
                                evalPbrDirectSw(
                                    nx, ny, nz, vx, vy, vz, dx * invD, dy * invD, dz * invD,
                                    pl.colorR * pl.intensity * atten,
                                    pl.colorG * pl.intensity * atten,
                                    pl.colorB * pl.intensity * atten,
                                    albR, albG, albB, metallic, roughness, pr, pg, pb);
                                accR += pr; accG += pg; accB += pb;
                            }
                        }

                        for (const auto& sl : spotLights_) {
                            const float dx = sl.posX - wx;
                            const float dy = sl.posY - wy;
                            const float dz = sl.posZ - wz;
                            const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                            const float range = std::max(sl.range, 0.01f);
                            if (dist < range) {
                                const float invD = 1.0f / std::max(dist, 0.0001f);
                                const float lx = dx * invD, ly = dy * invD, lz = dz * invD;
                                float sdx = sl.dirX, sdy = sl.dirY, sdz = sl.dirZ;
                                const float sdLen = std::sqrt(sdx * sdx + sdy * sdy + sdz * sdz);
                                if (sdLen > kEpsilon) { sdx /= sdLen; sdy /= sdLen; sdz /= sdLen; }
                                const float cosTheta = (-lx * sdx - ly * sdy - lz * sdz);
                                const float innerCos = std::cos(std::clamp(sl.innerConeDeg, 0.5f, 89.0f) * kDegToRad);
                                const float outerCos = std::cos(std::clamp(std::max(sl.outerConeDeg, sl.innerConeDeg + 0.5f), 1.0f, 89.5f) * kDegToRad);
                                const float spot = Smoothstep(outerCos, std::max(innerCos, outerCos + 0.001f), cosTheta);
                                if (spot > 0.001f) {
                                    const float ratio = Clamp01(dist / range);
                                    const float r4 = ratio * ratio * ratio * ratio;
                                    const float win = Clamp01(1.0f - r4);
                                    const float atten = ((win * win) / (dist * dist + 0.5f)) * spot;
                                    float sr = 0.0f, sg = 0.0f, sb = 0.0f;
                                    evalPbrDirectSw(
                                        nx, ny, nz, vx, vy, vz, lx, ly, lz,
                                        sl.colorR * sl.intensity * atten,
                                        sl.colorG * sl.intensity * atten,
                                        sl.colorB * sl.intensity * atten,
                                        albR, albG, albB, metallic, roughness, sr, sg, sb);
                                    accR += sr; accG += sg; accB += sb;
                                }
                            }
                        }

                        const float hemi = Clamp01(ny * 0.5f + 0.5f);
                        const float envR = env_.groundColor[0] + ((env_.skyHorizon[0] + (env_.skyTop[0] - env_.skyHorizon[0]) * hemi) - env_.groundColor[0]) * hemi;
                        const float envG = env_.groundColor[1] + ((env_.skyHorizon[1] + (env_.skyTop[1] - env_.skyHorizon[1]) * hemi) - env_.groundColor[1]) * hemi;
                        const float envB = env_.groundColor[2] + ((env_.skyHorizon[2] + (env_.skyTop[2] - env_.skyHorizon[2]) * hemi) - env_.groundColor[2]) * hemi;
                        const float iblMul = std::max(0.0f, env_.iblIntensity);
                        const float ambScale = (0.65f + 0.45f * hemi) * iblMul;
                        const float diffK = 1.0f - metallic * 0.88f;
                        const float ambR = (light.ambientR * 0.55f + envR * 0.45f) * ambScale * albR * diffK;
                        const float ambG = (light.ambientG * 0.55f + envG * 0.45f) * ambScale * albG * diffK;
                        const float ambB = (light.ambientB * 0.55f + envB * 0.45f) * ambScale * albB * diffK;

                        // Split-sum analytical IBL specular reflection
                        const float ndv = std::max(0.001f, nx * vx + ny * vy + nz * vz);
                        const float ry = 2.0f * ndv * ny - vy;
                        const float reflHemi = Clamp01(ry * 0.5f + 0.5f);
                        const float skyReflR = env_.groundColor[0] + (env_.skyTop[0] - env_.groundColor[0]) * Smoothstep(0.0f, 1.0f, reflHemi);
                        const float skyReflG = env_.groundColor[1] + (env_.skyTop[1] - env_.groundColor[1]) * Smoothstep(0.0f, 1.0f, reflHemi);
                        const float skyReflB = env_.groundColor[2] + (env_.skyTop[2] - env_.groundColor[2]) * Smoothstep(0.0f, 1.0f, reflHemi);
                        const float f0r = 0.04f + (albR - 0.04f) * metallic;
                        const float f0g = 0.04f + (albG - 0.04f) * metallic;
                        const float f0b = 0.04f + (albB - 0.04f) * metallic;
                        const float fresIbl = std::pow(Clamp01(1.0f - ndv), 5.0f) * (1.0f - roughness);
                        const float specAtten = (1.0f - roughness * 0.72f) * iblMul;
                        const float iblSpecR = (f0r + (std::max(1.0f - roughness, f0r) - f0r) * fresIbl) * skyReflR * specAtten;
                        const float iblSpecG = (f0g + (std::max(1.0f - roughness, f0g) - f0g) * fresIbl) * skyReflG * specAtten;
                        const float iblSpecB = (f0b + (std::max(1.0f - roughness, f0b) - f0b) * fresIbl) * skyReflB * specAtten;

                        float colR = ambR + iblSpecR + accR + emLinR;
                        float colG = ambG + iblSpecG + accG + emLinG;
                        float colB = ambB + iblSpecB + accB + emLinB;

                        if (env_.fogDensity > 0.0001f) {
                            const float fogExp = camDist * env_.fogDensity;
                            const float fogF = Clamp01(std::exp(-(fogExp * fogExp)));
                            const float fR = doTonemap ? SrgbToLinear(env_.fogColor[0]) : env_.fogColor[0];
                            const float fG = doTonemap ? SrgbToLinear(env_.fogColor[1]) : env_.fogColor[1];
                            const float fB = doTonemap ? SrgbToLinear(env_.fogColor[2]) : env_.fogColor[2];
                            colR = fR + (colR - fR) * fogF;
                            colG = fG + (colG - fG) * fogF;
                            colB = fB + (colB - fB) * fogF;
                        }

                        if (doTonemap) {
                            const float expScale = std::max(env_.exposure, 0.01f);
                            outR = LinearToSrgb(AcesFilmic(colR * expScale));
                            outG = LinearToSrgb(AcesFilmic(colG * expScale));
                            outB = LinearToSrgb(AcesFilmic(colB * expScale));
                        } else {
                            outR = Clamp01(colR);
                            outG = Clamp01(colG);
                            outB = Clamp01(colB);
                        }
                    }
                }

                const RhiBlendMode effBlend = (material.blendMode != RhiBlendMode::Opaque)
                    ? material.blendMode
                    : (material.alphaBlend ? RhiBlendMode::Alpha : RhiBlendMode::Opaque);
                if (effBlend == RhiBlendMode::Additive) {
                    std::uint8_t* dst = colorRgba_.data() + pixIdx * 4u;
                    dst[0] = FloatToByte(Clamp01(static_cast<float>(dst[0]) / 255.0f + outR * baseA));
                    dst[1] = FloatToByte(Clamp01(static_cast<float>(dst[1]) / 255.0f + outG * baseA));
                    dst[2] = FloatToByte(Clamp01(static_cast<float>(dst[2]) / 255.0f + outB * baseA));
                    dst[3] = 255u;
                } else if (effBlend == RhiBlendMode::Multiply) {
                    std::uint8_t* dst = colorRgba_.data() + pixIdx * 4u;
                    const float invA = 1.0f - baseA;
                    const float dr = static_cast<float>(dst[0]) / 255.0f;
                    const float dg = static_cast<float>(dst[1]) / 255.0f;
                    const float db = static_cast<float>(dst[2]) / 255.0f;
                    dst[0] = FloatToByte(Clamp01(dr * (outR * baseA + invA)));
                    dst[1] = FloatToByte(Clamp01(dg * (outG * baseA + invA)));
                    dst[2] = FloatToByte(Clamp01(db * (outB * baseA + invA)));
                    dst[3] = 255u;
                } else if (effBlend == RhiBlendMode::Alpha && baseA < 0.995f) {
                    std::uint8_t* dst = colorRgba_.data() + pixIdx * 4u;
                    const float invA = 1.0f - baseA;
                    dst[0] = FloatToByte(outR * baseA + (static_cast<float>(dst[0]) / 255.0f) * invA);
                    dst[1] = FloatToByte(outG * baseA + (static_cast<float>(dst[1]) / 255.0f) * invA);
                    dst[2] = FloatToByte(outB * baseA + (static_cast<float>(dst[2]) / 255.0f) * invA);
                    dst[3] = 255u;
                } else {
                    depthBuffer_[pixIdx] = z;
                    std::uint8_t* dst = colorRgba_.data() + pixIdx * 4u;
                    dst[0] = FloatToByte(outR);
                    dst[1] = FloatToByte(outG);
                    dst[2] = FloatToByte(outB);
                    dst[3] = 255u;
                }
                if (entityId != 0) {
                    entityIds_[pixIdx] = entityId;
                }
            }
        }
    }
}

void LightRhiTarget::DrawGlIndexedTriangles(
    const RhiVertex* vertices,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4& viewProjMatrix,
    const RhiMaterial& material,
    const RhiDirectionalLight& light,
    float cameraPosX,
    float cameraPosY,
    float cameraPosZ,
    std::uint64_t entityId) {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr) return;
    const Gl33Procs& p = gl_->procs;
    ++drawCalls_;
    triangles_ += static_cast<std::uint32_t>(indexCount / 3u);

    float ldx = -light.dirX;
    float ldy = -light.dirY;
    float ldz = -light.dirZ;
    const float llen = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (llen > kEpsilon) {
        ldx /= llen; ldy /= llen; ldz /= llen;
    } else {
        ldx = 0.3f; ldy = 0.85f; ldz = 0.4f;
    }

    auto resolveGlTex = [&](RhiTextureHandle h, bool& outHas) -> GLuint {
        if (h != kInvalidRhiTexture) {
            const auto it = textures_.find(h);
            if (it != textures_.end() && it->second.glTextureId != 0u) {
                outHas = true;
                return it->second.glTextureId;
            }
        }
        outHas = false;
        return gl_->whiteTex;
    };

    bool hasBaseTex = false, hasNormalTex = false, hasMetRoughTex = false, hasEmissiveTex = false;
    const GLuint glBaseTex = resolveGlTex(material.baseColorTex, hasBaseTex);
    const GLuint glNormalTex = resolveGlTex(material.normalTex, hasNormalTex);
    const GLuint glMetRoughTex = resolveGlTex(material.metallicRoughnessTex, hasMetRoughTex);
    const GLuint glEmissiveTex = resolveGlTex(material.emissiveTex, hasEmissiveTex);

    const std::array<float, 9> normalMat = ComputeNormalMatrix3x3(modelMatrix);
    const GLuint idLo = static_cast<GLuint>(entityId & 0xFFFFFFFFull);
    const GLuint idHi = static_cast<GLuint>((entityId >> 32u) & 0xFFFFFFFFull);

    const CustomGlProgramEntry* customProg = nullptr;
    if (!material.customShaderKey.empty() && shadingMode_ == RhiShadingMode::Lit) {
        const auto cIt = gl_->customShaders.find(material.customShaderKey);
        if (cIt != gl_->customShaders.end() && cIt->second.program != 0u) {
            customProg = &cIt->second;
        }
    }

    if (customProg) {
        p.useProgram(customProg->program);
        if (customProg->modelLoc >= 0) p.uniformMatrix4fv(customProg->modelLoc, 1, GL_TRUE, modelMatrix.m.data());
        if (customProg->viewProjLoc >= 0) p.uniformMatrix4fv(customProg->viewProjLoc, 1, GL_TRUE, viewProjMatrix.m.data());
        if (customProg->normalMatLoc >= 0) p.uniformMatrix3fv(customProg->normalMatLoc, 1, GL_TRUE, normalMat.data());
        if (customProg->lightViewProjLoc >= 0) p.uniformMatrix4fv(customProg->lightViewProjLoc, 1, GL_TRUE, lightViewProj_.m.data());
        if (customProg->cameraPosLoc >= 0) p.uniform3f(customProg->cameraPosLoc, cameraPosX, cameraPosY, cameraPosZ);
        if (customProg->baseColorLoc >= 0) {
            p.uniform4f(customProg->baseColorLoc, material.baseColor[0], material.baseColor[1], material.baseColor[2], material.baseColor[3]);
        }
        if (customProg->lightDirLoc >= 0) p.uniform3f(customProg->lightDirLoc, ldx, ldy, ldz);
        if (customProg->sunDirLoc >= 0) p.uniform3f(customProg->sunDirLoc, light.dirX, light.dirY, light.dirZ);
        if (customProg->timeLoc >= 0) p.uniform1f(customProg->timeLoc, elapsedTime_);
        if (customProg->entityIdLoc >= 0) p.uniform2ui(customProg->entityIdLoc, idLo, idHi);
        if (customProg->baseColorTexLoc >= 0) {
            p.activeTexture(kGlTexture0);
            glBindTexture(GL_TEXTURE_2D, glBaseTex);
            p.uniform1i(customProg->baseColorTexLoc, 0);
        }
    } else {
        p.useProgram(gl_->meshProgram);
        p.uniformMatrix4fv(gl_->meshModelLoc, 1, GL_TRUE, modelMatrix.m.data());
        p.uniformMatrix4fv(gl_->meshViewProjLoc, 1, GL_TRUE, viewProjMatrix.m.data());
        p.uniformMatrix3fv(gl_->meshNormalMatLoc, 1, GL_TRUE, normalMat.data());
        p.uniformMatrix4fv(gl_->meshLightViewProjLoc, 1, GL_TRUE, lightViewProj_.m.data());

        p.uniform4f(gl_->meshBaseColorLoc,
            material.baseColor[0], material.baseColor[1], material.baseColor[2], material.baseColor[3]);
        p.uniform3f(gl_->meshEmissiveColorLoc,
            material.emissiveColor[0], material.emissiveColor[1], material.emissiveColor[2]);
        p.uniform4f(gl_->meshMatParamsLoc,
            material.metallic,
            material.roughness,
            material.unlit ? 1.0f : 0.0f,
            material.alphaBlend ? 1.0f : 0.0f);
        p.uniform4f(gl_->meshHasTexturesLoc,
            hasBaseTex ? 1.0f : 0.0f,
            hasNormalTex ? 1.0f : 0.0f,
            hasMetRoughTex ? 1.0f : 0.0f,
            hasEmissiveTex ? 1.0f : 0.0f);

        p.uniform3f(gl_->meshLightDirLoc, ldx, ldy, ldz);
        p.uniform4f(gl_->meshLightColorIntLoc, light.colorR, light.colorG, light.colorB, light.intensity);
        p.uniform3f(gl_->meshAmbientLoc, light.ambientR, light.ambientG, light.ambientB);
        p.uniform3f(gl_->meshCameraPosLoc, cameraPosX, cameraPosY, cameraPosZ);
        p.uniform2ui(gl_->meshEntityIdLoc, idLo, idHi);

        p.activeTexture(kGlTexture0 + 0u);
        glBindTexture(GL_TEXTURE_2D, glBaseTex);
        p.uniform1i(gl_->meshBaseColorTexLoc, 0);

        p.activeTexture(kGlTexture0 + 1u);
        glBindTexture(GL_TEXTURE_2D, glNormalTex);
        p.uniform1i(gl_->meshNormalTexLoc, 1);

        p.activeTexture(kGlTexture0 + 2u);
        glBindTexture(GL_TEXTURE_2D, glMetRoughTex);
        p.uniform1i(gl_->meshMetRoughTexLoc, 2);

        p.activeTexture(kGlTexture0 + 3u);
        glBindTexture(GL_TEXTURE_2D, glEmissiveTex);
        p.uniform1i(gl_->meshEmissiveTexLoc, 3);

        p.activeTexture(kGlTexture0 + 4u);
        glBindTexture(GL_TEXTURE_2D, gl_->shadowDepthTex);
        p.uniform1i(gl_->meshShadowMapLoc, 4);
        p.uniform4f(
            gl_->meshShadowParamsLoc,
            (light.castShadows && shadowMapValid_) ? 1.0f : 0.0f,
            light.shadowBias,
            1.0f / static_cast<float>(kGlShadowMapRes),
            material.packedSpriteMaps ? 1.0f : 0.0f);
        if (gl_->meshSpriteMaskTintLoc >= 0) {
            p.uniform4f(
                gl_->meshSpriteMaskTintLoc,
                material.maskTint[0],
                material.maskTint[1],
                material.maskTint[2],
                material.maskTint[3]);
        }

        // Upload point lights (up to 8)
        const int ptCount = static_cast<int>(std::min(pointLights_.size(), kMaxRhiPointLights));
        p.uniform1i(gl_->meshPointCountLoc, ptCount);
        if (ptCount > 0) {
            float posRange[kMaxRhiPointLights * 4u]{};
            float colInt[kMaxRhiPointLights * 4u]{};
            for (int i = 0; i < ptCount; ++i) {
                posRange[i * 4 + 0] = pointLights_[static_cast<std::size_t>(i)].posX;
                posRange[i * 4 + 1] = pointLights_[static_cast<std::size_t>(i)].posY;
                posRange[i * 4 + 2] = pointLights_[static_cast<std::size_t>(i)].posZ;
                posRange[i * 4 + 3] = pointLights_[static_cast<std::size_t>(i)].range;
                colInt[i * 4 + 0] = pointLights_[static_cast<std::size_t>(i)].colorR;
                colInt[i * 4 + 1] = pointLights_[static_cast<std::size_t>(i)].colorG;
                colInt[i * 4 + 2] = pointLights_[static_cast<std::size_t>(i)].colorB;
                colInt[i * 4 + 3] = pointLights_[static_cast<std::size_t>(i)].intensity;
            }
            p.uniform4fv(gl_->meshPointPosRangeLoc, ptCount, posRange);
            p.uniform4fv(gl_->meshPointColorIntLoc, ptCount, colInt);
        }

        // Upload spot lights (up to 4)
        const int spCount = static_cast<int>(std::min(spotLights_.size(), kMaxRhiSpotLights));
        p.uniform1i(gl_->meshSpotCountLoc, spCount);
        if (spCount > 0) {
            float posRange[kMaxRhiSpotLights * 4u]{};
            float dirInner[kMaxRhiSpotLights * 4u]{};
            float colInt[kMaxRhiSpotLights * 4u]{};
            float outerCos[kMaxRhiSpotLights]{};
            for (int i = 0; i < spCount; ++i) {
                const auto& sl = spotLights_[static_cast<std::size_t>(i)];
                posRange[i * 4 + 0] = sl.posX;
                posRange[i * 4 + 1] = sl.posY;
                posRange[i * 4 + 2] = sl.posZ;
                posRange[i * 4 + 3] = sl.range;
                dirInner[i * 4 + 0] = sl.dirX;
                dirInner[i * 4 + 1] = sl.dirY;
                dirInner[i * 4 + 2] = sl.dirZ;
                dirInner[i * 4 + 3] = std::cos(std::clamp(sl.innerConeDeg, 0.5f, 89.0f) * kDegToRad);
                colInt[i * 4 + 0] = sl.colorR;
                colInt[i * 4 + 1] = sl.colorG;
                colInt[i * 4 + 2] = sl.colorB;
                colInt[i * 4 + 3] = sl.intensity;
                outerCos[i] = std::cos(std::clamp(std::max(sl.outerConeDeg, sl.innerConeDeg + 0.5f), 1.0f, 89.5f) * kDegToRad);
            }
            p.uniform4fv(gl_->meshSpotPosRangeLoc, spCount, posRange);
            p.uniform4fv(gl_->meshSpotDirInnerLoc, spCount, dirInner);
            p.uniform4fv(gl_->meshSpotColorIntLoc, spCount, colInt);
            p.uniform1fv(gl_->meshSpotOuterCosLoc, spCount, outerCos);
        }

        p.uniform3f(gl_->meshSkyTopLoc, env_.skyTop[0], env_.skyTop[1], env_.skyTop[2]);
        p.uniform3f(gl_->meshSkyHorizonLoc, env_.skyHorizon[0], env_.skyHorizon[1], env_.skyHorizon[2]);
        p.uniform3f(gl_->meshGroundColorLoc, env_.groundColor[0], env_.groundColor[1], env_.groundColor[2]);
        p.uniform4f(gl_->meshFogColorDensityLoc, env_.fogColor[0], env_.fogColor[1], env_.fogColor[2], env_.fogDensity);
        p.uniform4f(
            gl_->meshEnvParamsLoc,
            env_.exposure,
            env_.enableTonemapping ? 1.0f : 0.0f,
            static_cast<float>(static_cast<int>(shadingMode_)),
            elapsedTime_);
    }

    if (entityId != 0u) {
        const GLenum bufs[2] = {kGlColorAttachment0, kGlColorAttachment1};
        p.drawBuffers(2, bufs);
    } else {
        const GLenum bufs[1] = {kGlColorAttachment0};
        p.drawBuffers(1, bufs);
    }

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    if (material.doubleSided || shadingMode_ == RhiShadingMode::Wireframe) {
        glDisable(GL_CULL_FACE);
    } else {
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
    }
    const RhiBlendMode effGlBlend = (material.blendMode != RhiBlendMode::Opaque)
        ? material.blendMode
        : (material.alphaBlend ? RhiBlendMode::Alpha : RhiBlendMode::Opaque);
    if (effGlBlend == RhiBlendMode::Additive) {
        glEnable(GL_BLEND);
        p.blendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE);
        glDepthMask(GL_FALSE);
    } else if (effGlBlend == RhiBlendMode::Multiply) {
        glEnable(GL_BLEND);
        p.blendFuncSeparate(GL_DST_COLOR, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
    } else if (effGlBlend == RhiBlendMode::Alpha) {
        glEnable(GL_BLEND);
        p.blendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
    } else {
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }

    if (shadingMode_ == RhiShadingMode::Wireframe) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    } else {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    const std::uintptr_t vPtr = reinterpret_cast<std::uintptr_t>(vertices);
    const std::uintptr_t iPtr = reinterpret_cast<std::uintptr_t>(indices);
    const float checksum = vertices[0].px + vertices[vertexCount - 1].pz * 13.0f + static_cast<float>(indices[0]);
    GLuint targetVao = 0;
    if (!material.dynamicGeometry) {
        for (const auto& cm : gl_->meshCache) {
            if (cm.verticesPtr == vPtr && cm.vertexCount == vertexCount &&
                cm.indicesPtr == iPtr && cm.indexCount == indexCount &&
                cm.checksum == checksum) {
                targetVao = cm.vao;
                break;
            }
        }
    }

    if (targetVao != 0u) {
        p.bindVertexArray(targetVao);
    } else if (!material.dynamicGeometry && gl_->meshCache.size() < 256u) {
        CachedGlMesh cm{};
        cm.verticesPtr = vPtr;
        cm.vertexCount = vertexCount;
        cm.indicesPtr = iPtr;
        cm.indexCount = indexCount;
        cm.checksum = checksum;
        p.genVertexArrays(1, &cm.vao);
        p.genBuffers(1, &cm.vbo);
        p.genBuffers(1, &cm.ebo);
        p.bindVertexArray(cm.vao);
        p.bindBuffer(kGlArrayBuffer, cm.vbo);
        p.bufferData(kGlArrayBuffer, static_cast<GlSizeiptr>(vertexCount * sizeof(RhiVertex)), vertices, kGlStaticDraw);
        p.bindBuffer(kGlElementArrayBuffer, cm.ebo);
        p.bufferData(kGlElementArrayBuffer, static_cast<GlSizeiptr>(indexCount * sizeof(std::uint32_t)), indices, kGlStaticDraw);
        const GLsizei meshStride = static_cast<GLsizei>(sizeof(RhiVertex));
        p.enableVertexAttribArray(0);
        p.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, px)));
        p.enableVertexAttribArray(1);
        p.vertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, nx)));
        p.enableVertexAttribArray(2);
        p.vertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, u)));
        p.enableVertexAttribArray(3);
        p.vertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, meshStride, reinterpret_cast<const void*>(offsetof(RhiVertex, r)));
        gl_->meshCache.push_back(cm);
    } else {
        p.bindVertexArray(gl_->dynMeshVao);
        p.bindBuffer(kGlArrayBuffer, gl_->dynMeshVbo);
        p.bufferData(kGlArrayBuffer, static_cast<GlSizeiptr>(vertexCount * sizeof(RhiVertex)), vertices, kGlStreamDraw);
        p.bindBuffer(kGlElementArrayBuffer, gl_->dynMeshEbo);
        p.bufferData(kGlElementArrayBuffer, static_cast<GlSizeiptr>(indexCount * sizeof(std::uint32_t)), indices, kGlStreamDraw);
    }

    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(indexCount), GL_UNSIGNED_INT, nullptr);
    if (shadingMode_ == RhiShadingMode::Wireframe) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }
#else
    (void)vertices; (void)vertexCount; (void)indices; (void)indexCount;
    (void)modelMatrix; (void)viewProjMatrix; (void)material; (void)light;
    (void)cameraPosX; (void)cameraPosY; (void)cameraPosZ; (void)entityId;
#endif
}

void LightRhiTarget::DrawLine3D(
    float x0, float y0, float z0,
    float x1, float y1, float z1,
    const FloatMat4& viewProjMatrix,
    float r, float g, float b, float a,
    bool depthTest,
    std::uint64_t entityId) {
    if (width_ == 0 || height_ == 0 || a <= 0.005f) return;

    if (backend_ == LightRhiBackendKind::D3D11) {
        DrawD3D11Line3D(x0, y0, z0, x1, y1, z1, viewProjMatrix, r, g, b, a, depthTest, entityId);
        return;
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
#ifdef _WIN32
        if (!gl_) return;
        if (gl_->hasLineViewProj &&
            std::memcmp(gl_->lineViewProj.m.data(), viewProjMatrix.m.data(), sizeof(viewProjMatrix.m)) != 0) {
            FlushGlLineBatches();
        }
        gl_->lineViewProj = viewProjMatrix;
        gl_->hasLineViewProj = true;

        const std::uint32_t idLo = static_cast<std::uint32_t>(entityId & 0xFFFFFFFFull);
        const std::uint32_t idHi = static_cast<std::uint32_t>((entityId >> 32u) & 0xFFFFFFFFull);
        auto& dst = depthTest ? gl_->depthLines : gl_->overlayLines;
        dst.push_back(GlLineVertex{x0, y0, z0, r, g, b, a, idLo, idHi});
        dst.push_back(GlLineVertex{x1, y1, z1, r, g, b, a, idLo, idHi});
#else
        (void)x0; (void)y0; (void)z0; (void)x1; (void)y1; (void)z1;
        (void)viewProjMatrix; (void)r; (void)g; (void)b; (void)a;
        (void)depthTest; (void)entityId;
#endif
        return;
    }

    const Float4 c0 = viewProjMatrix.TransformVec4(x0, y0, z0, 1.0f);
    const Float4 c1 = viewProjMatrix.TransformVec4(x1, y1, z1, 1.0f);
    if (c0.w <= 1e-6f || c1.w <= 1e-6f) return;

    const float fWidth = static_cast<float>(width_);
    const float fHeight = static_cast<float>(height_);

    const float sx0 = ((c0.x / c0.w) * 0.5f + 0.5f) * fWidth;
    const float sy0 = (0.5f - (c0.y / c0.w) * 0.5f) * fHeight;
    const float sz0 = (c0.z / c0.w) * 0.5f + 0.5f;

    const float sx1 = ((c1.x / c1.w) * 0.5f + 0.5f) * fWidth;
    const float sy1 = (0.5f - (c1.y / c1.w) * 0.5f) * fHeight;
    const float sz1 = (c1.z / c1.w) * 0.5f + 0.5f;

    const float dx = sx1 - sx0;
    const float dy = sy1 - sy0;
    const int steps = std::min(4096, std::max(1, static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy))))));

    const float invA = 1.0f - Clamp01(a);
    const float srcA = Clamp01(a);

    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const int px = static_cast<int>(sx0 + dx * t);
        const int py = static_cast<int>(sy0 + dy * t);
        if (px < 0 || px >= static_cast<int>(width_) || py < 0 || py >= static_cast<int>(height_)) {
            continue;
        }
        const float z = sz0 + (sz1 - sz0) * t;
        if (depthTest && (z < 0.0f || z > 1.0f)) continue;

        const std::size_t idx = static_cast<std::size_t>(py) * width_ + static_cast<std::size_t>(px);
        if (depthTest && z > depthBuffer_[idx] + 0.0005f) continue;
        if (!depthTest) {
            depthBuffer_[idx] = std::min(depthBuffer_[idx], std::max(0.0f, z));
        }

        std::uint8_t* dst = colorRgba_.data() + idx * 4u;
        dst[0] = FloatToByte(r * srcA + (static_cast<float>(dst[0]) / 255.0f) * invA);
        dst[1] = FloatToByte(g * srcA + (static_cast<float>(dst[1]) / 255.0f) * invA);
        dst[2] = FloatToByte(b * srcA + (static_cast<float>(dst[2]) / 255.0f) * invA);
        dst[3] = 255u;
        if (entityId != 0) {
            entityIds_[idx] = entityId;
        }
    }
}

void LightRhiTarget::FlushGlLineBatches() {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr || !gl_->hasLineViewProj) {
        return;
    }
    if (gl_->depthLines.empty() && gl_->overlayLines.empty()) {
        return;
    }
    const Gl33Procs& p = gl_->procs;
    p.useProgram(gl_->lineProgram);
    p.uniformMatrix4fv(gl_->lineViewProjLoc, 1, GL_TRUE, gl_->lineViewProj.m.data());
    p.bindVertexArray(gl_->lineVao);
    p.bindBuffer(kGlArrayBuffer, gl_->lineVbo);

    glEnable(GL_BLEND);
    p.blendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);

    auto emitBatch = [&](const std::vector<GlLineVertex>& verts, bool withDepth) {
        if (verts.empty()) return;
        if (withDepth) {
            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_LEQUAL);
        } else {
            glDisable(GL_DEPTH_TEST);
        }
        const std::size_t bytes = verts.size() * sizeof(GlLineVertex);
        if (bytes > gl_->lineVboCapacityBytes) {
            p.bufferData(kGlArrayBuffer, static_cast<GlSizeiptr>(bytes), verts.data(), kGlStreamDraw);
            gl_->lineVboCapacityBytes = bytes;
        } else {
            p.bufferSubData(kGlArrayBuffer, 0, static_cast<GlSizeiptr>(bytes), verts.data());
        }

        std::size_t idx = 0;
        while (idx + 1 < verts.size()) {
            const bool wantPick = (verts[idx].idLo != 0u || verts[idx].idHi != 0u);
            std::size_t end = idx + 2u;
            while (end + 1 < verts.size()) {
                const bool segPick = (verts[end].idLo != 0u || verts[end].idHi != 0u);
                if (segPick != wantPick) break;
                end += 2u;
            }
            if (wantPick) {
                const GLenum bufs[2] = {kGlColorAttachment0, kGlColorAttachment1};
                p.drawBuffers(2, bufs);
            } else {
                const GLenum bufs[1] = {kGlColorAttachment0};
                p.drawBuffers(1, bufs);
            }
            glDrawArrays(GL_LINES, static_cast<GLint>(idx), static_cast<GLsizei>(end - idx));
            ++drawCalls_;
            idx = end;
        }
    };

    emitBatch(gl_->depthLines, true);
    emitBatch(gl_->overlayLines, false);

    gl_->depthLines.clear();
    gl_->overlayLines.clear();
#endif
}

void LightRhiTarget::DrawSkinnedIndexedTriangles(
    const RhiVertex* vertices,
    const RhiSkinInfluence* skinInfluences,
    std::size_t vertexCount,
    const std::uint32_t* indices,
    std::size_t indexCount,
    const FloatMat4& modelMatrix,
    const FloatMat4& viewProjMatrix,
    const RhiMaterial& material,
    const RhiDirectionalLight& light,
    float cameraPosX,
    float cameraPosY,
    float cameraPosZ,
    std::uint64_t entityId,
    const FloatMat4* jointMatrices,
    std::size_t jointCount) {
    if (!vertices || !indices || vertexCount == 0u || indexCount < 3u) return;
    if (!skinInfluences || !jointMatrices || jointCount == 0u) {
        DrawIndexedTriangles(
            vertices, vertexCount, indices, indexCount,
            modelMatrix, viewProjMatrix, material, light,
            cameraPosX, cameraPosY, cameraPosZ, entityId);
        return;
    }
    if (backend_ == LightRhiBackendKind::D3D11) {
        DrawD3D11SkinnedIndexedTriangles(
            vertices, skinInfluences, vertexCount, indices, indexCount,
            modelMatrix, viewProjMatrix, material, light,
            cameraPosX, cameraPosY, cameraPosZ, entityId,
            jointMatrices, jointCount);
        return;
    }
    SkinVerticesCpuScratch(vertices, skinInfluences, vertexCount, jointMatrices, jointCount, cpuSkinnedScratch_);
    DrawIndexedTriangles(
        cpuSkinnedScratch_.data(), cpuSkinnedScratch_.size(), indices, indexCount,
        modelMatrix, viewProjMatrix, material, light,
        cameraPosX, cameraPosY, cameraPosZ, entityId);
}

void LightRhiTarget::EndFrame() {
    if (backend_ == LightRhiBackendKind::D3D11) {
        EndD3D11Frame();
    } else if (backend_ == LightRhiBackendKind::OpenGL33) {
        EndGlFrame();
    }
    shadowMapValid_ = false;
}

void LightRhiTarget::EndGlFrame() {
#ifdef _WIN32
    if (!gl_ || wglGetCurrentContext() == nullptr) return;
    FlushGlLineBatches();
    if (gl_->frameSavedState.valid) {
        gl_->frameSavedState.Restore(gl_->procs);
    }
#endif
}

bool LightRhiTarget::ReadbackColorRgba(std::vector<std::uint8_t>& outRgba) const {
    if (width_ == 0 || height_ == 0) {
        outRgba.clear();
        return false;
    }
    if (backend_ == LightRhiBackendKind::Software) {
        outRgba = colorRgba_;
        return !outRgba.empty();
    }
    if (backend_ == LightRhiBackendKind::D3D11) {
        return ReadbackColorRgbaD3D11(outRgba);
    }
#ifdef _WIN32
    if (!gl_ || glFbo_ == 0u || wglGetCurrentContext() == nullptr) {
        return false;
    }
    ScopedGlStateGuard guard(gl_->procs);
    gl_->procs.bindFramebuffer(kGlReadFramebuffer, glFbo_);
    glReadBuffer(kGlColorAttachment0);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);

    const std::size_t rowBytes = static_cast<std::size_t>(width_) * 4u;
    std::vector<std::uint8_t> bottomUp(rowBytes * static_cast<std::size_t>(height_));
    glReadPixels(
        0, 0,
        static_cast<GLsizei>(width_), static_cast<GLsizei>(height_),
        GL_RGBA, GL_UNSIGNED_BYTE, bottomUp.data());

    outRgba.resize(bottomUp.size());
    for (std::uint32_t y = 0; y < height_; ++y) {
        std::memcpy(
            outRgba.data() + static_cast<std::size_t>(height_ - 1u - y) * rowBytes,
            bottomUp.data() + static_cast<std::size_t>(y) * rowBytes,
            rowBytes);
    }
    return true;
#else
    return false;
#endif
}

std::uint64_t LightRhiTarget::PickEntityAt(std::uint32_t x, std::uint32_t y) const noexcept {
    if (x >= width_ || y >= height_) {
        return 0;
    }
    if (backend_ == LightRhiBackendKind::D3D11) {
        return PickEntityAtD3D11(x, y);
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        return PickEntityAtGl(x, y);
    }
    if (entityIds_.empty()) {
        return 0;
    }
    return entityIds_[static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x)];
}

std::uint64_t LightRhiTarget::PickEntityAtGl(std::uint32_t x, std::uint32_t y) const noexcept {
#ifdef _WIN32
    if (!gl_ || glFbo_ == 0u || wglGetCurrentContext() == nullptr) {
        return 0u;
    }
    ScopedGlStateGuard guard(gl_->procs);
    gl_->procs.bindFramebuffer(kGlReadFramebuffer, glFbo_);
    glReadBuffer(kGlColorAttachment1);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);

    GLuint pair[2] = {0u, 0u};
    const GLint glY = static_cast<GLint>(height_ - 1u - y);
    glReadPixels(
        static_cast<GLint>(x), glY, 1, 1,
        kGlRgInteger, GL_UNSIGNED_INT, pair);
    return (static_cast<std::uint64_t>(pair[1]) << 32u) | static_cast<std::uint64_t>(pair[0]);
#else
    (void)x; (void)y;
    return 0u;
#endif
}

std::vector<std::uint64_t> LightRhiTarget::PickEntitiesInRect(int x0, int y0, int x1, int y1) const {
    std::vector<std::uint64_t> out;
    if (width_ == 0u || height_ == 0u) {
        return out;
    }

    const int loX = std::min(x0, x1);
    const int hiX = std::max(x0, x1);
    const int loY = std::min(y0, y1);
    const int hiY = std::max(y0, y1);
    if (hiX < 0 || hiY < 0 || loX >= static_cast<int>(width_) || loY >= static_cast<int>(height_)) {
        return out;
    }

    const std::uint32_t minX = static_cast<std::uint32_t>(std::max(0, loX));
    const std::uint32_t maxX = static_cast<std::uint32_t>(std::min(static_cast<int>(width_ - 1u), hiX));
    const std::uint32_t minY = static_cast<std::uint32_t>(std::max(0, loY));
    const std::uint32_t maxY = static_cast<std::uint32_t>(std::min(static_cast<int>(height_ - 1u), hiY));

    if (backend_ == LightRhiBackendKind::D3D11) {
        return PickEntitiesInRectD3D11(minX, minY, maxX, maxY);
    }
    if (backend_ == LightRhiBackendKind::OpenGL33) {
        return PickEntitiesInRectGl(minX, minY, maxX, maxY);
    }
    if (entityIds_.empty()) {
        return out;
    }

    std::unordered_set<std::uint64_t> seen;
    for (std::uint32_t y = minY; y <= maxY; ++y) {
        const std::size_t rowOffset = static_cast<std::size_t>(y) * width_;
        for (std::uint32_t x = minX; x <= maxX; ++x) {
            const std::uint64_t id = entityIds_[rowOffset + static_cast<std::size_t>(x)];
            if (id != 0u && seen.insert(id).second) {
                out.push_back(id);
            }
        }
    }
    return out;
}

std::vector<std::uint64_t> LightRhiTarget::PickEntitiesInRectGl(
    std::uint32_t minX,
    std::uint32_t minY,
    std::uint32_t maxX,
    std::uint32_t maxY) const {
    std::vector<std::uint64_t> out;
#ifdef _WIN32
    if (!gl_ || glFbo_ == 0u || wglGetCurrentContext() == nullptr) {
        return out;
    }
    const std::uint32_t rectW = maxX - minX + 1u;
    const std::uint32_t rectH = maxY - minY + 1u;
    if (rectW == 0u || rectH == 0u) {
        return out;
    }

    ScopedGlStateGuard guard(gl_->procs);
    gl_->procs.bindFramebuffer(kGlReadFramebuffer, glFbo_);
    glReadBuffer(kGlColorAttachment1);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);

    std::vector<GLuint> buf(static_cast<std::size_t>(rectW) * static_cast<std::size_t>(rectH) * 2u, 0u);
    const GLint glY = static_cast<GLint>(height_ - 1u - maxY);
    glReadPixels(
        static_cast<GLint>(minX),
        glY,
        static_cast<GLsizei>(rectW),
        static_cast<GLsizei>(rectH),
        kGlRgInteger,
        GL_UNSIGNED_INT,
        buf.data());

    std::unordered_set<std::uint64_t> seen;
    const std::size_t pixelCount = static_cast<std::size_t>(rectW) * static_cast<std::size_t>(rectH);
    for (std::size_t i = 0; i < pixelCount; ++i) {
        const std::uint64_t id =
            (static_cast<std::uint64_t>(buf[i * 2u + 1u]) << 32u) |
            static_cast<std::uint64_t>(buf[i * 2u]);
        if (id != 0u && seen.insert(id).second) {
            out.push_back(id);
        }
    }
#else
    (void)minX; (void)minY; (void)maxX; (void)maxY;
#endif
    return out;
}

} // namespace aero_engine

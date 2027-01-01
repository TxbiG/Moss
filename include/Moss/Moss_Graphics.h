//                        MIT License
//
//                  Copyright (c) 2026 Toby
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

/*!
 * @file Moss_Graphics.h
 * @brief Unified GPU and renderer interface for the Moss Framework.
 *
 * This header combines the GPU abstraction and high-level renderer interfaces.
 * The public API is backend-neutral; backend-specific native access remains
 * available through explicitly guarded extension declarations.
 *
 * Supported backend families:
 * - OpenGL / OpenGL ES
 * - Vulkan
 * - Direct3D 12
 * - Metal
 *
 * ### Macros
 * - MOSS_GRAPHICS_OPENGL 	- OpenGL v3.3
 * - MOSS_GRAPHICS_OPENGLES - OpenGL ES v2.0 or v3.0
 * - MOSS_GRAPHICS_VULKAN 	- Vulkan
 * - MOSS_GRAPHICS_DIRECTX 	- DirectX 12
 * - MOSS_GRAPHICS_METAL 	- Metal
 * 
 * A declaration in this header does not by itself guarantee that a backend
 * implementation is compiled or available. Query the active device/backend
 * capabilities at runtime before using optional functionality.
 * The renderer module provides the abstraction layer for all 2D and 3D graphics
 * operations. It serves as a unified, API-agnostic rendering backend capable of
 * targeting multiple graphics APIs (Vulkan, OpenGL, OpenGL ES, Metal, and DirectX 12).
 * 
 * ### Renderer Types
 * - Forward+       - Vulkan, DirectX 12, Metal (Modern Gen PC and consoles)
 * - Mobile         - Vulkan, OpenGL ES v2.0 & v3.0, Metal (IOS & Android)
 * - Compatibility  - OpenGL v3.3 (Older Gen PC and consoles)
 * 
 * ### Anti Aliasing
 * - Forward+       - MSAA, SSAA, FXAA, SMAA, SSRL, TAA, FSR2
 * - Mobile         - MSAA, SSAA, FXAA, SMAA, SSRL
 * - Compatibility  - MSAA, SSAA
 * 
 * ### Macros
 * - MOSS_RENDERER_FORWARD 	- Forward+ Renderer
 * - MOSS_RENDERER_MOBILE 	- Mobile Renderer
 * - MOSS_RENDERER_COMPATI 	- Compatibility Renderer
 * 
 * ### Custom Renderer Support:
 * While Moss provides a default renderer implementation Moss_Renderer, developers
 * can build their own custom renderer using the tools and abstractions provided:
 * - Cross-platform resource management (textures, buffers, framebuffers)
 * - Multi-frame synchronization and command submission
 * - Post-processing and upscaling tools (FSR1 / FSR2)
 * - Shadow mapping and lighting pipelines
 * - Descriptor heaps / render pipelines (Vulkan, DX12, Metal)
 *
 * This allows creating fully customized rendering pipelines while leveraging
 * Moss's low-level GPU abstractions and helper utilities.
 *
 * ### Forward-Looking Features:
 * - **Multithreaded Render Submission** - Asynchronous job-based rendering pipeline (future optimization).
 * - Reflections and improved GI support.
 * - Recording gameplay or screen capture.
 * - Display video playback within the renderer.
 *
 * The renderer acts as the core visual system of Moss, tightly integrated with
 * physics visualization, UI rendering layers, and scene navigation tools.
 */

#ifndef MOSS_GRAPHICS_H
#define MOSS_GRAPHICS_H

#endif
#ifdef MOSS_GRAPHICS_VULKAN
#include <vulkan/vulkan.h>
#endif // MOSS_GRAPHICS_VULKAN

#include <Moss/Moss_stdinc.h>
#include <Moss/Moss_Platform.h>



struct Moss_GPUDevice;
struct Moss_GPUDeviceDesc;
struct Moss_GPUCommandBuffer;
struct Moss_GPUBuffer;
struct Moss_GPUTexture;
struct Moss_GPUTextureView;
struct Moss_GPUSampler;
struct Moss_GPUShader;
struct Moss_GPUTransferBuffer;
struct Moss_GPUQueryPool;
struct Moss_Texture;
struct Moss_TextureView;
struct Moss_Shader;
struct Moss_PipelineState;
struct Moss_ComputePipelineState;
struct Moss_PipelineDesc;
struct Moss_ResourceSet;
struct Moss_ResourceSetLayout;
struct Moss_Framebuffer;
struct Moss_GPUFence;
struct Moss_ShaderDesc;
struct Moss_RenderGraph;
struct Moss_RGPass;
struct Moss_RGTexture;
struct Moss_RGBuffer;

struct VertexShader;
struct PixelShader;
struct ComputeShader;
struct ComputeQueue;
struct ComputeBuffer;

struct Moss_GPUViewport {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
    float min_depth = 0.0f;
    float max_depth = 1.0f;
};

using Moss_ShaderReloadCallback = void (*)(Moss_Shader* shader, void* user_data);
using Moss_SubViewportRecordFn = void (*)(Moss_GPUCommandBuffer* cmd, void* user_data);
using Moss_BindlessHandle = uint32_t;

using CullMask = uint32_t;
using LightMask = uint32_t;
using VisibleLayer = uint32_t;

#define MOSS_GPU_COMMON_RENDER_STATE_DEFINED 1

enum class EDrawPass {
    SHADOW,
    DEPTH,
    OPAQUE,
    LIGHTING,
    TRANSPARENT,
    POSTPROCESS
};

enum class ETopology {
    POINT,
    LINE,
    TRIANGLE
};

enum class EFillMode {
    SOLID,
    WIREFRAME
};

enum class ECullMode {
    NONE,
    BACKFACE,
    FRONTFACE
};

enum class EFrontFace {
    CLOCKWISE,
    COUNTER_CLOCKWISE
};

enum class ECompareOp {
    NEVER,
    LESS,
    EQUAL,
    LESS_EQUAL,
    GREATER,
    NOT_EQUAL,
    GREATER_EQUAL,
    ALWAYS
};

enum class EBlendFactor {
    ZERO,
    ONE,
    SRC_COLOR,
    ONE_MINUS_SRC_COLOR,
    DST_COLOR,
    ONE_MINUS_DST_COLOR,
    SRC_ALPHA,
    ONE_MINUS_SRC_ALPHA,
    DST_ALPHA,
    ONE_MINUS_DST_ALPHA,
    CONSTANT_COLOR,
    ONE_MINUS_CONSTANT_COLOR,
    SRC_ALPHA_SATURATE
};

enum class EBlendOp {
    OP_ADD,
    OP_SUBTRACT,
    OP_REVERSE_SUBTRACT,
    OP_MIN,
    OP_MAX
};

enum class EBlendMode {
    OPAQUE,
    ALPHA,
    ADDITIVE,
    MULTIPLY,
    CUSTOM
};

enum class EGPUIndexType : uint8_t {
    UINT16,
    UINT32
};

enum class EPixelFormat {
    UNKNOWN,
    R8,
    RG8,
    RGB8,
    RGBA8,
    BGRA8,
    SRGB8,
    SRGBA8,
    DEPTH16,
    DEPTH24,
    DEPTH32F,
    DEPTH24_STENCIL8,
    DEPTH32F_STENCIL8
};


#if defined(MOSS_GRAPHICS_VULKAN) || defined(MOSS_GRAPHICS_DIRECTX)
struct MeshShader;
struct TaskShader;
#endif

//
enum class EStencilOp { 
    KEEP, 
    ZERO, 
    REPLACE, 
    INC_CLAMP, 
    DEC_CLAMP, 
    INVERT, 
    INC_WRAP, 
    DEC_WRAP 
};

enum class ECommandQueue : uint8_t {
    GRAPHICS,
    COMPUTE,
    TRANSFER
};

enum class EGPUPresentMode : uint8_t {
    VSYNC,
    IMMEDIATE,
    MAILBOX
};

enum class EGPUSwapchainResult : uint8_t {
    SUCCESS,
    TIMEOUT,
    NOT_READY,
    SUBOPTIMAL,
    OUT_OF_DATE,
    LOST,
    UNSUPPORTED,
    ERROR
};

enum Moss_GPUShaderFormat : uint32_t {
    MOSS_GPU_SHADERFORMAT_NONE      = 0,
    MOSS_GPU_SHADERFORMAT_GLSL      = 1u << 0,
    MOSS_GPU_SHADERFORMAT_GLSL_ES   = 1u << 1,
    MOSS_GPU_SHADERFORMAT_SPIRV     = 1u << 2,
    MOSS_GPU_SHADERFORMAT_DXBC      = 1u << 3,
    MOSS_GPU_SHADERFORMAT_DXIL      = 1u << 4,
    MOSS_GPU_SHADERFORMAT_MSL       = 1u << 5,
    MOSS_GPU_SHADERFORMAT_METALLIB  = 1u << 6
};

enum Moss_GPUBackendType : uint8_t {
    MOSS_GPU_BACKEND_DEFAULT = 0,
    MOSS_GPU_BACKEND_OPENGL,
    MOSS_GPU_BACKEND_OPENGLES,
    MOSS_GPU_BACKEND_VULKAN,
    MOSS_GPU_BACKEND_DIRECTX12,
    MOSS_GPU_BACKEND_METAL,
    MOSS_GPU_BACKEND_FALLBACK
};

enum Moss_GPUBackendFlags : uint32_t {
    MOSS_GPU_BACKEND_FLAG_NONE = 0,
    MOSS_GPU_BACKEND_FLAG_COMPILED = 1u << 0,
    MOSS_GPU_BACKEND_FLAG_SUPPORTED_ON_PLATFORM = 1u << 1,
    MOSS_GPU_BACKEND_FLAG_REGISTERED_NATIVE = 1u << 2,
    MOSS_GPU_BACKEND_FLAG_FALLBACK_FUNCTION_TABLE = 1u << 3,
    MOSS_GPU_BACKEND_FLAG_WINDOW_PRESENT = 1u << 4,
    MOSS_GPU_BACKEND_FLAG_COMPUTE = 1u << 5,
    MOSS_GPU_BACKEND_FLAG_BINDLESS = 1u << 6,
    MOSS_GPU_BACKEND_FLAG_DEBUG_MARKERS = 1u << 7
};

struct Moss_GPUBackendInfo {
    Moss_GPUBackendType type = MOSS_GPU_BACKEND_DEFAULT;
    const char* name = nullptr;
    uint32_t shader_formats = MOSS_GPU_SHADERFORMAT_NONE;
    uint32_t flags = MOSS_GPU_BACKEND_FLAG_NONE;
};

enum class EShaderStage : uint32_t {
    NONE      = 0,
    VERTEX    = 1u << 0,
    FRAGMENT  = 1u << 1,
    COMPUTE   = 1u << 2,
    GEOMETRY  = 1u << 3,
    TESS_CTRL = 1u << 4,
    TESS_EVAL = 1u << 5,
    MESH      = 1u << 6,
    TASK      = 1u << 7
};

inline EShaderStage operator|(EShaderStage a, EShaderStage b) { return static_cast<EShaderStage>( static_cast<uint32_t>(a) | static_cast<uint32_t>(b)); }
inline EShaderStage operator&(EShaderStage a, EShaderStage b) { return static_cast<EShaderStage>( static_cast<uint32_t>(a) & static_cast<uint32_t>(b)); }

enum class EGPUBufferUsage : uint32_t {
    NONE        = 0,
    VERTEX      = 1u << 0,
    INDEX       = 1u << 1,
    UNIFORM     = 1u << 2,
    STORAGE     = 1u << 3,
    INDIRECT    = 1u << 4,
    TRANSFER_SRC= 1u << 5,
    TRANSFER_DST= 1u << 6
};
inline EGPUBufferUsage operator|(EGPUBufferUsage a, EGPUBufferUsage b) { return static_cast<EGPUBufferUsage>(static_cast<uint32_t>(a) | static_cast<uint32_t>(b)); }

enum class ETextureUsage : uint32_t {
    NONE         = 0,
    SAMPLED      = 1u << 0,
    STORAGE      = 1u << 1,
    COLOR_TARGET = 1u << 2,
    DEPTH_TARGET = 1u << 3,
    TRANSFER_SRC = 1u << 4,
    TRANSFER_DST = 1u << 5
};
inline ETextureUsage operator|(ETextureUsage a, ETextureUsage b) { return static_cast<ETextureUsage>(static_cast<uint32_t>(a) | static_cast<uint32_t>(b)); }

enum class EColorWriteMask : uint8_t {
    NONE  = 0,
    RED   = 1 << 0,
    GREEN = 1 << 1,
    BLUE  = 1 << 2,
    ALPHA = 1 << 3,
    ALL   = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3)
};

//
enum class Moss_ShaderResourceType {
    UNIFORM_BUFFER,
    STORAGE_BUFFER,
    SAMPLED_TEXTURE,
    STORAGE_TEXTURE,
    SAMPLER,
    COMBINED_TEXTURE_SAMPLER,
    INPUT_ATTACHMENT
};
//
enum class ERendererPresentation {
    DISABLED,           // There is no logical size in effect
    STRETCH,            //  The rendered content is stretched to the output resolution
    LETTERBOX,          // The rendered content is fit to the largest dimension and the other dimension is letterboxed with the clear color
    OVERSCAN,           //  The rendered content is fit to the smallest dimension and the other dimension extends beyond the output bounds
    INTEGER_SCALE       // The rendered content is scaled up by integer multiples to fit the output resolution
};
//
enum class EShaderDataType {
    FLOAT,
    FLOAT2,
    FLOAT3,
    FLOAT4,
    INT,
    INT2,
    INT3,
    INT4,
    UINT,
    MAT3,
    MAT4,
    SAMPLER_2D,
    SAMPLER_CUBE
};

//
enum class EVertexFormat {
    FLOAT,
    FLOAT2,
    FLOAT3,
    FLOAT4,
    UBYTE4_NORM,
    SHORT2_NORM,
    HALF2,
    HALF4
};
//
enum class EVertexInputRate { 
    PER_VERTEX, 
    PER_INSTANCE 
};
//
enum class ETextureType { 
    TEXTURE_2D, 
    TEXTURE_2D_ARRAY, 
    TEXTURE_3D, 
    TEXTURE_CUBE, 
    TEXTURE_CUBE_ARRAY 
};
//
enum class ETextureFormat {
    UNKNOWN = -1,
    // Unsigned normalized color formats
    R8, 
    RG8, 
    RGB8, 
    RGBA8,
    
    // Signed normalized formats
    R8_SNORM, 
    RG8_SNORM, 
    RGB8_SNORM, 
    RGBA8_SNORM,
    
    // Floating-point formats
    R16F, 
    RG16F, 
    RGB16F, 
    RGBA16F,
    R32F, 
    RG32F, 
    RGB32F, 
    RGBA32F,
    
    // Integer formats
    R8UI, 
    RG8UI, 
    RGBA8UI, 
    R16UI, 
    RG16UI,
    RGBA16UI, 
    R32UI, 
    RG32UI, 
    RGBA32UI,
    
    // Depth formats
    Depth16, 
    Depth24, 
    Depth32F, 
    Depth24Stencil8, 
    Depth32FStencil8,
    
    // Compressed (optional support)
    DXT1, 
    DXT3, 
    DXT5, 
    BC4, 
    BC5, 
    BC6H, 
    BC7,
    
    // sRGB formats
    SRGB8, 
    SRGBA8
};
//
enum class ETextureAddressMode { 
    CLAMP, 
    WRAP, 
    MIRROR 
};
//
enum class ETextureFilter { 
    NEAREST, 
    LINEAR,
	POINT,
	ANISOTROPIC,
	LINEAR_MIPPOINT,
	POINT_MIPLINEAR,
	MINLINEAR_MAGPOINT_MIPLINEAR,
	MINLINEAR_MAGPOINT_MIPPOINT,
	MINPOINT_MAGLINEAR_MIPLINEAR,
	MINPOINT_MAGLINEAR_MIPPOINT
};

enum class EAttachmentType {
    COLOR,
    DEPTH,
    DEPTH_STENCIL
};

enum class ELoadOp {
    LOAD,
    CLEAR,
    DONT_CARE
};

enum class EStoreOp {
    STORE,
    DONT_CARE
};

enum class EStencilPass {
    KEEP,
    REPLACE,
    INCREMENT,
    DECREMENT,
};

enum class EStencilMode {
    DISABLED = 0,

    /* Mask creation */
    WRITE,        // write 1s
    INCREMENT,    // nesting
    DECREMENT,

    /* Mask usage */
    TEST_EQUAL,
    TEST_LEQUAL,
    TEST_GEQUAL,
};

enum class EResourceState {
    UNDEFINED,
    PRESENT,
    COMMON,
    SHADER_READ,
    SHADER_WRITE,
    RENDER_TARGET,
    DEPTH_READ,
    DEPTH_WRITE,
    TRANSFER_SRC,
    TRANSFER_DST,
    VERTEX_BUFFER,
    INDEX_BUFFER,
    INDIRECT_ARGUMENT
};

enum class EResourceAccess : uint32_t {
    NONE = 0,
    READ = 1u << 0,
    WRITE = 1u << 1,
    READ_WRITE = (1u << 0) | (1u << 1)
};

enum class EGPUTextureViewType {
    DEFAULT,
    TEXTURE_2D,
    TEXTURE_2D_ARRAY,
    TEXTURE_3D,
    TEXTURE_CUBE,
    TEXTURE_CUBE_ARRAY
};

enum class EGPUQueryType {
    TIMESTAMP,
    OCCLUSION,
    PIPELINE_STATISTICS
};

enum class EGPUQueryResultFlags : uint32_t {
    NONE = 0,
    WAIT = 1u << 0,
    WITH_AVAILABILITY = 1u << 1,
    RESULT_64 = 1u << 2
};

enum class ERGPassType {
    GRAPHICS,
    COMPUTE,
    TRANSFER
};
enum class EResidencyState {
    RESIDENT,
    EVICTED,
    STREAMING
};

enum class EVertexElementFormat {
	SINGLE,
	VECTOR2,
	VECTOR3,
	VECTOR4,
	COLOR,
	BYTE4,
	SHORT2,
	SHORT4,
	NORMALIZEDSHORT2,
	NORMALIZEDSHORT4,
	HALFVECTOR2,
	HALFVECTOR4
};

enum class EVertexElementUsage {
	POSITION,
	COLOR,
	TEXTURECOORDINATE,
	NORMAL,
	BINORMAL,
	TANGENT,
	BLENDINDICES,
	BLENDWEIGHT,
	DEPTH,
	FOG,
	POINTSIZE,
	SAMPLE,
	TESSELATEFACTOR
};

struct Moss_GPUStencilOpState {
    EStencilOp fail_op{};
    EStencilOp pass_op{};
    EStencilOp depth_fail_op{};
    ECompareOp compare_op{};
};

struct Moss_GPUBlitRegion {
    uint32_t src_mip_level = 0;
    uint32_t src_base_layer = 0;
    uint32_t src_layer_count = 1;

    uint32_t dst_mip_level = 0;
    uint32_t dst_base_layer = 0;
    uint32_t dst_layer_count = 1;

    uint32_t src_x = 0;
    uint32_t src_y = 0;
    uint32_t src_z = 0;

    uint32_t dst_x = 0;
    uint32_t dst_y = 0;
    uint32_t dst_z = 0;

    uint32_t width = 1;
    uint32_t height = 1;
    uint32_t depth = 1;
};

struct Moss_GPUBufferBinding {
    Moss_GPUBuffer* buffer = nullptr;
    uint64_t offset = 0;
};

struct Moss_GPUBufferLocation {
    Moss_GPUBuffer* buffer = nullptr;
    uint64_t offset = 0;
};

struct Moss_GPUBufferRegion {
    uint64_t offset = 0;
    uint64_t size = 0;
};

struct Moss_GPUBlitInfo {
    Moss_GPUTexture* src_texture = nullptr;
    Moss_GPUTexture* dst_texture = nullptr;
    Moss_GPUBlitRegion region{};
};

struct Moss_GPUColorTargetBlendState {
    bool enable_blend = false;

    EBlendFactor src_color_factor{};
    EBlendFactor dst_color_factor{};
    EBlendOp color_op{};

    EBlendFactor src_alpha_factor{};
    EBlendFactor dst_alpha_factor{};
    EBlendOp alpha_op{};
};

struct Moss_GPUColorTargetDescription {
    ETextureFormat format{};
    Moss_GPUColorTargetBlendState blend_state{};
};

struct Moss_GPUColorTargetInfo {
    Moss_GPUTexture* texture = nullptr;
    uint32_t mip_level = 0;
    uint32_t layer = 0;
};

struct Moss_GPUDepthStencilState {
    bool depth_test_enable = false;
    bool depth_write_enable = false;
    ECompareOp depth_compare_op{};

    bool stencil_test_enable = false;
    uint8_t stencil_read_mask = 0xFF;
    uint8_t stencil_write_mask = 0xFF;
    Moss_GPUStencilOpState front_face{};
    Moss_GPUStencilOpState back_face{};
};

struct Moss_GPUDepthStencilTargetInfo {
    Moss_GPUTexture* texture = nullptr;
    uint32_t mip_level = 0;
    uint32_t layer = 0;
};

struct Moss_GPUIndirectDrawCommand {
    uint32_t vertex_count = 0;
    uint32_t instance_count = 1;
    uint32_t first_vertex = 0;
    uint32_t first_instance = 0;
};

struct Moss_GPUIndexedIndirectDrawCommand {
    uint32_t index_count = 0;
    uint32_t instance_count = 1;
    uint32_t first_index = 0;
    int32_t  vertex_offset = 0;
    uint32_t first_instance = 0;
};

struct Moss_GPUIndirectDispatchCommand {
    uint32_t group_count_x = 0;
    uint32_t group_count_y = 0;
    uint32_t group_count_z = 0;
};

struct Moss_GPUMultisampleState {
    uint32_t sample_count = 1;
    uint32_t sample_mask = 0xFFFFFFFFu;
    bool alpha_to_coverage = false;
};

struct Moss_GPURasterizerState {
    EFillMode fill_mode{};
    ECullMode cull_mode{};
    EFrontFace front_face{};
    bool depth_clamp_enable = false;
};

struct Moss_GPUSamplerCreateInfo {
    ETextureFilter min_filter{};
    ETextureFilter mag_filter{};
    ETextureFilter mip_filter{};
    ETextureAddressMode address_u{};
    ETextureAddressMode address_v{};
    ETextureAddressMode address_w{};
    float mip_lod_bias = 0.0f;
    float min_lod = 0.0f;
    float max_lod = 1000.0f;
    bool enable_anisotropy = false;
    float max_anisotropy = 1.0f;
};

struct Moss_GPUShaderCreateInfo {
    EShaderStage stage{};
    const void* bytecode = nullptr;
    size_t bytecode_size = 0;
    uint32_t format = MOSS_GPU_SHADERFORMAT_NONE;
    const char* entry_point = "main";
    const char* debug_name = nullptr;
};

struct Moss_GPUComputePipelineCreateInfo {
    Moss_GPUShader* compute_shader = nullptr;
    const Moss_ResourceSetLayout* const* set_layouts = nullptr;
    uint32_t set_layout_count = 0;
    const char* debug_name = nullptr;
};

struct Moss_GPUTextureCreateInfo {
    ETextureType type{};
    ETextureFormat format{};
    ETextureUsage usage{};
    uint32_t width = 1;
    uint32_t height = 1;
    uint32_t depth = 1;
    uint32_t layers = 1;
    uint32_t mip_levels = 1;
    uint32_t sample_count = 1;
};

struct Moss_GPUTextureViewCreateInfo {
    Moss_GPUTexture* texture = nullptr;
    EGPUTextureViewType type = EGPUTextureViewType::DEFAULT;
    ETextureFormat format{};
    ETextureUsage usage = ETextureUsage::SAMPLED;
    uint32_t base_mip_level = 0;
    uint32_t mip_level_count = 1;
    uint32_t base_layer = 0;
    uint32_t layer_count = 1;
};

struct Moss_GPUTransferBufferCreateInfo {
    uint64_t size = 0;
};

struct Moss_GPUQueryPoolCreateInfo {
    EGPUQueryType type = EGPUQueryType::TIMESTAMP;
    uint32_t query_count = 1;
};

struct Moss_GPUTextureLocation {
    uint32_t mip_level = 0;
    uint32_t layer = 0;
    uint32_t x = 0;
    uint32_t y = 0;
    uint32_t z = 0;
};

struct Moss_GPUTextureRegion {
    uint32_t mip_level = 0;
    uint32_t base_layer = 0;
    uint32_t layer_count = 1;
    uint32_t x = 0;
    uint32_t y = 0;
    uint32_t z = 0;
    uint32_t width = 1;
    uint32_t height = 1;
    uint32_t depth = 1;
};

struct Moss_GPUTextureSubresourceRange {
    uint32_t base_mip_level = 0;
    uint32_t mip_level_count = 1;
    uint32_t base_layer = 0;
    uint32_t layer_count = 1;
};

struct Moss_GPUTextureSamplerBinding {
    Moss_GPUTexture* texture = nullptr;
    Moss_GPUSampler* sampler = nullptr;
};

struct Moss_GPUTextureTransferInfo {
    const void* data = nullptr;
    uint32_t row_pitch = 0;
    uint32_t slice_pitch = 0;
    Moss_GPUTextureRegion region{};
};

struct Moss_GPUTransferBufferLocation {
    Moss_GPUTransferBuffer* transfer_buffer = nullptr;
    uint64_t offset = 0;
};

struct Moss_GPUVertexAttribute {
    uint32_t location = 0;
    uint32_t binding = 0;
    EVertexFormat format{};
    uint32_t offset = 0;
};

struct Moss_GPUVertexBufferDescription {
    uint32_t binding = 0;
    uint32_t stride = 0;
    bool per_instance = false;
};

struct Moss_GPUVertexInputState {
    const Moss_GPUVertexAttribute* attributes = nullptr;
    uint32_t attribute_count = 0;

    const Moss_GPUVertexBufferDescription* buffers = nullptr;
    uint32_t buffer_count = 0;
};

struct Moss_GPUStorageBufferReadWriteBinding {
    Moss_GPUBuffer* buffer = nullptr;
    uint64_t offset = 0;
    uint64_t size = 0;
};

struct Moss_GPUStorageTextureReadWriteBinding {
    Moss_GPUTexture* texture = nullptr;
    uint32_t mip_level = 0;
    uint32_t layer = 0;
};

struct Moss_GPUTextureBinding {
    Moss_GPUTextureView* texture_view = nullptr;
};

struct Moss_GPUResourceBinding {
    uint32_t binding = 0;
    Moss_ShaderResourceType type = Moss_ShaderResourceType::UNIFORM_BUFFER;
    EShaderStage stage_mask = EShaderStage::NONE;
    Moss_GPUBufferBinding uniform_buffer{};
    Moss_GPUStorageBufferReadWriteBinding storage_buffer{};
    Moss_GPUTextureBinding sampled_texture{};
    Moss_GPUStorageTextureReadWriteBinding storage_texture{};
    Moss_GPUSampler* sampler = nullptr;
    Moss_GPUTextureSamplerBinding texture_sampler{};
};

struct Moss_GPUResourceSetLayoutBinding {
    uint32_t binding = 0;
    Moss_ShaderResourceType type = Moss_ShaderResourceType::UNIFORM_BUFFER;
    uint32_t count = 1;
    EShaderStage stage_mask = EShaderStage::NONE;
};

struct Moss_GPUResourceSetLayoutCreateInfo {
    uint32_t set_index = 0;
    const Moss_GPUResourceSetLayoutBinding* bindings = nullptr;
    uint32_t binding_count = 0;
    bool bindless = false;
};

struct Moss_GPUResourceSetCreateInfo {
    Moss_ResourceSetLayout* layout = nullptr;
    const Moss_GPUResourceBinding* bindings = nullptr;
    uint32_t binding_count = 0;
};

struct Moss_GPUFramebufferColorAttachment {
    Moss_GPUTextureView* texture_view = nullptr;
    ELoadOp load_op = ELoadOp::CLEAR;
    EStoreOp store_op = EStoreOp::STORE;
    float clear_color[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
};

struct Moss_GPUFramebufferDepthStencilAttachment {
    Moss_GPUTextureView* texture_view = nullptr;
    ELoadOp load_op = ELoadOp::CLEAR;
    EStoreOp store_op = EStoreOp::STORE;
    float clear_depth = 1.0f;
    uint32_t clear_stencil = 0;
};

struct Moss_GPUFramebufferCreateInfo {
    uint32_t width = 1;
    uint32_t height = 1;
    const Moss_GPUFramebufferColorAttachment* color_attachments = nullptr;
    uint32_t color_attachment_count = 0;
    const Moss_GPUFramebufferDepthStencilAttachment* depth_stencil_attachment = nullptr;
};

struct Moss_GPUTextureBarrier {
    Moss_GPUTexture* texture = nullptr;
    EResourceState old_state = EResourceState::UNDEFINED;
    EResourceState new_state = EResourceState::COMMON;
    EResourceAccess old_access = EResourceAccess::NONE;
    EResourceAccess new_access = EResourceAccess::READ_WRITE;
    Moss_GPUTextureSubresourceRange range{};
};

struct Moss_GPUBufferBarrier {
    Moss_GPUBuffer* buffer = nullptr;
    EResourceState old_state = EResourceState::UNDEFINED;
    EResourceState new_state = EResourceState::COMMON;
    EResourceAccess old_access = EResourceAccess::NONE;
    EResourceAccess new_access = EResourceAccess::READ_WRITE;
    uint64_t offset = 0;
    uint64_t size = 0;
};

struct Moss_GPUBarrierInfo {
    const Moss_GPUTextureBarrier* texture_barriers = nullptr;
    uint32_t texture_barrier_count = 0;
    const Moss_GPUBufferBarrier* buffer_barriers = nullptr;
    uint32_t buffer_barrier_count = 0;
};

struct Moss_GPUSwapchainCreateInfo {
    Moss_Window* window = nullptr;
    uint32_t width = 0;
    uint32_t height = 0;
    ETextureFormat format = ETextureFormat::RGBA8;
    EGPUPresentMode present_mode = EGPUPresentMode::VSYNC;
};

struct Moss_GPUSwapchainTexture {
    Moss_GPUTexture* texture = nullptr;
    EGPUSwapchainResult result = EGPUSwapchainResult::ERROR;
};

struct Moss_GPUOpenGLOptions {
    uint32_t major_version = 3;
    uint32_t minor_version = 3;
    bool core_profile = true;
    bool debug_context = false;
    bool forward_compatible = false;
};

struct Moss_GPUVulkanOptions {
    bool enable_validation = false;
    bool enable_synchronization_validation = false;
    bool enable_debug_markers = true;
    const char* const* required_instance_extensions = nullptr;
    uint32_t required_instance_extension_count = 0;
    const char* const* required_device_extensions = nullptr;
    uint32_t required_device_extension_count = 0;
};

struct Moss_GPUDirectX12Options {
    bool enable_debug_layer = false;
    bool enable_gpu_validation = false;
    bool enable_debug_markers = true;
    uint32_t node_mask = 0;
};

struct Moss_GPUMetalOptions {
    bool enable_validation = false;
    bool enable_debug_markers = true;
    bool prefer_low_power_device = false;
    bool use_argument_buffers = true;
};

struct Moss_GPUDeviceProperties {
    const char* driver_name = nullptr;
    const char* device_name = nullptr;
    const char* vendor_name = nullptr;
    uint32_t vendor_id = 0;
    uint32_t device_id = 0;

    uint64_t dedicated_video_memory = 0;
    uint64_t shared_system_memory = 0;

    uint32_t max_texture_dimension_2d = 0;
    uint32_t max_texture_array_layers = 0;
    uint32_t max_frames_in_flight = 0;

    bool supports_compute = true;
    bool supports_async_compute = false;
    bool supports_mesh_shaders = false;
    bool supports_bindless = false;
    bool supports_debug_markers = false;
};
struct Moss_GPUBufferDesc {
    uint64_t size;
    EGPUBufferUsage usage;
    int cpu_visible; /* staging vs device local */
};

struct Moss_VertexAttribute {
    uint32_t location;
    EVertexFormat format;
    uint32_t offset;
    EVertexInputRate rate;
};

struct Moss_ShaderResourceBinding {
    const char* name;

    Moss_ShaderResourceType type;
    EShaderStage stage_mask;

    uint32_t set;       /* Descriptor set / argument buffer */
    uint32_t binding;  /* Binding slot */
    uint32_t count;    /* Array size */

};

struct Moss_PipelineShaderStage {
    EShaderStage stage;
    Moss_Shader* shader;
};

struct Moss_ResourceSetLayoutBinding {
    Moss_ShaderResourceType type;
    uint32_t binding;
    uint32_t count;
    EShaderStage stage_mask;
};

struct Moss_TextureDesc {
    ETextureType type;
    ETextureFormat format;
    ETextureUsage usage;

    uint32_t width;
    uint32_t height;
    uint32_t depth;     /* For 3D textures */
    uint32_t layers;    /* Array / cube */
    uint32_t mip_levels;

    int generate_mips;
};

struct Moss_GPUSamplerDesc {
    ETextureFilter min_filter;
    ETextureFilter mag_filter;
    ETextureFilter mip_filter;

    ETextureAddressMode address_u;
    ETextureAddressMode address_v;
    ETextureAddressMode address_w;

    float mip_lod_bias;
    float max_anisotropy;
};

struct Moss_TextureViewDesc {
    Moss_Texture* texture;
    ETextureFormat format;

    uint32_t base_mip;
    uint32_t mip_count;

    uint32_t base_layer;
    uint32_t layer_count;
};

struct Moss_TextureUploadDesc {
    const void* data;
    uint32_t width;
    uint32_t height;
    uint32_t depth;
    uint32_t mip_level;
    uint32_t base_layer;
    uint32_t layer_count;
    uint32_t row_pitch;
    uint32_t slice_pitch;
};

struct Moss_ResourceSetLayoutDesc {
    uint32_t set_index;

    const Moss_ResourceSetLayoutBinding* bindings;
    uint32_t binding_count;

    int bindless; /* enables bindless for this set */
};

struct Moss_RGTextureDesc {
    uint32_t width, height;
    ETextureFormat format;
    uint32_t mip_levels;
    uint32_t layers;
};

struct Moss_RGPassDesc {
    ERGPassType type;
    const char* name;

    void (*record)(Moss_GPUCommandBuffer* cmd, void* user_data);
    void* user_data;
};

struct Moss_StreamedTextureDesc {
    Moss_TextureDesc desc;
    uint32_t max_resident_mips;
};

struct Moss_FramebufferAttachmentDesc
{
    EAttachmentType type;
    ETextureFormat format;

    ELoadOp  load_op;
    EStoreOp store_op;

    float clear_color[4];   /* Only for color */
    float clear_depth;      /* Only for depth */
    uint32_t clear_stencil;

};

struct Moss_FramebufferDesc {
    uint32_t width;
    uint32_t height;

    const Moss_FramebufferAttachmentDesc* attachments;
    uint32_t attachment_count;

    int sampled; /* Can attachments be sampled in shaders? */
};

struct Moss_DepthStencilState {
    bool depth_test;
    bool depth_write;
    ECompareOp depth_compare;

    EStencilMode stencil;
};

MOSS_API Moss_GPUCommandBuffer* Moss_AcquireGPUCommandBuffer(Moss_GPUDevice* device);
MOSS_API void Moss_BeginGPUComputePass(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_BeginGPUCopyPass(Moss_GPUCommandBuffer* cmd);
MOSS_API Moss_GPUBuffer* Moss_CreateGPUBuffer(Moss_GPUDevice* device, const Moss_GPUBufferDesc* desc);
MOSS_API void Moss_DestroyGPUDevice(Moss_GPUDevice* device);
MOSS_API void Moss_BeginGPURenderPass(Moss_GPUCommandBuffer* cmd, Moss_Framebuffer* framebuffer);
MOSS_API void Moss_BindGPUComputeSamplers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUSampler* const* samplers, uint32_t count);
MOSS_API void Moss_BindGPUComputeTextures(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUTexture* const* textures, uint32_t texture_count);
MOSS_API void Moss_BindGPUComputeUniformBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUBufferBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUFragmentSamplers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUSampler* const* samplers, uint32_t sampler_count);
MOSS_API void Moss_BindGPUFragmentTextures(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUTexture* const* textures, uint32_t texture_count);
MOSS_API void Moss_BindGPUFragmentUniformBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUBufferBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUIndexBuffer(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* buffer, uint64_t offset, EGPUIndexType index_type);
MOSS_API void Moss_BindGPUPipeline(Moss_GPUCommandBuffer* cmd, Moss_PipelineState* pipeline);
MOSS_API void Moss_BindGPUResourceSet(Moss_GPUCommandBuffer* cmd, uint32_t set_index, Moss_ResourceSet* set);
MOSS_API void Moss_BindGPUVertexBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_binding, const Moss_GPUBufferBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUVertexSamplers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUSampler* const* samplers, uint32_t sampler_count);
MOSS_API void Moss_BindGPUVertexTextures(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, Moss_GPUTexture* const* textures, uint32_t texture_count);
MOSS_API void Moss_BindGPUVertexUniformBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUBufferBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BlitGPUTexture(Moss_GPUCommandBuffer* cmd, Moss_Texture* src, Moss_Texture* dst, const Moss_GPUBlitRegion* region);
MOSS_API uint32_t Moss_CalculateGPUTextureFormatSize(ETextureFormat format, uint32_t width, uint32_t height, uint32_t depth);
MOSS_API void Moss_CancelGPUCommandBuffer(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_CopyGPUBufferToBuffer(Moss_GPUCommandBuffer* cmd,Moss_GPUBuffer* src,Moss_GPUBuffer* dst,const Moss_GPUBufferRegion* src_region,const Moss_GPUBufferRegion* dst_region);
MOSS_API void Moss_CopyGPUBufferToTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* src, Moss_GPUTexture* dst, const Moss_GPUBufferRegion* src_region, const Moss_GPUTextureRegion* dst_region);
MOSS_API void Moss_CopyGPUTextureToBuffer(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* src, Moss_GPUBuffer* dst, const Moss_GPUTextureRegion* src_region, const Moss_GPUBufferRegion* dst_region);
MOSS_API void Moss_CopyGPUTextureToTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* src, Moss_GPUTexture* dst, const Moss_GPUTextureRegion* src_region, const Moss_GPUTextureRegion* dst_region);
MOSS_API Moss_GPUSampler* Moss_CreateGPUSampler( Moss_GPUDevice* device, const Moss_GPUSamplerCreateInfo* create_info);
MOSS_API Moss_GPUShader* Moss_CreateGPUShader(Moss_GPUDevice* device, const Moss_GPUShaderCreateInfo* create_info);
MOSS_API Moss_ComputePipelineState* Moss_CreateGPUComputePipeline(Moss_GPUDevice* device, const Moss_GPUComputePipelineCreateInfo* create_info);
MOSS_API Moss_GPUTexture* Moss_CreateGPUTexture(Moss_GPUDevice* device, const Moss_GPUTextureCreateInfo* create_info);
MOSS_API Moss_GPUTextureView* Moss_CreateGPUTextureView(Moss_GPUDevice* device, const Moss_GPUTextureViewCreateInfo* create_info);
MOSS_API Moss_GPUTransferBuffer* Moss_CreateGPUTransferBuffer(Moss_GPUDevice* device, const Moss_GPUTransferBufferCreateInfo* create_info);
MOSS_API Moss_Framebuffer* Moss_CreateGPUFramebuffer(Moss_GPUDevice* device, const Moss_GPUFramebufferCreateInfo* create_info);
MOSS_API Moss_ResourceSetLayout* Moss_CreateGPUResourceSetLayout(Moss_GPUDevice* device, const Moss_GPUResourceSetLayoutCreateInfo* create_info);
MOSS_API Moss_ResourceSet* Moss_CreateGPUResourceSet(Moss_GPUDevice* device, const Moss_GPUResourceSetCreateInfo* create_info);
MOSS_API Moss_GPUQueryPool* Moss_CreateGPUQueryPool(Moss_GPUDevice* device, const Moss_GPUQueryPoolCreateInfo* create_info);
MOSS_API void Moss_DispatchGPUCompute(Moss_GPUCommandBuffer* cmd, uint32_t group_count_x, uint32_t group_count_y, uint32_t group_count_z);
MOSS_API void Moss_DispatchGPUComputeIndirect(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* indirect_buffer, uint64_t offset);
MOSS_API void Moss_DownloadFromGPUBuffer(Moss_GPUDevice* device, Moss_GPUBuffer* src_buffer, void* dst_data, uint64_t size, uint64_t src_offset);
MOSS_API void Moss_DownloadFromGPUTexture(Moss_GPUDevice* device, Moss_GPUTexture* src_texture, const Moss_GPUTextureRegion* src_region, void* dst_data, uint32_t dst_row_pitch, uint32_t dst_slice_pitch);
MOSS_API void Moss_DrawGPUIndexedPrimitives(Moss_GPUCommandBuffer* cmd, uint32_t index_count, uint32_t instance_count, uint32_t first_index, int32_t vertex_offset, uint32_t first_instance);
MOSS_API void Moss_DrawGPUIndexedPrimitivesIndirect(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* indirect_buffer, uint64_t offset, uint32_t draw_count, uint32_t stride);
MOSS_API void Moss_DrawGPUPrimitives(Moss_GPUCommandBuffer* cmd, uint32_t vertex_count, uint32_t instance_count, uint32_t first_vertex, uint32_t first_instance);
MOSS_API void Moss_DrawGPUPrimitivesIndirect(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* indirect_buffer, uint64_t offset, uint32_t draw_count, uint32_t stride);
MOSS_API void Moss_EndGPUComputePass(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_EndGPUCopyPass(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_EndGPURenderPass(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_GDKResumeGPU(Moss_GPUDevice* device);
MOSS_API void Moss_GDKSuspendGPU(Moss_GPUDevice* device);
MOSS_API void Moss_GenerateMipmapsForGPUTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* texture);
MOSS_API const char* Moss_GetGPUDriver( uint32_t driver_index);
MOSS_API Moss_GPUBackendType Moss_GetCompiledGPUBackendType(void);
MOSS_API Moss_GPUBackendType Moss_GetGPUDeviceBackendType(Moss_GPUDevice* device);
MOSS_API const char* Moss_GPUBackendGetName(Moss_GPUBackendType backend);
MOSS_API uint32_t Moss_GPUBackendGetShaderFormats(Moss_GPUBackendType backend);
MOSS_API bool Moss_GPUBackendIsCompiled(Moss_GPUBackendType backend);
MOSS_API bool Moss_GPUBackendIsSupportedOnPlatform(Moss_GPUBackendType backend);
MOSS_API bool Moss_GetGPUBackendInfo(Moss_GPUBackendType backend, Moss_GPUBackendInfo* out_info);
/*! @brief Register a native backend function table for the selected API. Backend modules should call this during startup before device creation. @param backend Backend API to register. @param native_table Backend function table owned by the caller/static backend module. @return true when the table was accepted. */
MOSS_API bool Moss_RegisterNativeGPUBackend(Moss_GPUBackendType backend, const void* native_table);
/*! @brief Return whether a native backend table has been registered for an API. */
MOSS_API bool Moss_HasNativeGPUBackend(Moss_GPUBackendType backend);
MOSS_API uint32_t Moss_GetGPUShaderFormats( Moss_GPUDevice* device);
MOSS_API ETextureFormat Moss_GetGPUTextureFormatFromPixelFormat(EPixelFormat pixel_format);
MOSS_API uint32_t Moss_GetNumGPUDrivers(void);
MOSS_API EPixelFormat Moss_GetPixelFormatFromGPUTextureFormat(ETextureFormat texture_format);
MOSS_API bool Moss_GPUSupportsProperties(Moss_GPUDevice* device);
MOSS_API bool Moss_GPUSupportsShaderFormats(Moss_GPUDevice* device, uint32_t shader_format_mask);
MOSS_API uint32_t Moss_GPUTextureFormatTexelBlockSize( ETextureFormat format);
MOSS_API bool Moss_GPUTextureSupportsFormat(Moss_GPUDevice* device,ETextureFormat format, ETextureUsage usage);
MOSS_API bool Moss_GPUTextureSupportsSampleCount(Moss_GPUDevice* device,ETextureFormat format, uint32_t sample_count);
MOSS_API void Moss_InsertGPUDebugLabel(Moss_GPUCommandBuffer* cmd, const char* label);
MOSS_API void* Moss_MapGPUTransferBuffer(Moss_GPUDevice* device, Moss_GPUTransferBuffer* transfer_buffer);
MOSS_API void Moss_PopGPUDebugGroup(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_PushGPUComputeUniformData(Moss_GPUCommandBuffer* cmd, uint32_t slot, const void* data, uint32_t size);
MOSS_API void Moss_PushGPUDebugGroup(Moss_GPUCommandBuffer* cmd, const char* label);
MOSS_API void Moss_PushGPUFragmentUniformData(Moss_GPUCommandBuffer* cmd, uint32_t slot, const void* data, uint32_t size);
MOSS_API void Moss_PushGPUVertexUniformData(Moss_GPUCommandBuffer* cmd, uint32_t slot, const void* data, uint32_t size);
MOSS_API bool Moss_QueryGPUFence(Moss_GPUDevice* device, Moss_GPUFence* fence);
MOSS_API void Moss_ReleaseGPUBuffer(Moss_GPUDevice* device, Moss_GPUBuffer* buffer);
MOSS_API void Moss_ReleaseGPUFence(Moss_GPUDevice* device, Moss_GPUFence* fence);
MOSS_API void Moss_ReleaseGPUSampler(Moss_GPUDevice* device, Moss_GPUSampler* sampler);
MOSS_API void Moss_ReleaseGPUShader(Moss_GPUDevice* device, Moss_GPUShader* shader);
MOSS_API void Moss_ReleaseGPUComputePipeline(Moss_GPUDevice* device, Moss_ComputePipelineState* pipeline);
MOSS_API void Moss_ReleaseGPUTexture(Moss_GPUDevice* device, Moss_GPUTexture* texture);
MOSS_API void Moss_ReleaseGPUTextureView(Moss_GPUDevice* device, Moss_GPUTextureView* texture_view);
MOSS_API void Moss_ReleaseGPUTransferBuffer(Moss_GPUDevice* device, Moss_GPUTransferBuffer* transfer_buffer);
MOSS_API void Moss_ReleaseGPUFramebuffer(Moss_GPUDevice* device, Moss_Framebuffer* framebuffer);
MOSS_API void Moss_ReleaseGPUResourceSetLayout(Moss_GPUDevice* device, Moss_ResourceSetLayout* layout);
MOSS_API void Moss_ReleaseGPUResourceSet(Moss_GPUDevice* device, Moss_ResourceSet* set);
MOSS_API void Moss_ReleaseGPUQueryPool(Moss_GPUDevice* device, Moss_GPUQueryPool* query_pool);
MOSS_API void Moss_SetGPUAllowedFramesInFlight(Moss_GPUDevice* device, uint32_t frames_in_flight);
MOSS_API void Moss_SetGPUBlendConstants(Moss_GPUCommandBuffer* cmd, float r, float g, float b, float a);
MOSS_API void Moss_SetGPUBufferName(Moss_GPUDevice* device, Moss_GPUBuffer* buffer, const char* name);
MOSS_API void Moss_SetGPUScissor(Moss_GPUCommandBuffer* cmd, const Moss_Rect* scissor);
MOSS_API void Moss_SetGPUStencilReference(Moss_GPUCommandBuffer* cmd,uint32_t reference);
MOSS_API void Moss_SetGPUTextureName(Moss_GPUDevice* device, Moss_GPUTexture* texture, const char* name);
MOSS_API void Moss_SetGPUViewport(Moss_GPUCommandBuffer* cmd, const Moss_GPUViewport* viewport);
MOSS_API void Moss_SubmitGPUCommandBuffer(Moss_GPUDevice* device, Moss_GPUCommandBuffer* cmd);
MOSS_API Moss_GPUFence* Moss_SubmitGPUCommandBufferAndAcquireFence(Moss_GPUDevice* device, Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_BindGPUComputePipeline(Moss_GPUCommandBuffer* cmd, Moss_ComputePipelineState* pipeline);
MOSS_API void Moss_BarrierGPUResources(Moss_GPUCommandBuffer* cmd, const Moss_GPUBarrierInfo* barrier_info);
MOSS_API void Moss_ResetGPUQueryPool(Moss_GPUCommandBuffer* cmd, Moss_GPUQueryPool* query_pool, uint32_t first_query, uint32_t query_count);
MOSS_API void Moss_WriteGPUTimestamp(Moss_GPUCommandBuffer* cmd, Moss_GPUQueryPool* query_pool, uint32_t query_index);
MOSS_API void Moss_BeginGPUQuery(Moss_GPUCommandBuffer* cmd, Moss_GPUQueryPool* query_pool, uint32_t query_index);
MOSS_API void Moss_EndGPUQuery(Moss_GPUCommandBuffer* cmd, Moss_GPUQueryPool* query_pool, uint32_t query_index);
MOSS_API bool Moss_GetGPUQueryResults(Moss_GPUDevice* device, Moss_GPUQueryPool* query_pool, uint32_t first_query, uint32_t query_count, void* data, uint64_t data_size, uint64_t stride, EGPUQueryResultFlags flags);
MOSS_API void Moss_TransitionGPUBuffer(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* buffer, EResourceState old_state, EResourceState new_state);
MOSS_API void Moss_TransitionGPUTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* texture, EResourceState old_state, EResourceState new_state);
MOSS_API void Moss_UnmapGPUTransferBuffer(Moss_GPUDevice* device, Moss_GPUTransferBuffer* transfer_buffer);
MOSS_API void Moss_UploadToGPUBuffer(Moss_GPUDevice* device, Moss_GPUBuffer* dst_buffer, const void* src_data, uint64_t size, uint64_t dst_offset);
MOSS_API void Moss_UploadToGPUTexture(Moss_GPUDevice* device, Moss_GPUTexture* dst_texture, const Moss_GPUTextureTransferInfo* transfer_info);
MOSS_API void Moss_WaitForGPUFences(Moss_GPUDevice* device, Moss_GPUFence* const* fences, uint32_t fence_count, bool wait_all, uint64_t timeout_ns);
MOSS_API void Moss_WaitForGPUIdle(Moss_GPUDevice* device);
MOSS_API bool Moss_WindowSupportsGPUPresentMode(Moss_Window* window, EGPUPresentMode present_mode);

/*
MOSS_API Moss_GPUBlitInfo();
MOSS_API Moss_GPUBlitRegion();
MOSS_API Moss_GPUBufferBinding();
MOSS_API Moss_GPUBufferCreateInfo();
MOSS_API Moss_GPUBufferLocation();
MOSS_API Moss_GPUBufferRegion();
MOSS_API Moss_GPUColorTargetBlendState();
MOSS_API Moss_GPUColorTargetDescription();
MOSS_API Moss_GPUColorTargetInfo();
MOSS_API Moss_GPUDepthStencilState();
MOSS_API Moss_GPUDepthStencilTargetInfo();
MOSS_API Moss_GPUIndexedIndirectDrawCommand();
MOSS_API Moss_GPUIndirectDispatchCommand();
MOSS_API Moss_GPUIndirectDrawCommand();
MOSS_API Moss_GPUMultisampleState();
MOSS_API Moss_GPURasterizerState();
MOSS_API Moss_GPUSamplerCreateInfo();
MOSS_API Moss_GPUShaderCreateInfo();
MOSS_API Moss_GPUStencilOpState();
MOSS_API Moss_GPUTextureCreateInfo();
MOSS_API Moss_GPUTextureLocation();
MOSS_API Moss_GPUTextureRegion();
MOSS_API Moss_GPUTextureSamplerBinding();
MOSS_API Moss_GPUTextureTransferInfo();
MOSS_API Moss_GPUTransferBufferCreateInfo();
MOSS_API Moss_GPUTransferBufferLocation();
MOSS_API Moss_GPUVertexAttribute();
MOSS_API Moss_GPUVertexBufferDescription();
MOSS_API Moss_GPUVertexInputState();
MOSS_API Moss_GPUViewport();
*/

MOSS_API void Moss_BindGPUComputeStorageBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUStorageBufferReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUComputeStorageTextures( Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUStorageTextureReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUFragmentStorageBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUStorageBufferReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUFragmentStorageTextures(Moss_GPUCommandBuffer* cmd, uint32_t first_slot,const Moss_GPUStorageTextureReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUVertexStorageBuffers(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUStorageBufferReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API void Moss_BindGPUVertexStorageTextures(Moss_GPUCommandBuffer* cmd, uint32_t first_slot, const Moss_GPUStorageTextureReadWriteBinding* bindings, uint32_t binding_count);
MOSS_API const char* Moss_GetGPUDeviceDriver(Moss_GPUDevice* device);
MOSS_API const Moss_GPUDeviceProperties* Moss_GetGPUDeviceProperties(Moss_GPUDevice* device);
MOSS_API void Moss_ReleaseWindowFromGPUDevice(Moss_GPUDevice* device, Moss_Window* window);
MOSS_API bool Moss_ClaimWindowForGPUDevice(Moss_GPUDevice* device, Moss_Window* window);
MOSS_API void Moss_UpdateGPUResourceSet(Moss_GPUDevice* device, Moss_ResourceSet* set, const Moss_GPUResourceBinding* bindings, uint32_t binding_count);


struct Moss_GPUDeviceDesc {
    Moss_Window* window = nullptr;

    uint32_t backbuffer_width = 0;
    uint32_t backbuffer_height = 0;

    EGPUPresentMode present_mode = EGPUPresentMode::VSYNC;
    bool enable_validation = false;
#if defined(MOSS_DEBUG)
    bool enable_debug_markers = true;
#endif // MOSS_DEBUG
    Moss_GPUBackendType backend = MOSS_GPU_BACKEND_DEFAULT;
    const void* backend_options = nullptr;
};


MOSS_API Moss_GPUDevice* Moss_CreateGPUDevice(const Moss_GPUDeviceDesc* desc);
MOSS_API Moss_GPUDevice* Moss_CreateGPUDeviceWithProperties(const Moss_GPUDeviceDesc* desc, const Moss_GPUDeviceProperties* requested_properties);

MOSS_API Moss_GPUBuffer* Moss_GPUBufferCreate(Moss_GPUDevice* device, const Moss_GPUBufferDesc* desc);
MOSS_API void Moss_GPUBufferUpload(Moss_GPUDevice* device, Moss_GPUBuffer* buffer, const void* data, uint64_t size, uint64_t offset);
MOSS_API void* Moss_GPUBufferMap(Moss_GPUDevice* device, Moss_GPUBuffer* buffer);
MOSS_API void Moss_GPUBufferUnmap(Moss_GPUDevice* device, Moss_GPUBuffer* buffer);

MOSS_API void Moss_GPUBufferDestroy(Moss_GPUDevice* device, Moss_GPUBuffer* buffer);

MOSS_API bool Moss_AcquireGPUSwapchainTexture(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture** texture);
MOSS_API EGPUSwapchainResult Moss_AcquireGPUSwapchainTextureStatus(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture** texture);
MOSS_API ETextureFormat Moss_GetGPUSwapchainTextureFormat(Moss_GPUDevice* device, Moss_Window* window);
MOSS_API bool Moss_SetGPUSwapchainParameters(Moss_GPUDevice* device, Moss_Window* window, uint32_t width, uint32_t height, EGPUPresentMode present_mode);
MOSS_API EGPUSwapchainResult Moss_ResizeGPUSwapchain(Moss_GPUDevice* device, Moss_Window* window, uint32_t width, uint32_t height);
MOSS_API bool Moss_WaitAndAcquireGPUSwapchainTexture(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture** texture, uint64_t timeout_ns);
MOSS_API EGPUSwapchainResult Moss_WaitAndAcquireGPUSwapchainTextureStatus(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture** texture, uint64_t timeout_ns);
MOSS_API bool Moss_WaitForGPUSwapchain(Moss_GPUDevice* device, Moss_Window* window, uint64_t timeout_ns);
MOSS_API bool Moss_WindowSupportsGPUSwapchainComposition(Moss_Window* window);
MOSS_API bool Moss_PresentGPUSwapchain(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture* texture);
MOSS_API EGPUSwapchainResult Moss_PresentGPUSwapchainStatus(Moss_GPUDevice* device, Moss_Window* window, Moss_GPUTexture* texture);


MOSS_API void Moss_GPUClear(Moss_GPUCommandBuffer* cmd, float r, float g, float b, float a);


MOSS_API Moss_GPUSampler* Moss_GPUSamplerCreate(Moss_GPUDevice* renderer, const Moss_GPUSamplerDesc* desc);
MOSS_API void Moss_GPUSamplerDestroy(Moss_GPUDevice* device, Moss_GPUSampler* sampler);

MOSS_API Moss_Texture* Moss_TextureCreate(Moss_GPUDevice* device, const Moss_TextureDesc* desc);
MOSS_API void Moss_TextureDestroy(Moss_GPUDevice* device, Moss_Texture* texture);


MOSS_API void Moss_TextureUpload(Moss_GPUDevice* device, Moss_Texture* texture, const Moss_TextureUploadDesc* desc);
MOSS_API void Moss_TextureGenerateMips(Moss_GPUDevice* device, Moss_Texture* texture);

/* ======================================================
 * External GPU/Renderer Utility Libraries
 * =================================================== */
enum Moss_GPUExternalFeature : uint32_t {
    MOSS_GPU_EXTERNAL_FEATURE_FSR1 = 1u << 0,
    MOSS_GPU_EXTERNAL_FEATURE_FSR2 = 1u << 1,
    MOSS_GPU_EXTERNAL_FEATURE_MESHOPTIMIZER = 1u << 2,
    MOSS_GPU_EXTERNAL_FEATURE_SMOLV = 1u << 3,
    MOSS_GPU_EXTERNAL_FEATURE_VULKAN_MEMORY_ALLOCATOR = 1u << 4
};

struct Moss_GPUExternalFeatures {
    bool fsr1 = false;
    bool fsr2 = false;
    bool meshoptimizer = false;
    bool smolv = false;
    bool vulkan_memory_allocator = false;
};

enum Moss_FSR2QualityMode : uint32_t {
    MOSS_FSR2_QUALITY = 1,
    MOSS_FSR2_BALANCED = 2,
    MOSS_FSR2_PERFORMANCE = 3,
    MOSS_FSR2_ULTRA_PERFORMANCE = 4
};

struct Moss_FSR2RenderResolution {
    uint32_t width = 0;
    uint32_t height = 0;
};

MOSS_API uint32_t Moss_GPUGetExternalFeatureMask(void);
MOSS_API bool Moss_GPUExternalFeatureAvailable(Moss_GPUExternalFeature feature);
MOSS_API void Moss_GPUGetExternalFeatures(Moss_GPUExternalFeatures* out_features);
MOSS_API const char* Moss_GPUExternalFeatureName(Moss_GPUExternalFeature feature);

MOSS_API void Moss_FSR1BuildEasuConstants(uint32_t out_constants16[16], float input_viewport_width, float input_viewport_height, float input_width, float input_height, float output_width, float output_height);
MOSS_API float Moss_FSR2GetUpscaleRatio(Moss_FSR2QualityMode quality);
MOSS_API bool Moss_FSR2GetRenderResolution(uint32_t display_width, uint32_t display_height, Moss_FSR2QualityMode quality, Moss_FSR2RenderResolution* out_resolution);
MOSS_API int32_t Moss_FSR2GetJitterPhaseCount(int32_t render_width, int32_t display_width);
MOSS_API bool Moss_FSR2GetJitterOffset(float* out_x, float* out_y, int32_t index, int32_t phase_count);

MOSS_API size_t Moss_MeshGenerateVertexRemap(uint32_t* destination, const uint32_t* indices, size_t index_count, const void* vertices, size_t vertex_count, size_t vertex_size);
MOSS_API bool Moss_MeshOptimizeVertexCache(uint32_t* destination, const uint32_t* indices, size_t index_count, size_t vertex_count);
MOSS_API bool Moss_MeshOptimizeOverdraw(uint32_t* destination, const uint32_t* indices, size_t index_count, const float* vertex_positions, size_t vertex_count, size_t vertex_positions_stride, float threshold);
MOSS_API size_t Moss_MeshOptimizeVertexFetch(void* destination, uint32_t* indices, size_t index_count, const void* vertices, size_t vertex_count, size_t vertex_size);

MOSS_API bool Moss_SMOLVEncode(const void* spirv_data, size_t spirv_size, void* out_smolv_data, size_t* inout_smolv_size, uint32_t flags);
MOSS_API size_t Moss_SMOLVGetDecodedSize(const void* smolv_data, size_t smolv_size);
MOSS_API bool Moss_SMOLVDecode(const void* smolv_data, size_t smolv_size, void* out_spirv_data, size_t spirv_size, uint32_t flags);
MOSS_API bool Moss_GPUVulkanMemoryAllocatorAvailable(void);

struct Moss_GPUClothSolver;

struct Moss_GPUClothSolverDesc {
    Moss_ComputePipelineState* pipeline = nullptr;
    bool take_pipeline_ownership = false;
    Moss_GPUShaderCreateInfo shader{};
    Moss_GPUComputePipelineCreateInfo pipeline_info{};
    uint32_t group_size = 64;
};

struct Moss_GPUClothDispatchDesc {
    Moss_GPUBuffer* positions = nullptr;
    Moss_GPUBuffer* previous_positions = nullptr;
    Moss_GPUBuffer* velocities = nullptr;
    Moss_GPUBuffer* constraints = nullptr;
    uint64_t positions_size = 0;
    uint64_t previous_positions_size = 0;
    uint64_t velocities_size = 0;
    uint64_t constraints_size = 0;
    uint32_t particle_count = 0;
    uint32_t constraint_count = 0;
    uint32_t iterations = 1;
    float delta_time = 1.0f / 60.0f;
    float damping = 0.01f;
    float stiffness = 1.0f;
};

MOSS_API Moss_GPUClothSolver* Moss_GPUClothSolverCreate(Moss_GPUDevice* device, const Moss_GPUClothSolverDesc* desc);
MOSS_API void Moss_GPUClothSolverDestroy(Moss_GPUDevice* device, Moss_GPUClothSolver* solver);
MOSS_API bool Moss_GPUClothSolverDispatch(Moss_GPUCommandBuffer* cmd, Moss_GPUClothSolver* solver, const Moss_GPUClothDispatchDesc* desc);

struct Moss_TextureAssetDesc {
    const char* path = nullptr;
    ETextureFormat format = ETextureFormat::UNKNOWN;
    bool generate_mips = true;
};

struct Moss_ShaderAssetDesc {
    const char* path = nullptr;
    EShaderStage stage;
    const char* entry_point = nullptr;
};

//MOSS_API Moss_BindlessHandle Moss_GPUAssetLoadTexture(Moss_AssetManager* manager, Moss_GPUDevice* device, const Moss_TextureAssetDesc* desc);
//MOSS_API Moss_BindlessHandle Moss_GPUAssetLoadShader(Moss_AssetManager* manager, Moss_GPUDevice* device, const Moss_ShaderAssetDesc* desc);

//MOSS_API void Moss_DrawFullscreenTriangle(Moss_GPUDevice* device, Moss_GPUDevice*);



// GPU Commands

MOSS_API Moss_GPUCommandBuffer* Moss_GPUCommandBufferBegin(Moss_GPUDevice* device, ECommandQueue queue);
MOSS_API void Moss_GPUCommandBufferEnd(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_GPUCommandBufferSubmit(Moss_GPUDevice* device, Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_CmdBeginRenderPass(Moss_GPUCommandBuffer* cmd, Moss_Framebuffer* fb);
MOSS_API void Moss_CmdEndRenderPass(Moss_GPUCommandBuffer* cmd);
MOSS_API void Moss_CmdBindPipeline(Moss_GPUCommandBuffer* cmd, Moss_PipelineState* pipeline);
MOSS_API void Moss_CmdBindResourceSet(Moss_GPUCommandBuffer* cmd, uint32_t set_index, Moss_ResourceSet* set);
MOSS_API void Moss_CmdBindVertexBuffer(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* buffer, uint64_t offset);
MOSS_API void Moss_CmdBindIndexBuffer(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* buffer, uint64_t offset);
MOSS_API void Moss_CmdDraw(Moss_GPUCommandBuffer* cmd, uint32_t vertex_count, uint32_t first_vertex);
MOSS_API void Moss_CmdDrawIndexed(Moss_GPUCommandBuffer* cmd, uint32_t index_count, uint32_t first_index, int32_t vertex_offset);
MOSS_API void Moss_CmdDispatch(Moss_GPUCommandBuffer* cmd, uint32_t x, uint32_t y, uint32_t z);



MOSS_API Moss_RGTexture* Moss_RGPassReadTexture(Moss_RGPass* pass, Moss_RGTexture* texture, EResourceState state);
MOSS_API Moss_RGTexture* Moss_RGPassWriteTexture(Moss_RGPass* pass, Moss_RGTexture* texture, EResourceState state);


MOSS_API int Moss_GPUDeviceSupportsAsyncCompute(Moss_GPUDevice* renderer);
MOSS_API void Moss_TextureSetResidency(Moss_Texture* texture, EResidencyState state);

// Pipeline

struct Moss_VertexLayoutDesc {
    const Moss_VertexAttribute* attributes = nullptr;
    uint32_t attribute_count = 0;
    uint32_t stride = 0;
};

struct Moss_PipelineColorBlendAttachmentDesc {
    bool blend_enable = false;

    EBlendFactor src_color_factor = EBlendFactor::SRC_ALPHA;
    EBlendFactor dst_color_factor = EBlendFactor::ONE_MINUS_SRC_ALPHA;
    EBlendOp color_blend_op = EBlendOp::OP_ADD;

    EBlendFactor src_alpha_factor = EBlendFactor::ONE;
    EBlendFactor dst_alpha_factor = EBlendFactor::ZERO;
    EBlendOp alpha_blend_op = EBlendOp::OP_ADD;

    uint8_t color_write_mask = 0xF; /* RGBA bits */
};

struct Moss_PipelineDesc {
    const char* name = nullptr;

    /* Shader stages making up the pipeline (vertex+fragment, or a single compute stage). */
    const Moss_PipelineShaderStage* stages = nullptr;
    uint32_t stage_count = 0;

    Moss_VertexLayoutDesc vertex_layout{};

    ETopology topology = ETopology::TRIANGLE;
    EFillMode fill_mode = EFillMode::SOLID;
    ECullMode cull_mode = ECullMode::BACKFACE;
    EFrontFace front_face = EFrontFace::COUNTER_CLOCKWISE;

    Moss_DepthStencilState depth_stencil{};

    const Moss_PipelineColorBlendAttachmentDesc* color_blend_attachments = nullptr;
    uint32_t color_blend_attachment_count = 0;

    /* Render target formats this pipeline is compiled against. */
    const ETextureFormat* color_attachment_formats = nullptr;
    uint32_t color_attachment_count = 0;
    ETextureFormat depth_attachment_format = ETextureFormat::UNKNOWN;

    uint32_t sample_count = 1;
};

// Shaders
struct Moss_ShaderDesc {
    EShaderStage stage;
    const char* path;
    const char* entry_point;
};

MOSS_API Moss_Shader* Moss_ShaderCreate(Moss_GPUDevice* device, const Moss_ShaderDesc* desc);
MOSS_API void Moss_ShaderDestroy(Moss_GPUDevice* device, Moss_Shader* shader);

// Bindless Textures
MOSS_API Moss_BindlessHandle Moss_BindlessRegisterTexture(Moss_GPUDevice* renderer, void* texture);
MOSS_API Moss_BindlessHandle Moss_BindlessRegisterBuffer(Moss_GPUDevice* renderer, Moss_GPUBuffer* buffer);
MOSS_API void Moss_BindlessUnregister(Moss_GPUDevice* renderer, Moss_BindlessHandle handle);


MOSS_API Moss_PipelineState* Moss_PipelineCreate(Moss_GPUDevice* device, const Moss_PipelineDesc* desc);
MOSS_API void Moss_PipelineDestroy(Moss_GPUDevice* device, Moss_PipelineState* pipeline);



#if defined(MOSS_ENABLE_MESHLETS) && (defined(MOSS_GRAPHICS_VULKAN) || defined(MOSS_GRAPHICS_DIRECTX))
/* ======================================================
 * Meshlet / Clustered Mesh Support
 * =================================================== */
// A single meshlet holds a small cluster of vertices and primitives
struct alignas(16) Moss_Meshlet {
    float center[3];
    float radius;

    int8_t cone_axis[3];   // normalized direction in [-127,127]
    int8_t cone_cutoff;    // cos(cone_angle) packed into 0..127

    uint32_t dataOffset;   // offset to packed vertex indices
    uint32_t baseVertex;   // offset for base vertex
    uint8_t vertexCount;
    uint8_t triangleCount;
    uint8_t shortRefs;     // 4-bit packed indices flag
    uint8_t padding;       // pad to 16 bytes
};
// Optional meshlet cluster info, useful for indirect rendering
struct Moss_MeshletCluster {
    Moss_Meshlet* meshlets;
    uint32_t meshlet_count;

    uint32_t* draw_commands;   // optional multi-draw
    uint32_t draw_command_count;
};

// GPU-side buffers to hold meshlet data
struct Moss_MeshletBuffers {
    Moss_GPUBuffer* vertex_indices;  // packed vertex indices buffer
    Moss_GPUBuffer* primitives;      // triangle indices buffer
    Moss_GPUBuffer* meshlets;        // buffer of Moss_Meshlet structs
    uint32_t meshlet_count;

    // Optional: indirect draw buffer for GPU
    Moss_GPUBuffer* indirect_draws;
};
#endif // MOSS_GRAPHICS_VULKAN || MOSS_GRAPHICS_DIRECTX


#if defined(MOSS_GRAPHICS_VULKAN)
/*! @brief Window Resize for vulkan*/
MOSS_API void Moss_WindowResizeVK(VkPhysicalDevice physicalDevice, VkDevice device, VkSwapchainKHR& swapchain, VkExtent2D& swapchainExtent, 
    std::vector<VkFramebuffer>& swapchainFramebuffers, std::vector<VkImageView>& swapchainImageViews, VkImage& depthImage, VkDeviceMemory& depthImageMemory, VkImageView& depthImageView);
    //MOSS_API Moss_GPUVulkanOptions();
    //MOSS_API void Moss_GPUDeviceResizeSwapchain(Moss_GPUDevice* device, uint32_t width, uint32_t height);
#endif

// Debug / Utils
enum class Moss_Result { Success, Error };

MOSS_API void Moss_GPUFatalError(Moss_Result result);



MOSS_API void Moss_SetGPUViewports(Moss_GPUCommandBuffer* cmd, const Moss_GPUViewport* viewports, uint32_t count);
MOSS_API void Moss_SetGPUScissors(Moss_GPUCommandBuffer* cmd, const Moss_Rect* scissors, uint32_t count);


MOSS_API void Moss_ClearGPUTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* texture, const float color[4]);
MOSS_API void Moss_ClearGPUDepthStencilTexture(Moss_GPUCommandBuffer* cmd, Moss_GPUTexture* texture, float depth, uint8_t stencil);

MOSS_API void Moss_DrawGPUIndexedPrimitivesIndirectCount(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* indirect_buffer, uint64_t offset, Moss_GPUBuffer* count_buffer, uint64_t count_offset, uint32_t max_draw_count, uint32_t stride);
MOSS_API void Moss_DrawGPUPrimitivesIndirectCount(Moss_GPUCommandBuffer* cmd, Moss_GPUBuffer* indirect_buffer, uint64_t offset, Moss_GPUBuffer* count_buffer, uint64_t count_offset, uint32_t max_draw_count, uint32_t stride);


MOSS_API void Moss_SetGPUDepthBias(Moss_GPUCommandBuffer* cmd, float constant_factor, float clamp, float slope_factor);


struct Moss_GPUSemaphore;

MOSS_API Moss_GPUSemaphore* Moss_CreateGPUSemaphore(Moss_GPUDevice* device);
MOSS_API void Moss_ReleaseGPUSemaphore(Moss_GPUDevice* device, Moss_GPUSemaphore* semaphore);
MOSS_API void Moss_SignalGPUSemaphoreValue(Moss_GPUDevice* device, Moss_GPUSemaphore* semaphore, uint64_t value);
MOSS_API bool Moss_WaitGPUSemaphoreValue(Moss_GPUDevice* device, Moss_GPUSemaphore* semaphore, uint64_t value, uint64_t timeout_ns);
MOSS_API void Moss_SubmitGPUCommandBufferWithSemaphores(Moss_GPUDevice* device, Moss_GPUCommandBuffer* cmd, Moss_GPUSemaphore* const* wait_semaphores, const uint64_t* wait_values, uint32_t wait_count, Moss_GPUSemaphore* const* signal_semaphores, const uint64_t* signal_values, uint32_t signal_count);



MOSS_API uint32_t Moss_GetGPUBindlessCapacity(Moss_GPUDevice* device, Moss_ShaderResourceType type);

// Vulkan & DX12 spesific
struct Moss_GPUPipelineCache;

MOSS_API Moss_GPUPipelineCache* Moss_CreateGPUPipelineCache(Moss_GPUDevice* device, const void* initial_data, size_t initial_size);
MOSS_API size_t Moss_GetGPUPipelineCacheData(Moss_GPUDevice* device, Moss_GPUPipelineCache* cache, void* out_data, size_t out_size);
MOSS_API void Moss_ReleaseGPUPipelineCache(Moss_GPUDevice* device, Moss_GPUPipelineCache* cache);

#ifdef MOSS_GRAPHICS_VULKAN
#endif // MOSS_GRAPHICS_VULKAN

#include <Moss/Variants/Color.h>
#include <Moss/Variants/Vector/Float2.h>
#include <Moss/Variants/Vector/Float3.h>
#include <Moss/Variants/Vector/Vec2.h>
#include <Moss/Variants/Vector/Vec3.h>
#include <Moss/Variants/Math/Real.h>
#include <Moss/Variants/Rect.h>

/* ======================================================
 * Forward Declerations
 * =================================================== */

struct Moss_Renderer;

struct Font;
struct SkyBox;
struct Viewport;
struct SubViewport;
struct FogVolume;
struct SurfaceInstance;
struct Texture;
struct Moss_Mesh;
struct Moss_Font;
struct Moss_Model;

struct Frustum2D { };
struct Frustum3D { };

struct Moss_RendererDesc {
    Moss_Window* window = nullptr;
    Moss_GPUDevice* gpu_device = nullptr;
    Color clear_color = Color(0.0f, 0.0f, 0.0f, 1.0f);
    uint32_t backbuffer_width = 0;
    uint32_t backbuffer_height = 0;
    uint32_t virtual_width = 0;
    uint32_t virtual_height = 0;
    EGPUPresentMode present_mode = EGPUPresentMode::VSYNC;
    bool enable_debug = false;
};

struct Moss_RenderFrameDesc {
    const void* camera = nullptr;
    float delta_time = 0.0f;
    float world_scale = 1.0f;
    Color clear_color = Color(0.0f, 0.0f, 0.0f, 1.0f);
};

struct Moss_DrawMeshDesc {
    Moss_Mesh* mesh = nullptr;
    Moss_PipelineState* pipeline = nullptr;
    Moss_ResourceSet* resource_set = nullptr;
    float transform[16];
    VisibleLayer visibility = 0xFFFFFFFFu;
};

struct Moss_DrawModelDesc {
    Moss_Model* model = nullptr;
    Moss_PipelineState* pipeline = nullptr;
    Moss_ResourceSet* resource_set = nullptr;
    float transform[16];
    VisibleLayer visibility = 0xFFFFFFFFu;
};

enum class MaterialTextureType {
    Color,
    Roughness, // packed g
    Metalness, // packed b
    Normal,
    Occlusion, // packed r
    Emission,
    Height,    // packed a
    AlphaMask, // packed into color a
    Packed,    // occlusion, roughness, metalness, height
    Max
};


struct Moss_Material;
struct Moss_SpriteBatch;
struct Moss_DebugDrawList;
struct Moss_Camera;
struct Moss_ShadowMap;

struct Moss_MaterialTextureDesc {
    MaterialTextureType type;
    Texture* texture;
    Moss_GPUSampler* sampler = nullptr;
    uint32_t binding = 0;
};

struct Moss_MaterialUniformDesc {
    const char* name = nullptr;
    const void* data = nullptr;
    uint32_t size = 0;
    uint32_t binding = 0;
};

struct Moss_ShaderVariantDesc {
    const char* name = nullptr;
    const char* vertex_shader = nullptr;
    const char* fragment_shader = nullptr;
    const char* compute_shader = nullptr;
    uint32_t flags = 0;
};

struct Moss_MaterialDesc {
    const char* name = nullptr;
    const Moss_MaterialTextureDesc* textures = nullptr;
    uint32_t texture_count = 0;
    const Moss_MaterialUniformDesc* uniforms = nullptr;
    uint32_t uniform_count = 0;
    const Moss_ShaderVariantDesc* variants = nullptr;
    uint32_t variant_count = 0;
    Moss_PipelineState* pipeline = nullptr;
    Moss_ResourceSet* resource_set = nullptr;
};

struct Moss_PipelineCacheDesc {
    uint32_t max_pipelines = 256;
    bool allow_hot_reload = false;
};

struct Moss_FontGlyph {
    uint32_t codepoint = 0;
    float x0 = 0.0f;
    float y0 = 0.0f;
    float x1 = 0.0f;
    float y1 = 0.0f;
    float u0 = 0.0f;
    float v0 = 0.0f;
    float u1 = 0.0f;
    float v1 = 0.0f;
    float xadvance = 0.0f;
};

struct Moss_FontDesc {
    const char* path = nullptr;
    const void* data = nullptr;
    size_t data_size = 0;
    float pixel_size = 16.0f;
    uint32_t atlas_width = 1024;
    uint32_t atlas_height = 1024;
    uint32_t first_codepoint = 32;
    uint32_t codepoint_count = 96;
    bool upload_to_gpu = true;
};

struct Moss_FontMetrics {
    float pixel_size = 0.0f;
    float ascent = 0.0f;
    float descent = 0.0f;
    float line_gap = 0.0f;
    float line_height = 0.0f;
    float baseline = 0.0f;
};

struct Moss_TextMeasure {
    float width = 0.0f;
    float height = 0.0f;
};

struct Moss_DrawTextDesc {
    Moss_Font* font = nullptr;
    const char* text = nullptr;
    Float2 position = Float2(0.0f, 0.0f);
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
    float scale = 1.0f;
    float depth = 0.0f;
    VisibleLayer visibility = 0xFFFFFFFFu;
};

struct Moss_FontVertex {
    Float2 position = Float2(0.0f, 0.0f);
    Float2 uv = Float2(0.0f, 0.0f);
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
};

struct Moss_SpriteDesc {
    Texture* texture;
    Moss_Material* material = nullptr;
    Float2 position = Float2(0.0f, 0.0f);
    Float2 size = Float2(1.0f, 1.0f);
    Float2 origin = Float2(0.5f, 0.5f);
    Float2 uv_min = Float2(0.0f, 0.0f);
    Float2 uv_max = Float2(1.0f, 1.0f);
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
    float rotation = 0.0f;
    float depth = 0.0f;
    VisibleLayer visibility = 0xFFFFFFFFu;
};

struct Moss_DebugLineDesc {
    Float3 from = Float3(0.0f, 0.0f, 0.0f);
    Float3 to = Float3(0.0f, 0.0f, 0.0f);
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
    float thickness = 1.0f;
};

struct Moss_DebugBoxDesc {
    Float3 center = Float3(0.0f, 0.0f, 0.0f);
    Float3 size = Float3(1.0f, 1.0f, 1.0f);
    const float* transform = nullptr;
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
};

struct Moss_DebugSphereDesc {
    Float3 center = Float3(0.0f, 0.0f, 0.0f);
    float radius = 1.0f;
    Color color = Color(1.0f, 1.0f, 1.0f, 1.0f);
    uint32_t segments = 24;
};

struct Moss_DebugNavmeshDesc {
    const Float3* vertices = nullptr;
    uint32_t vertex_count = 0;
    const uint32_t* indices = nullptr;
    uint32_t index_count = 0;
    Color color = Color(0.1f, 0.8f, 0.3f, 1.0f);
};

struct Moss_DebugPhysicsContactDesc {
    Float3 position = Float3(0.0f, 0.0f, 0.0f);
    Float3 normal = Float3(0.0f, 1.0f, 0.0f);
    float impulse = 0.0f;
    Color color = Color(1.0f, 0.6f, 0.1f, 1.0f);
};

struct Moss_Camera2DDesc {
    Float2 position = Float2(0.0f, 0.0f);
    Float2 offset = Float2(0.0f, 0.0f);
    float zoom = 1.0f;
    float rotation = 0.0f;
    float viewport_width = 1.0f;
    float viewport_height = 1.0f;
};

struct Moss_Camera3DDesc {
    Float3 position = Float3(0.0f, 0.0f, 0.0f);
    Float3 target = Float3(0.0f, 0.0f, -1.0f);
    Float3 up = Float3(0.0f, 1.0f, 0.0f);
    float fov_degrees = 45.0f;
    float aspect_ratio = 1.0f;
    float near_plane = 0.1f;
    float far_plane = 1000.0f;
};

struct Moss_ShadowMapDesc {
    uint32_t width = 2048;
    uint32_t height = 2048;
    ETextureFormat depth_format = ETextureFormat::Depth32F;
    bool enable_cascades = false;
    uint32_t cascade_count = 1;
};


struct Moss_PostProcessPass {
    Moss_PipelineState* pipeline;
    Moss_ResourceSet* resource_set;
    Moss_Framebuffer* target;
};

struct Viewport {
    float x;
    float y;
    float width;
    float height;

    float min_depth;
    float max_depth;
};

struct SubViewport {
    Viewport viewport;
    Moss_Framebuffer* target;
};

struct Camera2D {
    RVec2 position;
	RVec2 offset;
    float zoom = 1.0f;
    float rotation = 0.0f;

    RMat44 u_viewProj;
	Frustum2D m_frustum;

    LightMask light_mask;
	VisibleLayer visible_layer;
};

struct Camera3D {
    RVec3 position;
	Vec3 up = Vec3(0.0f, 1.0f, 0.0f);    // Y is up
    Vec3 target;
	Quat Orientation = Quat::Identity();

    float speed = 0.1f;
    float sensitivity = 100;

    float fov = 45.0f;          // Field of view (degrees)
    float aspectRatio;          // avoid divide-by-zero
    float nearPlane = 0.1f;
    float farPlane = 1000.0f;

    RMat44 u_viewProj;
	Frustum3D m_frustum;

    CullMask cullMask;
	LightMask light_mask;
};

struct Material2D {
    Color albedo;
    Texture* albedoMap;
    Texture* normalMap;
};

struct Material3D {
    Color albedo;
    float* metallic;
    float* roughness;
    float* ao;
    float* specular;
    Texture* albedoMap;
    Texture* normalMap;
    Texture* roughnessMap;
    Texture* metallicMap;
    Texture* aoMap;
};


// Lighting
// TextureLight2D is a Light that uses a texture as its emission
struct TextureLight2D { 
    float intensity, rotation; 
    Texture* texture; 
    Float2 position; 
    Color color; 
    LightMask filter; 
};
// DirectionalLight2D
struct DirectionalLight2D { 
    float intensity, rotation; 
    Color color; 
    LightMask filter; 
};
// PointLight2D
struct PointLight2D { 
    float intensity, rotation, radius; 
    Float2 position; 
    Color color; 
    LightMask filter; 
};

struct TextureLight3D { 
    float intensity; 
    Texture* texture;
    Float3 position, rotation; 
    Color color; 
    LightMask filter;
};
struct DirectionalLight3D { 
    float intensity;
    Float3 rotation;
    Color color;
    LightMask filter;
};
struct SpotLight3D { 
    float intensity, radius, angle, penumbra; 
    Float3 position, rotation; 
    Color color; 
    LightMask filter; 
};
struct OmniLight3D { 
    float intensity, radius; 
    Float3 position; 
    Color color; 
    LightMask filter; 
};

struct SurfaceColor {
    Color color;
    Moss_Rect resource_set;
    Moss_PipelineState* pipeline;
};
struct SurfaceRect {
    Color color;
    Texture* texture;
    Moss_Rect resource_set;
    Moss_PipelineState* pipeline;
};

struct SurfaceRectInstance {
    Color color;
    Texture* texture;
    Moss_Rect resource_set;
    Moss_PipelineState* pipeline;
    float transform[16]; /* column-major mat4 */
};

struct Moss_Mesh {
    Material3D material;
    Moss_GPUBuffer* vertex_buffer;
    Moss_GPUBuffer* index_buffer;

    uint32_t vertex_count;
    uint32_t index_count;

    uint32_t vertex_stride;
};
struct MeshInstance {
    Moss_Mesh* mesh;
    float transform[16]; /* column-major mat4 */
    VisibleLayer visibility;
};

struct Moss_ModelNode { char name[128]{}; int32_t parent = -1; float local_transform[16]{}; float world_transform[16]{}; };
struct Moss_ModelBone { char name[128]{}; int32_t node_index = -1; float inverse_bind_matrix[16]{}; float pose_transform[16]{}; };
struct Moss_MorphTarget { char name[128]{}; float weight = 0.0f; };
struct Moss_ModelAnimation { char name[128]{}; float duration_seconds = 0.0f; float ticks_per_second = 0.0f; };
enum class Moss_ModelLoadError { None, InvalidArgument, FileNotFound, UnsupportedFormat, ImportFailed, OutOfMemory };
struct Moss_Model {
    Moss_Mesh** meshes = nullptr; uint32_t mesh_count = 0;
    Moss_ModelNode* nodes = nullptr; uint32_t node_count = 0;
    Moss_ModelBone* bones = nullptr; uint32_t bone_count = 0;
    Moss_MorphTarget* morph_targets = nullptr; uint32_t morph_target_count = 0;
    Moss_ModelAnimation* animations = nullptr; uint32_t animation_count = 0;
};

struct ModelInstance {
    Moss_Model* model;
    float transform[16];
    VisibleLayer visibility;
};

using Mesh = Moss_Mesh;
using Model = Moss_Model;

struct SkyBox {
    Texture* cubemap;
    Moss_GPUSampler* sampler;
    Moss_PipelineState* pipeline;
    Moss_ResourceSet* resource_set;
};

struct FogVolume {
    float transform[16];
    float density;
    float falloff;
    float height;
    Color color;
    CullMask cull_mask;
};

struct Sprite2D {
    Texture* texture;
    Moss_Rect rect;
    Moss_PipelineState* pipeline;
    float rotation;
    Float2 uv_min;
    Float2 uv_max;

    Material2D material;

    VisibleLayer visibility;
};

struct Sprite3D {
    Moss_Mesh* sampler;

    float transform[16];  /* world matrix */

    float size[2];
    Color color;

    VisibleLayer visibility;
};


struct Decal {
    Texture* Albedo;
    Texture* Normal;
    Texture* Orm;
    Texture* Emission;
    Color color;
    float emission_energy;
    float blendFactor = 1.0f;
    Mat44 model;
    CullMask filter;
};

MOSS_API Moss_Material* Moss_RendererCreateMaterial(Moss_Renderer* renderer, const Moss_MaterialDesc* desc);
MOSS_API void Moss_RendererDestroyMaterial(Moss_Renderer* renderer, Moss_Material* material);
MOSS_API int Moss_MaterialSetUniform(Moss_Material* material, const char* name, const void* data, uint32_t size);
MOSS_API int Moss_MaterialSetTexture(Moss_Material* material, MaterialTextureType type, Texture* texture, Moss_GPUSampler* sampler);

MOSS_API Moss_PipelineState* Moss_RendererCreatePipeline(Moss_Renderer* renderer, const Moss_PipelineDesc* desc);
MOSS_API void Moss_PipelineBind(Moss_PipelineState* pipeline);
MOSS_API void Moss_PipelineUnbind(Moss_PipelineState* pipeline);
MOSS_API void Moss_PipelineSetUniform(Moss_PipelineState* pipeline, const char* name, const void* data, uint32_t size);
MOSS_API void Moss_PipelineFlush(Moss_PipelineState* pipeline);
MOSS_API int Moss_PipelineValidate(Moss_PipelineState* pipeline);

MOSS_API Moss_ResourceSet* Moss_RendererCreateResourceSet(Moss_Renderer* renderer, const Moss_ResourceSetLayoutDesc* desc);
MOSS_API void Moss_RendererDestroyResourceSet(Moss_Renderer* renderer, Moss_ResourceSet* set);
MOSS_API void Moss_ResourceSetBindUniformBuffer(Moss_ResourceSet* set, uint32_t binding, Moss_GPUBuffer* buffer);
MOSS_API void Moss_ResourceSetBindUniformBufferRange(Moss_ResourceSet* set, uint32_t binding, Moss_GPUBuffer* buffer, size_t offset, size_t size);
MOSS_API void Moss_ResourceSetBindStorageBuffer(Moss_ResourceSet* set, uint32_t binding, Moss_GPUBuffer* buffer);
MOSS_API void Moss_ResourceSetBindTexture(Moss_ResourceSet* set, uint32_t binding, Texture* texture);
MOSS_API void Moss_ResourceSetBindSampler(Moss_ResourceSet* set, uint32_t binding, Moss_GPUSampler* sampler);
MOSS_API void Moss_ResourceSetBind(Moss_Renderer* renderer, Moss_PipelineState* pipeline, uint32_t set_index, Moss_ResourceSet* set);

MOSS_API Moss_Framebuffer* Moss_RendererCreateFramebuffer(Moss_Renderer* renderer, const Moss_FramebufferDesc* desc);
MOSS_API void Moss_RendererDestroyFramebuffer(Moss_Renderer* renderer, Moss_Framebuffer* framebuffer);
MOSS_API void Moss_FramebufferResize(Moss_Framebuffer* framebuffer, uint32_t width, uint32_t height);
MOSS_API void Moss_PostProcessExecute(Moss_Renderer* renderer, const Moss_PostProcessPass* pass);
MOSS_API void Moss_FramebufferBegin(Moss_Renderer* renderer, Moss_Framebuffer* framebuffer);
MOSS_API void Moss_FramebufferEnd(Moss_Renderer* renderer, Moss_Framebuffer* framebuffer);
MOSS_API void Moss_TextureBarrier(Moss_Renderer* renderer, Texture* texture, EResourceState old_state, EResourceState new_state);
MOSS_API Moss_Framebuffer* Moss_RendererGetBackbuffer(Moss_Renderer* renderer);
MOSS_API void Moss_RenderSubViewport(Moss_GPUCommandBuffer* cmd, const SubViewport* sub_viewport, Moss_SubViewportRecordFn record, void* user_data);

MOSS_API Moss_Renderer* Moss_RendererCreate(Moss_Window* window, const Moss_RendererDesc* desc);
MOSS_API Moss_Renderer* Moss_CreateRenderer(Moss_Window* window);
MOSS_API void Moss_RendererDestroy(Moss_Renderer* renderer);
MOSS_API void Moss_TerminateRenderer(Moss_Renderer* renderer);
MOSS_API void Moss_RendererBeginFrame(Moss_Renderer* renderer);
MOSS_API void Moss_RendererBeginFrameEx(Moss_Renderer* renderer, const Moss_RenderFrameDesc* desc);
MOSS_API void Moss_RendererEndFrame(Moss_Renderer* renderer);
MOSS_API Moss_GPUDevice* Moss_RendererGetGPUDevice(Moss_Renderer* renderer);

MOSS_API Moss_Mesh* Moss_MeshLoadFBX(const char* file_path);
MOSS_API Moss_Mesh* Moss_MeshLoadOBJ(const char* file_path);
MOSS_API Moss_Mesh* Moss_MeshLoadGLB(const char* file_path);

MOSS_API Moss_Model* Moss_ModelLoadFBX(const char* file_path);
MOSS_API Moss_Model* Moss_ModelLoadOBJ(const char* file_path);
MOSS_API Moss_Model* Moss_ModelLoadGLB(const char* file_path);
MOSS_API Moss_Model* Moss_ModelLoad(const char* file_path);
MOSS_API Moss_ModelLoadError Moss_ModelGetLastLoadError();
MOSS_API const char* Moss_ModelGetLastLoadErrorMessage();
MOSS_API int Moss_ModelFindBone(const Moss_Model* model, const char* name);
MOSS_API int Moss_ModelFindMorphTarget(const Moss_Model* model, const char* name);
MOSS_API bool Moss_ModelSetBoneTransform(Moss_Model* model, uint32_t bone_index, const float* transform16);
MOSS_API bool Moss_ModelSetMorphWeight(Moss_Model* model, uint32_t morph_index, float weight);
struct Moss_MeshAssetDesc {
    const char* path = nullptr;
};

struct Moss_FontAssetDesc {
    const char* path = nullptr;
    float pixel_size = 16.0f;
};

//MOSS_API Moss_AssetHandle Moss_RendererAssetLoadMesh(Moss_AssetManager* manager, Moss_Renderer* renderer, const Moss_MeshAssetDesc* desc);
//MOSS_API Moss_Mesh* Moss_RendererAssetGetMesh(Moss_AssetManager* manager, Moss_AssetHandle handle);
//MOSS_API Moss_AssetHandle Moss_RendererAssetLoadFont(Moss_AssetManager* manager, Moss_Renderer* renderer, const Moss_FontAssetDesc* desc);
//MOSS_API Moss_Font* Moss_RendererAssetGetFont(Moss_AssetManager* manager, Moss_AssetHandle handle);

MOSS_API void Moss_RendererDrawMesh(Moss_Renderer* renderer, const Moss_DrawMeshDesc* desc);
MOSS_API void Moss_RendererDrawModelDesc(Moss_Renderer* renderer, const Moss_DrawModelDesc* desc);
MOSS_API void Moss_RendererDrawModel(Moss_Renderer* renderer, const Moss_Model* model, const float* transform);

MOSS_API Moss_Font* Moss_RendererCreateFont(Moss_Renderer* renderer, const Moss_FontDesc* desc);
MOSS_API void Moss_RendererDestroyFont(Moss_Renderer* renderer, Moss_Font* font);
MOSS_API Moss_Font* Moss_FontLoad(const char* path, float pixel_size);
MOSS_API Moss_Font* Moss_FontCreateFromMemory(const void* data, size_t data_size, float pixel_size);
MOSS_API void Moss_FontDestroy(Moss_Font* font);
MOSS_API const Moss_FontMetrics* Moss_FontGetMetrics(const Moss_Font* font);
MOSS_API const Moss_FontGlyph* Moss_FontGetGlyph(const Moss_Font* font, uint32_t codepoint);
MOSS_API const unsigned char* Moss_FontGetAtlasPixels(const Moss_Font* font, uint32_t* width, uint32_t* height, uint32_t* stride);
MOSS_API Texture* Moss_FontGetAtlasTexture(Moss_Font* font);
MOSS_API bool Moss_FontUploadAtlas(Moss_Renderer* renderer, Moss_Font* font);
MOSS_API Moss_TextMeasure Moss_FontMeasureText(const Moss_Font* font, const char* text, float scale);
MOSS_API size_t Moss_FontBuildTextQuads(const Moss_DrawTextDesc* desc, Moss_FontVertex* out_vertices, size_t vertex_capacity);
MOSS_API void Moss_RendererDrawText(Moss_Renderer* renderer, const Moss_DrawTextDesc* desc);
MOSS_API uint32_t Moss_RendererGetFontBackendMask(void);

MOSS_API void Moss_RendererDrawSprite(Moss_Renderer* renderer, const Moss_SpriteDesc* desc);
MOSS_API Moss_SpriteBatch* Moss_RendererCreateSpriteBatch(Moss_Renderer* renderer, uint32_t capacity);
MOSS_API void Moss_RendererDestroySpriteBatch(Moss_Renderer* renderer, Moss_SpriteBatch* batch);
MOSS_API void Moss_SpriteBatchClear(Moss_SpriteBatch* batch);
MOSS_API int Moss_SpriteBatchAdd(Moss_SpriteBatch* batch, const Moss_SpriteDesc* desc);
MOSS_API void Moss_RendererDrawSpriteBatch(Moss_Renderer* renderer, const Moss_SpriteBatch* batch);

MOSS_API Moss_Camera* Moss_CameraCreate2D(const Moss_Camera2DDesc* desc);
MOSS_API void Moss_CameraSetPosition2D(Moss_Camera camera, Vec2 position);
MOSS_API void Moss_CameraSetTarget2D(Moss_Camera camera, Vec2 target);
MOSS_API void Moss_CameraFollow2D(Moss_Camera camera, Vec2 target);
MOSS_API void Moss_CameraDestroy2D(Moss_Camera2DDesc* camera);

MOSS_API Moss_Camera* Moss_CameraCreate3D(const Moss_Camera3DDesc* desc);
MOSS_API void Moss_CameraSetPosition3D(Moss_Camera camera, Vec3 position);
MOSS_API void Moss_CameraSetTarget3D(Moss_Camera camera, Vec3 target);
MOSS_API void Moss_CameraFollow3D(Moss_Camera camera, Vec3 target);
MOSS_API void Moss_CameraDestroy3D(Moss_Camera3DDesc* camera);
MOSS_API void Moss_RendererSetCamera(Moss_Renderer* renderer, Moss_Camera* camera);

MOSS_API Moss_ShadowMap* Moss_RendererCreateShadowMap(Moss_Renderer* renderer, const Moss_ShadowMapDesc* desc);
MOSS_API void Moss_RendererDestroyShadowMap(Moss_Renderer* renderer, Moss_ShadowMap* shadow_map);
MOSS_API void Moss_RendererBeginShadowPass(Moss_Renderer* renderer, Moss_ShadowMap* shadow_map);
MOSS_API void Moss_RendererEndShadowPass(Moss_Renderer* renderer, Moss_ShadowMap* shadow_map);

MOSS_API void Moss_MeshDraw(Moss_Mesh* mesh);
MOSS_API void Moss_ModelDraw(Moss_Model* model);

MOSS_API void Moss_MeshRemove(Moss_Mesh* mesh);
MOSS_API void Moss_ModelRemove(Moss_Model* model);

// Compatibility aliases for the older renderer header names.
MOSS_API Moss_ResourceSet* Moss_ResourceSetCreate(Moss_Renderer* renderer, const Moss_ResourceSetLayoutDesc* desc);
MOSS_API void Moss_ResourceSetDestroy(Moss_ResourceSet* set);
MOSS_API Moss_Framebuffer* Moss_FramebufferCreate(Moss_Renderer* renderer, const Moss_FramebufferDesc* desc);
MOSS_API void Moss_FramebufferDestroy(Moss_Framebuffer* framebuffer);


enum Moss_Upscaler {
    MOSS_UPSCALER_NONE,
    MOSS_UPSCALER_FSR1,
    MOSS_UPSCALER_FSR2
};


struct Moss_RendererUpscalerDesc {
    Moss_Upscaler upscaler = MOSS_UPSCALER_NONE;
    Moss_FSR2QualityMode fsr2_quality = MOSS_FSR2_QUALITY;
    bool enable_sharpening = false;
    float sharpness = 0.0f;
};

MOSS_API void Moss_RendererSetUpscaler(Moss_Renderer* renderer, Moss_Upscaler upscaler);
MOSS_API void Moss_RendererSetUpscalerDesc(Moss_Renderer* renderer, const Moss_RendererUpscalerDesc* desc);


#if defined(MOSS_DEBUG_RENDERER) || !defined(NDEBUG)
/*! @brief Get the active physical GPU name for debug overlays. @return Backend-owned string, or null if unavailable. @ingroup Renderer Debug/Utils. */
MOSS_API char* Moss_GPUGetPhysicalDeviceName();
/*! @brief Get the active graphics API name for debug overlays. @return Backend-owned string, or null if unavailable. @ingroup Renderer Debug/Utils. */
MOSS_API char* Moss_GPUAPIGetName();
/*! @brief Get the active graphics API version string for debug overlays. @return Backend-owned string, or null if unavailable. @ingroup Renderer Debug/Utils. */
MOSS_API char* Moss_GPUAPIGetVersion();

/*
/// Note that this class is meant to be a quick start for implementing a debug renderer, it is not the most efficient way to implement a debug renderer.
class MOSS_DEBUG_RENDERER_EXPORT DebugRendererSimple : public DebugRenderer
{
public:
	MOSS_OVERRIDE_NEW_DELETE

	/// Constructor
								DebugRendererSimple();

	/// Should be called every frame by the application to provide the camera position.
	/// This is used to determine the correct LOD for rendering.
	void						SetCameraPos(RVec3Arg inCameraPos)
	{
		mCameraPos = inCameraPos;
		mCameraPosSet = true;
	}

	/// Fallback implementation that uses DrawLine to draw a triangle (override this if you have a version that renders solid triangles)
	virtual void				DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override
	{
		DrawLine(inV1, inV2, inColor);
		DrawLine(inV2, inV3, inColor);
		DrawLine(inV3, inV1, inColor);
	}

protected:
	/// Implementation of DebugRenderer interface
	virtual Batch				CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override;
	virtual Batch				CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32_t *inIndices, int inIndexCount) override;
	virtual void				DrawGeometry(RMat44Arg inModelMatrix, const AABB3 &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override;

private:
	/// Implementation specific batch object
	class BatchImpl : public RefTargetVirtual
	{
	public:
		MOSS_OVERRIDE_NEW_DELETE

		virtual void			AddRef() override			{ ++mRefCount; }
		virtual void			Release() override			{ if (--mRefCount == 0) delete this; }

		TArray<Triangle>			mTriangles;

	private:
		atomic<uint32_t>			mRefCount = 0;
	};

	/// Last provided camera position
	RVec3						mCameraPos;
	bool						mCameraPosSet = false;
};

/// Implementation of DebugRenderer that records the API invocations to be played back later
class MOSS_API DebugRendererRecorder final : public DebugRenderer {
public:
	MOSS_OVERRIDE_NEW_DELETE

	/// Constructor
										DebugRendererRecorder(StreamOut &inStream) : mStream(inStream) { Initialize(); }

	/// Implementation of DebugRenderer interface
	virtual void						DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) override;
	virtual void						DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow) override;
	virtual Batch						CreateTriangleBatch(const Triangle *inTriangles, int inTriangleCount) override;
	virtual Batch						CreateTriangleBatch(const Vertex *inVertices, int inVertexCount, const uint32_t *inIndices, int inIndexCount) override;
	virtual void						DrawGeometry(RMat44Arg inModelMatrix, const AABB3 &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode) override;
	virtual void						DrawText3D(RVec3Arg inPosition, const string_view &inString, ColorArg inColor, float inHeight) override;

	/// Mark the end of a frame
	void								EndFrame();

	/// Control commands written into the stream
	enum class ECommand : uint8_t
	{
		CreateBatch,
		CreateBatchIndexed,
		CreateGeometry,
		EndFrame
	};

	/// Holds a single line segment
	struct LineBlob
	{
		RVec3							mFrom;
		RVec3							mTo;
		Color							mColor;
	};

	/// Holds a single triangle
	struct TriangleBlob
	{
		RVec3							mV1;
		RVec3							mV2;
		RVec3							mV3;
		Color							mColor;
		ECastShadow						mCastShadow;
	};

	/// Holds a single text entry
	struct TextBlob
	{
										TextBlob() = default;
										TextBlob(RVec3Arg inPosition, const string_view &inString, ColorArg inColor, float inHeight) : mPosition(inPosition), mString(inString), mColor(inColor), mHeight(inHeight) { }

		RVec3							mPosition;
		String							mString;
		Color							mColor;
		float							mHeight;
	};

	/// Holds a single geometry draw call
	struct GeometryBlob
	{
		RMat44							mModelMatrix;
		Color							mModelColor;
		uint32_t							mGeometryID;
		ECullMode						mCullMode;
		ECastShadow						mCastShadow;
		EDrawMode						mDrawMode;
	};

	/// All information for a single frame
	struct Frame
	{
		TArray<LineBlob>					mLines;
		TArray<TriangleBlob>				mTriangles;
		TArray<TextBlob>					mTexts;
		TArray<GeometryBlob>				mGeometries;
	};

private:
	/// Implementation specific batch object
	class BatchImpl : public RefTargetVirtual
	{
	public:
		MOSS_OVERRIDE_NEW_DELETE

										BatchImpl(uint32_t inID)		: mID(inID) {  }

		virtual void					AddRef() override			{ ++mRefCount; }
		virtual void					Release() override			{ if (--mRefCount == 0) delete this; }

		atomic<uint32_t>					mRefCount = 0;
		uint32_t							mID;
	};

	/// Lock that prevents concurrent access to the internal structures
	Mutex								mMutex;

	/// Stream that recorded data will be sent to
	StreamOut &							mStream;

	/// Next available ID
	uint32_t								mNextBatchID = 1;
	uint32_t								mNextGeometryID = 1;

	/// Cached geometries and their IDs
	TMap<GeometryRef, uint32_t>	mGeometries;

	/// Data that is being accumulated for the current frame
	Frame								mCurrentFrame;
};

class MOSS_DEBUG_RENDERER_EXPORT DebugRendererPlayback
{
public:
	/// Constructor
										DebugRendererPlayback(DebugRenderer &inRenderer) : mRenderer(inRenderer) { }

	/// Parse a stream of frames
	void								Parse(StreamIn &inStream);

	/// Get the number of parsed frames
	uint32_t							GetNumFrames() const				{ return (uint32_t)mFrames.size(); }

	/// Draw a frame
	void								DrawFrame(uint32_t inFrameNumber) const;

private:
	/// The debug renderer we're using to do the actual rendering
	DebugRenderer &						mRenderer;

	/// Mapping of ID to batch
	TMap<uint32_t, DebugRenderer::Batch> mBatches;

	/// Mapping of ID to geometry
	TMap<uint32_t, DebugRenderer::GeometryRef> mGeometries;

	/// The list of parsed frames
	using Frame = DebugRendererRecorder::Frame;
	TArray<Frame>						mFrames;
};
*/


MOSS_API Moss_DebugDrawList* Moss_RendererCreateDebugDrawList(Moss_Renderer* renderer, uint32_t capacity);
MOSS_API void Moss_RendererDestroyDebugDrawList(Moss_Renderer* renderer, Moss_DebugDrawList* list);
MOSS_API void Moss_DebugDrawListClear(Moss_DebugDrawList* list);
MOSS_API int Moss_DebugDrawLine(Moss_DebugDrawList* list, const Moss_DebugLineDesc* desc);
MOSS_API int Moss_DebugDrawBox(Moss_DebugDrawList* list, const Moss_DebugBoxDesc* desc);
MOSS_API int Moss_DebugDrawSphere(Moss_DebugDrawList* list, const Moss_DebugSphereDesc* desc);
MOSS_API int Moss_DebugDrawNavmesh(Moss_DebugDrawList* list, const Moss_DebugNavmeshDesc* desc);
MOSS_API int Moss_DebugDrawPhysicsContact(Moss_DebugDrawList* list, const Moss_DebugPhysicsContactDesc* desc);
MOSS_API void Moss_RendererDrawDebugList(Moss_Renderer* renderer, const Moss_DebugDrawList* list);

//===========================================================
// 2D Debug/Utils Rendering
//===========================================================
/*! @brief Queue a 2D debug line. @param renderer Renderer receiving the line. @param from Start point. @param to End point. @param color Line color. @param thickness Line thickness in pixels. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLine2D(Moss_Renderer* renderer, const Vec2* from, const Vec2* to, Color color, float thickness);
/*! @brief Queue connected 2D debug line segments from a point array. @param renderer Renderer receiving the lines. @param positions Points interpreted as pairs or a strip by the backend. @param color Line color. @param thickness Line thickness in pixels. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLines2D(Moss_Renderer* renderer, const TArray<Vec2>* positions, Color color, float thickness);
/*! @brief Queue a 2D debug box. @param renderer Renderer receiving the box. @param center Box center. @param size Box width and height. @param rotation Rotation in radians. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBox2D(Moss_Renderer* renderer, const Vec2* center, const Vec2* size, float rotation, Color color);
/*! @brief Queue a 2D debug circle. @param renderer Renderer receiving the circle. @param center Circle center. @param radius Circle radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCircle2D(Moss_Renderer* renderer, const Vec2* center, float radius, Color color);
/*! @brief Queue a 2D capsule/cylinder outline from a transform. @param renderer Renderer receiving the shape. @param matrix Shape transform. @param halfHeight Half cylinder height. @param radius End radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCylinder2D(Moss_Renderer* renderer, RMat44* matrix, float halfHeight, float radius, Color color);
/*! @brief Queue a 2D debug triangle outline. @param renderer Renderer receiving the triangle. @param p0 First point. @param p1 Second point. @param p2 Third point. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawTriangle2D(Moss_Renderer* renderer, const Vec2* p0, const Vec2* p1, const Vec2* p2, Color color);
/*! @brief Queue a 2D debug arrow. @param renderer Renderer receiving the arrow. @param from Tail point. @param to Tip point. @param color Line color. @param headSize Arrow head size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawArrow2D(Moss_Renderer* renderer, const Vec2* from, const Vec2* to, Color color, float headSize);
/*! @brief Queue a 2D cross marker. @param renderer Renderer receiving the marker. @param position Marker center. @param color Line color. @param size Marker size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarker2D(Moss_Renderer* renderer, const Vec2* position, Color color, float size);
/*! @brief Queue a 2D bone axis line from a transform. @param renderer Renderer receiving the bone. @param transform Bone transform. @param length Bone length. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBone2D(Moss_Renderer* renderer, RMat44* transform, float length, Color color);
/*! @brief Queue 2D coordinate axes from a transform. @param renderer Renderer receiving the axes. @param matrix Axis transform. @param size Axis length. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCoordinateSystem2D(Moss_Renderer* renderer, RMat44* matrix, float size);
/*! @brief Queue a 2D capsule outline. @param renderer Renderer receiving the capsule. @param matrix Capsule transform. @param halfHeightOfCylinder Half height of the straight section. @param radius Capsule radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCapsule2D(Moss_Renderer* renderer, RMat44* matrix, float halfHeightOfCylinder, float radius, Color color);
/*! @brief Queue a 2D convex polygon outline. @param renderer Renderer receiving the polygon. @param points Polygon points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawConvex2D(Moss_Renderer* renderer, const Vec2* points, uint32_t point_count, Color color);
/*! @brief Queue a 2D convex hull outline. @param renderer Renderer receiving the hull. @param points Hull points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawConvexHull2D(Moss_Renderer* renderer, const Vec2* points, uint32_t point_count, Color color);
/*! @brief Queue a 2D polygon outline. @param renderer Renderer receiving the polygon. @param points Polygon points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawPolygonShape2D(Moss_Renderer* renderer, const Vec2* points, uint32_t point_count, Color color);
/*! @brief Queue a 2D transform gizmo. @param renderer Renderer receiving the gizmo. @param transform Gizmo transform. @param size Axis size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawGizmo2D(Moss_Renderer* renderer, RMat44* transform, float size);

//===========================================================
// 2D Debug/Utils Batch
//===========================================================
/*! @brief Queue many 2D debug lines in one call. @param renderer Renderer receiving the lines. @param entries Line entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLineBatch2D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 2D debug boxes in one call. @param renderer Renderer receiving the boxes. @param entries Box entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBoxBatch2D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 2D debug circles in one call. @param renderer Renderer receiving the circles. @param entries Circle entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCircleBatch2D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 2D debug arrows in one call. @param renderer Renderer receiving the arrows. @param entries Arrow entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawArrowBatch2D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 2D cross markers in one call. @param renderer Renderer receiving the markers. @param entries Marker entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarkerBatch2D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);

//===========================================================
// 2D Debug/Utils Instancing
//===========================================================
/*! @brief Queue many instances of one 2D debug box. @param renderer Renderer receiving the boxes. @param size Shared box width and height (unit-scale before instance transform). @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBoxInstanced2D(Moss_Renderer* renderer, const Vec2* size, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 2D debug circle. @param renderer Renderer receiving the circles. @param radius Shared circle radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCircleInstanced2D(Moss_Renderer* renderer, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 2D debug capsule. @param renderer Renderer receiving the capsules. @param halfHeightOfCylinder Shared half height of the straight section. @param radius Shared capsule radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCapsuleInstanced2D(Moss_Renderer* renderer, float halfHeightOfCylinder, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 2D cross marker. @param renderer Renderer receiving the markers. @param size Shared marker size. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarkerInstanced2D(Moss_Renderer* renderer, float size, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 2D transform gizmo. @param renderer Renderer receiving the gizmos. @param size Shared axis size. @param instances Per-instance transform (color is ignored; axes use fixed colors). @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawGizmoInstanced2D(Moss_Renderer* renderer, float size, RMat44* transform, uint32_t count);


//===========================================================
// 3D Debug/Utils Rendering
//===========================================================
/*! @brief Queue a 3D debug line. @param renderer Renderer receiving the line. @param from Start point. @param to End point. @param color Line color. @param thickness Line thickness in pixels. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLine3D(Moss_Renderer* renderer, const Vec3* from, const Vec3* to, Color color, float thickness);
/*! @brief Queue connected 3D debug line segments from a point array. @param renderer Renderer receiving the lines. @param positions Points interpreted as pairs or a strip by the backend. @param color Line color. @param thickness Line thickness in pixels. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLines3D(Moss_Renderer* renderer, const TArray<Vec3>* positions, Color color, float thickness);
/*! @brief Queue a 3D debug box. @param renderer Renderer receiving the box. @param center Box center. @param size Box dimensions. @param rotation Optional orientation transform. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBox3D(Moss_Renderer* renderer, const Vec3* center, const Vec3* size, RMat44* rotation, Color color);
/*! @brief Queue a 3D debug sphere. @param renderer Renderer receiving the sphere. @param center Sphere center. @param radius Sphere radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawSphere3D(Moss_Renderer* renderer, const Vec3* center, float radius, Color color);
/*! @brief Queue a 3D cylinder outline. @param renderer Renderer receiving the cylinder. @param base Base center. @param top Top center. @param radius Cylinder radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCylinder3D(Moss_Renderer* renderer, const Vec3* base, const Vec3* top, float radius, Color color);
/*! @brief Queue a 3D cone outline. @param renderer Renderer receiving the cone. @param base Base center. @param tip Cone tip. @param radius Base radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCone3D(Moss_Renderer* renderer, const Vec3* base, const Vec3* tip, float radius, Color color);
/*! @brief Queue a 3D debug triangle outline. @param renderer Renderer receiving the triangle. @param p0 First point. @param p1 Second point. @param p2 Third point. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawTriangle3D(Moss_Renderer* renderer, const Vec3* p0, const Vec3* p1, const Vec3* p2, Color color);
/*! @brief Queue a 3D debug arrow. @param renderer Renderer receiving the arrow. @param from Tail point. @param to Tip point. @param color Line color. @param headSize Arrow head size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawArrow3D(Moss_Renderer* renderer, const Vec3* from, const Vec3* to, Color color, float headSize);
/*! @brief Queue a 3D cross marker. @param renderer Renderer receiving the marker. @param position Marker center. @param color Line color. @param size Marker size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarker3D(Moss_Renderer* renderer, const Vec3* position, Color color, float size);
/*! @brief Queue a 3D debug plane outline. @param renderer Renderer receiving the plane. @param center Plane center. @param normal Plane normal. @param size Plane size. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawPlane3D(Moss_Renderer* renderer, const Vec3* center, const Vec3* normal, float size, Color color);
/*! @brief Queue a 3D bone axis line from a transform. @param renderer Renderer receiving the bone. @param transform Bone transform. @param length Bone length. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBone3D(Moss_Renderer* renderer, RMat44* transform, float length, Color color);
/*! @brief Queue 3D coordinate axes from a transform. @param renderer Renderer receiving the axes. @param matrix Axis transform. @param size Axis length. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCoordinateSystem3D(Moss_Renderer* renderer, RMat44* matrix, float size);
/*! @brief Queue a 3D capsule outline. @param renderer Renderer receiving the capsule. @param matrix Capsule transform. @param halfHeightOfCylinder Half height of the straight section. @param radius Capsule radius. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCapsule3D(Moss_Renderer* renderer, RMat44* matrix, float halfHeightOfCylinder, float radius, Color color);
/*! @brief Queue a 3D convex polygon outline. @param renderer Renderer receiving the polygon. @param points Polygon points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawConvex3D(Moss_Renderer* renderer, const Vec3* points, uint32_t point_count, Color color);
/*! @brief Queue a 3D convex hull outline. @param renderer Renderer receiving the hull. @param points Hull points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawConvexHull3D(Moss_Renderer* renderer, const Vec3* points, uint32_t point_count, Color color);
/*! @brief Queue a 3D polygon outline. @param renderer Renderer receiving the polygon. @param points Polygon points. @param point_count Number of points. @param color Line color. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawPolygonShape3D(Moss_Renderer* renderer, const Vec3* points, uint32_t point_count, Color color);
/*! @brief Queue a 3D transform gizmo. @param renderer Renderer receiving the gizmo. @param transform Gizmo transform. @param size Axis size. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawGizmo3D(Moss_Renderer* renderer, RMat44* transform, float size);

//===========================================================
// 3D Debug/Utils Batch
//===========================================================
/*! @brief Queue many 3D debug lines in one call. @param renderer Renderer receiving the lines. @param entries Line entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawLineBatch3D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 3D debug boxes in one call. @param renderer Renderer receiving the boxes. @param entries Box entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBoxBatch3D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 3D debug spheres in one call. @param renderer Renderer receiving the spheres. @param entries Sphere entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawSphereBatch3D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 3D debug arrows in one call. @param renderer Renderer receiving the arrows. @param entries Arrow entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawArrowBatch3D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many 3D cross markers in one call. @param renderer Renderer receiving the markers. @param entries Marker entries. @param count Number of entries. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarkerBatch3D(Moss_Renderer* renderer, RMat44* transform, Color& Colour, uint32_t count);

//===========================================================
// 3D Debug/Utils Instancing
//===========================================================
/*! @brief Queue many instances of one 3D debug box. @param renderer Renderer receiving the boxes. @param size Shared box dimensions (unit-scale before instance transform). @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawBoxInstanced3D(Moss_Renderer* renderer, const Vec3* size, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D debug sphere. @param renderer Renderer receiving the spheres. @param radius Shared sphere radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawSphereInstanced3D(Moss_Renderer* renderer, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D capsule outline. @param renderer Renderer receiving the capsules. @param halfHeightOfCylinder Shared half height of the straight section. @param radius Shared capsule radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCapsuleInstanced3D(Moss_Renderer* renderer, float halfHeightOfCylinder, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D cylinder outline (axis along local Y). @param renderer Renderer receiving the cylinders. @param halfHeight Shared half height. @param radius Shared radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawCylinderInstanced3D(Moss_Renderer* renderer, float halfHeight, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D cone outline (axis along local Y, tip at +Y). @param renderer Renderer receiving the cones. @param height Shared cone height. @param radius Shared base radius. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawConeInstanced3D(Moss_Renderer* renderer, float height, float radius, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D cross marker. @param renderer Renderer receiving the markers. @param size Shared marker size. @param instances Per-instance transform and color. @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawMarkerInstanced3D(Moss_Renderer* renderer, float size, RMat44* transform, Color& Colour, uint32_t count);
/*! @brief Queue many instances of one 3D transform gizmo. @param renderer Renderer receiving the gizmos. @param size Shared axis size. @param instances Per-instance transform (color is ignored; axes use fixed colors). @param count Number of instances. @ingroup Renderer Debug/Utils. */
MOSS_API void Moss_RendererDrawGizmoInstanced3D(Moss_Renderer* renderer, float size, RMat44* transform, uint32_t count);

//MOSS_API void Moss_RendererDrawHeightfield3D();

MOSS_API void Moss_RendererDrawFilledTriangle3D(Moss_Renderer* renderer, const Vec3* p0, const Vec3* p1, const Vec3* p2, Color color);
// Or even better, a batched mesh/triangle drawer for Recast's vertex buffers:
MOSS_API void Moss_RendererDrawTriangleBatch3D(Moss_Renderer* renderer, const Vec3* vertices, const Color* colors, uint32_t vertex_count, bool filled);

MOSS_API void Moss_RendererSetDebugDepthTest(Moss_Renderer* renderer, bool enabled);

#endif

//===========================================================
// Record
//===========================================================
struct Moss_RendererRecorder;
class StreamIn;
//===========================================================
// Playback
//===========================================================
struct Moss_RendererPlayback;
Moss_RendererPlayback* Moss_RendererPlaybackCreate();
void Moss_RendererPlaybackDestory(Moss_RendererPlayback& playback);
void RendererPlaybackParse(Moss_RendererPlayback& playback, StreamIn &inStream);
uint32_t RendererPlaybackGetNumFrames(Moss_RendererPlayback& playback);
void DrawFrame(Moss_RendererPlayback& playback);


// GPU APIs / Tools
#if defined(MOSS_GRAPHICS_OPENGL) || defined(MOSS_GRAPHICS_OPENGLES)
#endif // MOSS_GRAPHICS_OPENGL || MOSS_GRAPHICS_OPENGLES

#if defined(MOSS_GRAPHICS_VULKAN)
struct BufferVK;
struct ConstantBufferVK;

MOSS_API VkDevice                       Moss_VulkanGetDevice(Moss_Renderer* renderer);
MOSS_API VkDescriptorPool               Moss_VulkanGetDescriptorPool(Moss_Renderer* renderer);
MOSS_API VkDescriptorSetLayout          Moss_VulkanGetDescriptorSetLayoutTexture(Moss_Renderer* renderer);
MOSS_API VkSampler                      Moss_VulkanGetTextureSamplerRepeat(Moss_Renderer* renderer);
MOSS_API VkSampler                      Moss_VulkanGetTextureSamplerShadow(Moss_Renderer* renderer);
MOSS_API VkRenderPass                   Moss_VulkanGetRenderPassShadow(Moss_Renderer* renderer);
MOSS_API VkRenderPass                   Moss_VulkanGetRenderPass(Moss_Renderer* renderer);
MOSS_API VkPipelineLayout               Moss_VulkanGetPipelineLayout(Moss_Renderer* renderer);
MOSS_API VkCommandBuffer                Moss_VulkanGetCommandBuffer(Moss_Renderer* renderer);
MOSS_API VkCommandBuffer                Moss_VulkanStartTempCommandBuffer(Moss_Renderer* renderer);
MOSS_API void                           Moss_VulkanEndTempCommandBuffer(Moss_Renderer* renderer, VkCommandBuffer command_buffer);
MOSS_API void                           Moss_VulkanAllocateMemory(Moss_Renderer* renderer, VkDeviceSize size, uint32_t memory_type_bits, VkMemoryPropertyFlags properties, VkDeviceMemory* out_memory);
MOSS_API void                           Moss_VulkanFreeMemory(Moss_Renderer* renderer, VkDeviceMemory memory, VkDeviceSize size);
MOSS_API void                           Moss_VulkanCreateBuffer(Moss_Renderer* renderer, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags properties, BufferVK* out_buffer);
MOSS_API void                           Moss_VulkanCopyBuffer(Moss_Renderer* renderer, VkBuffer src, VkBuffer dst, VkDeviceSize size);
MOSS_API void                           Moss_VulkanCreateDeviceLocalBuffer(Moss_Renderer* renderer, const void* data, VkDeviceSize size, VkBufferUsageFlags usage, BufferVK* out_buffer);
MOSS_API void                           Moss_VulkanFreeBuffer(Moss_Renderer* renderer, BufferVK* buffer);
MOSS_API ConstantBufferVK*              Moss_VulkanCreateConstantBuffer(Moss_Renderer* renderer, VkDeviceSize buffer_size);
MOSS_API void                           Moss_VulkanCreateImage(Moss_Renderer* renderer, uint32_t width, uint32_t height, VkFormat format, VkImageTiling tiling, VkImageUsageFlags usage, VkMemoryPropertyFlags properties, VkImage* out_image, VkDeviceMemory* out_memory);
MOSS_API void                           Moss_VulkanDestroyImage(Moss_Renderer* renderer, VkImage image, VkDeviceMemory memory);
MOSS_API VkImageView                    Moss_VulkanCreateImageView(Moss_Renderer* renderer, VkImage image, VkFormat format, VkImageAspectFlags aspect_flags);
MOSS_API VkFormat                       Moss_VulkanFindDepthFormat(Moss_Renderer* renderer);

MOSS_API void Moss_Vulkan_EncodeSPIRV(const char* path);
MOSS_API void Moss_Vulkan_DecodeSPIRV(const char* path);
#endif // MOSS_GRAPHICS_VULKAN

#if defined(MOSS_GRAPHICS_DIRECTX)
struct ID3D12Device;
struct ID3D12RootSignature;
struct ID3D12GraphicsCommandList;
struct CommandQueueDX12;
struct DescriptorHeapDX12;

MOSS_API ID3D12Device*                  Moss_DX12GetDevice(Moss_Renderer* renderer);
MOSS_API ID3D12RootSignature*           Moss_DX12GetRootSignature(Moss_Renderer* renderer);
MOSS_API ID3D12GraphicsCommandList*     Moss_DX12GetCommandList(Moss_Renderer* renderer);
MOSS_API CommandQueueDX12*              Moss_DX12GetUploadQueue(Moss_Renderer* renderer);
MOSS_API DescriptorHeapDX12*            Moss_DX12GetDSVHeap(Moss_Renderer* renderer);
MOSS_API DescriptorHeapDX12*            Moss_DX12GetSRVHeap(Moss_Renderer* renderer);

MOSS_API bool Moss_DX_CompileHLSL(const char* inputPath, const char* outputPath, const char* entryPoint, const char* target);
MOSS_API void Moss_DX_EnableDebugLayer(bool enable); /* Debug */
MOSS_API uint32_t Moss_DX_GetShaderModel(void);      /* Info */
#endif // MOSS_GRAPHICS_DIRECTX

#if defined(MOSS_GRAPHICS_METAL)
class MTKView;

MOSS_API MTKView*                       Moss_MetalGetView(Moss_Renderer* renderer);
MOSS_API void*                          Moss_MetalGetDevice(Moss_Renderer* renderer);
MOSS_API void*                          Moss_MetalGetRenderEncoder(Moss_Renderer* renderer);
MOSS_API bool Moss_Metal_CompileMSL(const char* inputPath, const char* outputPath); /* Shader tools */
MOSS_API bool Moss_Metal_SupportsFamily(uint32_t family); /* Capabilities */
#endif // MOSS_GRAPHICS_METAL

//MOSS_API bool Moss_FrustumContainsAABB(const Frustum* frustum, const Float3* aabb_min, const Float3* aabb_max);

#endif // MOSS_GRAPHICS_H

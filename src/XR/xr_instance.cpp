#include "xr_intern.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <new>
#include <string>
#include <vector>

MossXR_Runtime g_XR{};

namespace {

bool HasExtension(const std::vector<XrExtensionProperties>& extensions,
                  const char* extensionName) {
    if (!extensionName) {
        return false;
    }

    for (const XrExtensionProperties& extension : extensions) {
        if (std::strcmp(extension.extensionName, extensionName) == 0) {
            return true;
        }
    }
    return false;
}

bool HasLayer(const std::vector<XrApiLayerProperties>& layers,
              const char* layerName) {
    if (!layerName) {
        return false;
    }

    for (const XrApiLayerProperties& layer : layers) {
        if (std::strcmp(layer.layerName, layerName) == 0) {
            return true;
        }
    }
    return false;
}

bool EnumerateExtensions(std::vector<XrExtensionProperties>* outExtensions) {
    if (!outExtensions) {
        return false;
    }

    uint32_t count = 0;
    XrResult result = xrEnumerateInstanceExtensionProperties(
        nullptr, 0, &count, nullptr);
    if (XR_FAILED(result)) {
        return false;
    }

    outExtensions->assign(count, XrExtensionProperties{XR_TYPE_EXTENSION_PROPERTIES});
    if (count == 0) {
        return true;
    }

    result = xrEnumerateInstanceExtensionProperties(
        nullptr, count, &count, outExtensions->data());
    if (XR_FAILED(result)) {
        outExtensions->clear();
        return false;
    }

    outExtensions->resize(count);
    return true;
}

bool EnumerateLayers(std::vector<XrApiLayerProperties>* outLayers) {
    if (!outLayers) {
        return false;
    }

    uint32_t count = 0;
    XrResult result = xrEnumerateApiLayerProperties(0, &count, nullptr);
    if (XR_FAILED(result)) {
        return false;
    }

    outLayers->assign(count, XrApiLayerProperties{XR_TYPE_API_LAYER_PROPERTIES});
    if (count == 0) {
        return true;
    }

    result = xrEnumerateApiLayerProperties(count, &count, outLayers->data());
    if (XR_FAILED(result)) {
        outLayers->clear();
        return false;
    }

    outLayers->resize(count);
    return true;
}

XrBool32 XRAPI_CALL DebugMessageCallback(
    XrDebugUtilsMessageSeverityFlagsEXT severity,
    XrDebugUtilsMessageTypeFlagsEXT /*types*/,
    const XrDebugUtilsMessengerCallbackDataEXT* callbackData,
    void* /*userData*/) {
    const char* severityText = "INFO";
    if ((severity & XR_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0) {
        severityText = "ERROR";
    } else if ((severity & XR_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) != 0) {
        severityText = "WARNING";
    } else if ((severity & XR_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT) != 0) {
        severityText = "VERBOSE";
    }

    std::fprintf(stderr, "[Moss][OpenXR][%s] %s\n",
                 severityText,
                 callbackData && callbackData->message ? callbackData->message : "(no message)");
    return XR_FALSE;
}

void LoadInstanceFunctions(MossXR_Context* context) {
    if (!context || context->instance == XR_NULL_HANDLE) {
        return;
    }

    if (context->debugUtilsExtensionEnabled) {
        xrGetInstanceProcAddr(
            context->instance,
            "xrCreateDebugUtilsMessengerEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->createDebugMessenger));
        xrGetInstanceProcAddr(
            context->instance,
            "xrDestroyDebugUtilsMessengerEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->destroyDebugMessenger));
        xrGetInstanceProcAddr(
            context->instance,
            "xrSessionBeginDebugUtilsLabelRegionEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->beginDebugLabel));
        xrGetInstanceProcAddr(
            context->instance,
            "xrSessionEndDebugUtilsLabelRegionEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->endDebugLabel));

        if (context->createDebugMessenger) {
            XrDebugUtilsMessengerCreateInfoEXT createInfo{
                XR_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
            createInfo.messageSeverities =
                XR_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                XR_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            createInfo.messageTypes =
                XR_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                XR_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                XR_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
            createInfo.userCallback = DebugMessageCallback;

            context->createDebugMessenger(
                context->instance, &createInfo, &context->debugMessenger);
        }
    }

    if (context->handTrackingExtensionEnabled) {
        xrGetInstanceProcAddr(
            context->instance,
            "xrCreateHandTrackerEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->createHandTracker));
        xrGetInstanceProcAddr(
            context->instance,
            "xrDestroyHandTrackerEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->destroyHandTracker));
        xrGetInstanceProcAddr(
            context->instance,
            "xrLocateHandJointsEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&context->locateHandJoints));
    }
}

bool SelectViewConfiguration(MossXR_Context* context) {
    uint32_t count = 0;
    XrResult result = xrEnumerateViewConfigurations(
        context->instance, context->systemId, 0, &count, nullptr);
    if (XR_FAILED(result) || count == 0) {
        return false;
    }

    std::vector<XrViewConfigurationType> configurations(count);
    result = xrEnumerateViewConfigurations(
        context->instance, context->systemId, count, &count,
        configurations.data());
    if (XR_FAILED(result)) {
        return false;
    }

    const auto stereo = std::find(
        configurations.begin(), configurations.end(),
        XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO);
    if (stereo != configurations.end()) {
        context->viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        context->capabilities.viewType = MossXR_ViewType::Stereo;
    } else {
        const auto mono = std::find(
            configurations.begin(), configurations.end(),
            XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO);
        if (mono == configurations.end()) {
            return false;
        }
        context->viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO;
        context->capabilities.viewType = MossXR_ViewType::Mono;
    }

    count = 0;
    result = xrEnumerateViewConfigurationViews(
        context->instance, context->systemId,
        context->viewConfigurationType, 0, &count, nullptr);
    if (XR_FAILED(result) || count == 0) {
        return false;
    }

    std::vector<XrViewConfigurationView> views(
        count, XrViewConfigurationView{XR_TYPE_VIEW_CONFIGURATION_VIEW});
    result = xrEnumerateViewConfigurationViews(
        context->instance, context->systemId,
        context->viewConfigurationType, count, &count, views.data());
    if (XR_FAILED(result)) {
        return false;
    }

    context->viewCount = count;
    context->capabilities.viewCount = count;
    return true;
}

} // namespace

bool Moss_XR_Initialize(Moss_Renderer* renderer) {
    if (g_XR.context) {
        return true;
    }

    MossXR_Context* context = new (std::nothrow) MossXR_Context();
    if (!context) {
        return false;
    }
    context->renderer = renderer;

    std::vector<XrExtensionProperties> availableExtensions;
    if (!EnumerateExtensions(&availableExtensions)) {
        delete context;
        return false;
    }

    std::vector<const char*> enabledExtensions;
    const auto enableExtension = [&](const char* name) {
        if (HasExtension(availableExtensions, name)) {
            enabledExtensions.push_back(name);
            return true;
        }
        return false;
    };

    context->headlessExtensionEnabled =
        enableExtension(XR_MND_HEADLESS_EXTENSION_NAME);
    context->handTrackingExtensionEnabled =
        enableExtension(XR_EXT_HAND_TRACKING_EXTENSION_NAME);
    context->debugUtilsExtensionEnabled =
        enableExtension(XR_EXT_DEBUG_UTILS_EXTENSION_NAME);

    std::vector<XrApiLayerProperties> availableLayers;
    EnumerateLayers(&availableLayers);
    std::vector<const char*> enabledLayers;
    constexpr const char* validationLayer = "XR_APILAYER_LUNARG_core_validation";
    if (HasLayer(availableLayers, validationLayer)) {
        enabledLayers.push_back(validationLayer);
        context->validationLayerEnabled = true;
    }

    XrInstanceCreateInfo createInfo{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName,
                 "Moss Engine", XR_MAX_APPLICATION_NAME_SIZE - 1);
    std::strncpy(createInfo.applicationInfo.engineName,
                 "Moss", XR_MAX_ENGINE_NAME_SIZE - 1);
    createInfo.applicationInfo.applicationVersion = 1;
    createInfo.applicationInfo.engineVersion = 1;
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.empty()
        ? nullptr : enabledExtensions.data();
    createInfo.enabledApiLayerCount = static_cast<uint32_t>(enabledLayers.size());
    createInfo.enabledApiLayerNames = enabledLayers.empty()
        ? nullptr : enabledLayers.data();

    XrResult result = xrCreateInstance(&createInfo, &context->instance);
    if (XR_FAILED(result)) {
        delete context;
        return false;
    }

    XrSystemGetInfo systemInfo{XR_TYPE_SYSTEM_GET_INFO};
    systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    result = xrGetSystem(context->instance, &systemInfo, &context->systemId);
    if (XR_FAILED(result)) {
        xrDestroyInstance(context->instance);
        delete context;
        return false;
    }

    LoadInstanceFunctions(context);

    if (context->handTrackingExtensionEnabled) {
        XrSystemHandTrackingPropertiesEXT handProperties{
            XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
        XrSystemProperties systemProperties{XR_TYPE_SYSTEM_PROPERTIES};
        systemProperties.next = &handProperties;
        if (XR_SUCCEEDED(xrGetSystemProperties(
                context->instance, context->systemId, &systemProperties))) {
            context->handTrackingSupported =
                handProperties.supportsHandTracking == XR_TRUE &&
                context->createHandTracker && context->destroyHandTracker &&
                context->locateHandJoints;
        }
    }

    context->capabilities.handTracking = context->handTrackingSupported;
    // These capabilities remain false until their runtime-specific backends
    // are implemented and enabled by Moss.
    context->capabilities.eyeTracking = false;
    context->capabilities.bodyTracking = false;
    context->capabilities.faceTracking = false;
    context->capabilities.passthrough = false;
    context->capabilities.anchors = false;
    context->capabilities.depthLayers = false;

    if (!SelectViewConfiguration(context)) {
        if (context->debugMessenger != XR_NULL_HANDLE && context->destroyDebugMessenger) {
            context->destroyDebugMessenger(context->debugMessenger);
        }
        xrDestroyInstance(context->instance);
        delete context;
        return false;
    }

    g_XR.context = context;
    return true;
}

void Moss_XR_Shutdown(void) {
    if (g_XR.session) {
        Moss_XR_DestroySession(g_XR.session);
    }

    for (MossXR_HandModifier* hand : {g_XR.leftHand, g_XR.rightHand}) {
        if (hand) {
            Moss_XR_DestroyHand(hand);
        }
    }

    while (!g_XR.actionSets.empty()) {
        MossXR_ActionSet* set = g_XR.actionSets.back();
        Moss_XR_DestroyActionSet(set);
    }

    if (g_XR.context) {
        MossXR_Context* context = g_XR.context;
        if (context->debugMessenger != XR_NULL_HANDLE && context->destroyDebugMessenger) {
            context->destroyDebugMessenger(context->debugMessenger);
        }
        if (context->instance != XR_NULL_HANDLE) {
            xrDestroyInstance(context->instance);
        }
        delete context;
        g_XR.context = nullptr;
    }
}

const MossXR_Capabilities* Moss_XR_GetCapabilities(void) {
    return g_XR.context ? &g_XR.context->capabilities : nullptr;
}

bool Moss_XR_EnableValidationLayers(void) {
    // OpenXR API layers must be enabled during xrCreateInstance. This function
    // reports whether the validation layer was enabled at initialization.
    return g_XR.context && g_XR.context->validationLayerEnabled;
}

bool Moss_XR_EnablePassthrough(bool /*enable*/) {
    return false;
}

bool Moss_XR_EnableFoveatedRendering(bool /*enable*/) {
    return false;
}

void Moss_XR_BeginDebugLabel(const char* label) {
    if (!label || !g_XR.context || !g_XR.session ||
        !g_XR.context->beginDebugLabel) {
        return;
    }

    XrDebugUtilsLabelEXT labelInfo{XR_TYPE_DEBUG_UTILS_LABEL_EXT};
    labelInfo.labelName = label;
    g_XR.context->beginDebugLabel(g_XR.session->session, &labelInfo);
}

void Moss_XR_EndDebugLabel(void) {
    if (g_XR.context && g_XR.session && g_XR.context->endDebugLabel) {
        g_XR.context->endDebugLabel(g_XR.session->session);
    }
}

const char* Moss_XR_GetBackendName(void) {
    return g_XR.context ? "OpenXR" : nullptr;
}

uint32_t Moss_XR_GetBackendVersion(void) {
    const XrVersion version = XR_CURRENT_API_VERSION;
    return XR_VERSION_MAJOR(version) * 10000u +
           XR_VERSION_MINOR(version) * 100u +
           XR_VERSION_PATCH(version);
}

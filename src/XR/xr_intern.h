#pragma once

#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <Moss/Moss_XR.h>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct MossXR_Context {
    Moss_Renderer* renderer = nullptr;
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;

    XrViewConfigurationType viewConfigurationType =
        XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    uint32_t viewCount = 0;

    bool headlessExtensionEnabled = false;
    bool handTrackingExtensionEnabled = false;
    bool handTrackingSupported = false;
    bool debugUtilsExtensionEnabled = false;
    bool validationLayerEnabled = false;

    XrDebugUtilsMessengerEXT debugMessenger = XR_NULL_HANDLE;
    PFN_xrCreateDebugUtilsMessengerEXT createDebugMessenger = nullptr;
    PFN_xrDestroyDebugUtilsMessengerEXT destroyDebugMessenger = nullptr;
    PFN_xrSessionBeginDebugUtilsLabelRegionEXT beginDebugLabel = nullptr;
    PFN_xrSessionEndDebugUtilsLabelRegionEXT endDebugLabel = nullptr;

    PFN_xrCreateHandTrackerEXT createHandTracker = nullptr;
    PFN_xrDestroyHandTrackerEXT destroyHandTracker = nullptr;
    PFN_xrLocateHandJointsEXT locateHandJoints = nullptr;

    MossXR_Capabilities capabilities{};
};

struct MossXR_Action {
    XrAction action = XR_NULL_HANDLE;
    XrSpace poseSpace = XR_NULL_HANDLE;
    MossXR_ActionType type = MossXR_ActionType::Boolean;
};

struct MossXR_ActionSet {
    XrActionSet actionSet = XR_NULL_HANDLE;
    std::unordered_map<std::string, MossXR_Action*> actions;
};

struct MossXR_Session {
    XrSession session = XR_NULL_HANDLE;
    XrSpace appSpace = XR_NULL_HANDLE;
    XrSpace localSpace = XR_NULL_HANDLE;
    XrSpace viewSpace = XR_NULL_HANDLE;

    XrFrameState frameState{XR_TYPE_FRAME_STATE};
    XrSessionState xrState = XR_SESSION_STATE_UNKNOWN;
    MossXR_SessionState mossState = MossXR_SessionState::Unknown;
    XrEnvironmentBlendMode environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;

    bool running = false;
    bool frameBegun = false;
    bool actionSetsAttached = false;
    std::vector<MossXR_ActionSet*> attachedActionSets;
};

struct MossXR_HandModifier {
    bool supported = false;
    bool active = false;
    MossXR_Handedness handedness = MossXR_Handedness::Left;
    XrHandEXT hand = XR_HAND_LEFT_EXT;
    XrHandTrackerEXT tracker = XR_NULL_HANDLE;
    XrHandJointLocationEXT joints[XR_HAND_JOINT_COUNT_EXT]{};
};

struct MossXR_BodyModifier {
    bool supported = false;
};

struct MossXR_FaceModifier {
    bool supported = false;
};

struct MossXR_Runtime {
    MossXR_Context* context = nullptr;
    MossXR_Session* session = nullptr;

    std::vector<MossXR_ActionSet*> actionSets;
    MossXR_HandModifier* leftHand = nullptr;
    MossXR_HandModifier* rightHand = nullptr;
};

extern MossXR_Runtime g_XR;

inline XrPosef MossXR_ToXrPose(const MossXR_Pose& pose) {
    XrPosef result{};
    result.position.x = pose.position.GetX();
    result.position.y = pose.position.GetY();
    result.position.z = pose.position.GetZ();
    result.orientation.x = pose.orientation.GetX();
    result.orientation.y = pose.orientation.GetY();
    result.orientation.z = pose.orientation.GetZ();
    result.orientation.w = pose.orientation.GetW();
    return result;
}

inline void MossXR_FromXrPose(const XrPosef& source, MossXR_Pose* destination) {
    if (!destination) {
        return;
    }

    destination->position = Vec3(
        source.position.x,
        source.position.y,
        source.position.z
    );
    destination->orientation = Quat(
        source.orientation.x,
        source.orientation.y,
        source.orientation.z,
        source.orientation.w
    );
}

inline bool MossXR_IsValidPose(const XrSpaceLocation& location) {
    const XrSpaceLocationFlags required =
        XR_SPACE_LOCATION_POSITION_VALID_BIT |
        XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
    return (location.locationFlags & required) == required;
}

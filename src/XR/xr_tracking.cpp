#include "xr_intern.h"

#include <new>

namespace {

bool LocateHand(MossXR_HandModifier* hand, MossXR_Session* session) {
    if (!hand || !session || !session->running || !hand->supported ||
        hand->tracker == XR_NULL_HANDLE || !g_XR.context ||
        !g_XR.context->locateHandJoints) {
        return false;
    }

    XrHandJointsLocateInfoEXT locateInfo{
        XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    locateInfo.baseSpace = session->appSpace;
    locateInfo.time = session->frameState.predictedDisplayTime;

    XrHandJointLocationsEXT locations{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = XR_HAND_JOINT_COUNT_EXT;
    locations.jointLocations = hand->joints;

    const XrResult result = g_XR.context->locateHandJoints(
        hand->tracker, &locateInfo, &locations);
    hand->active = XR_SUCCEEDED(result) && locations.isActive == XR_TRUE;
    return hand->active;
}

MossXR_HandModifier* CreateHandForSide(MossXR_Handedness handedness) {
    if (!g_XR.context || !g_XR.session ||
        !g_XR.context->handTrackingSupported ||
        !g_XR.context->createHandTracker) {
        return nullptr;
    }

    MossXR_HandModifier*& slot =
        handedness == MossXR_Handedness::Left ? g_XR.leftHand : g_XR.rightHand;
    if (slot) {
        return slot;
    }

    MossXR_HandModifier* hand = new (std::nothrow) MossXR_HandModifier();
    if (!hand) {
        return nullptr;
    }

    hand->handedness = handedness;
    hand->hand = handedness == MossXR_Handedness::Left
        ? XR_HAND_LEFT_EXT : XR_HAND_RIGHT_EXT;

    XrHandTrackerCreateInfoEXT createInfo{
        XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    createInfo.hand = hand->hand;
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

    if (XR_FAILED(g_XR.context->createHandTracker(
            g_XR.session->session, &createInfo, &hand->tracker))) {
        delete hand;
        return nullptr;
    }

    hand->supported = true;
    slot = hand;
    return hand;
}

} // namespace

MossXR_HandModifier* Moss_XR_CreateHand(void) {
    return CreateHandForSide(MossXR_Handedness::Left);
}

MossXR_HandModifier* Moss_XR_CreateHandForSide(MossXR_Handedness handedness) {
    if (handedness != MossXR_Handedness::Left &&
        handedness != MossXR_Handedness::Right) {
        return nullptr;
    }
    return CreateHandForSide(handedness);
}

void Moss_XR_DestroyHand(MossXR_HandModifier* hand) {
    if (!hand) {
        return;
    }

    if (hand->tracker != XR_NULL_HANDLE && g_XR.context &&
        g_XR.context->destroyHandTracker) {
        g_XR.context->destroyHandTracker(hand->tracker);
    }

    if (g_XR.leftHand == hand) {
        g_XR.leftHand = nullptr;
    }
    if (g_XR.rightHand == hand) {
        g_XR.rightHand = nullptr;
    }
    delete hand;
}

bool Moss_XR_GetHandJointPose(
    MossXR_HandModifier* hand,
    XRHandJoint joint,
    MossXR_Pose* outPose) {
    if (!hand || !hand->active || !outPose) {
        return false;
    }

    const uint32_t publicJointIndex = static_cast<uint32_t>(joint);
    if (publicJointIndex >= static_cast<uint32_t>(XRHandJoint::XR_HAND_JOINT_COUNT)) {
        return false;
    }

    // Moss's public joint enum starts with wrist. OpenXR's array starts with
    // palm, so public index N maps to OpenXR index N + 1.
    const uint32_t xrJointIndex = publicJointIndex + 1u;
    if (xrJointIndex >= XR_HAND_JOINT_COUNT_EXT) {
        return false;
    }

    const XrHandJointLocationEXT& location = hand->joints[xrJointIndex];
    if ((location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) == 0 ||
        (location.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) == 0) {
        return false;
    }

    MossXR_FromXrPose(location.pose, outPose);
    return true;
}

bool Moss_XR_GetHandPose(
    MossXR_HandModifier* hand,
    MossXR_Pose* outPose) {
    if (!hand || !hand->active || !outPose) {
        return false;
    }

    // OpenXR joint zero is the palm.
    const XrHandJointLocationEXT& palm = hand->joints[0];
    if ((palm.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) == 0 ||
        (palm.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) == 0) {
        return false;
    }

    MossXR_FromXrPose(palm.pose, outPose);
    return true;
}

void Moss_XR_UpdateHandTracking(MossXR_Session* session) {
    if (!session) {
        return;
    }
    if (g_XR.leftHand) {
        LocateHand(g_XR.leftHand, session);
    }
    if (g_XR.rightHand) {
        LocateHand(g_XR.rightHand, session);
    }
}

MossXR_BodyModifier* Moss_XR_CreateBody(void) {
    // Body tracking is not enabled yet. The original implementation mixed
    // incompatible HTC and Meta extension structures and called non-existent
    // extension functions. Return nullptr until a supported backend is added.
    return nullptr;
}

bool Moss_XR_GetBodyJointPose(
    MossXR_BodyModifier* /*body*/,
    XRBodyJoint /*joint*/,
    MossXR_Pose* /*outPose*/) {
    return false;
}

void Moss_XR_DestroyBody(MossXR_BodyModifier* body) {
    delete body;
}

MossXR_FaceModifier* Moss_XR_CreateFace(void) {
    // No face-tracking extension backend is implemented yet.
    return nullptr;
}

void Moss_XR_DestroyFace(MossXR_FaceModifier* face) {
    delete face;
}

void Moss_XR_UpdateBodyTracking(MossXR_Session* /*session*/) {
    // Body tracking is intentionally inactive until a runtime-specific backend
    // is implemented and enabled.
}

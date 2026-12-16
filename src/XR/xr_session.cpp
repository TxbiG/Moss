#include "xr_intern.h"

#include <algorithm>
#include <cmath>
#include <new>
#include <vector>

namespace {

MossXR_SessionState ToMossSessionState(XrSessionState state) {
    switch (state) {
        case XR_SESSION_STATE_READY: return MossXR_SessionState::Ready;
        case XR_SESSION_STATE_SYNCHRONIZED: return MossXR_SessionState::Synchronized;
        case XR_SESSION_STATE_VISIBLE: return MossXR_SessionState::Visible;
        case XR_SESSION_STATE_FOCUSED: return MossXR_SessionState::Focused;
        case XR_SESSION_STATE_STOPPING: return MossXR_SessionState::Stopping;
        case XR_SESSION_STATE_EXITING: return MossXR_SessionState::Exiting;
        case XR_SESSION_STATE_LOSS_PENDING: return MossXR_SessionState::LossPending;
        default: return MossXR_SessionState::Unknown;
    }
}

Mat44 CreateOpenXRProjection(const XrFovf& fov, float nearZ, float farZ) {
    const float left = std::tan(fov.angleLeft);
    const float right = std::tan(fov.angleRight);
    const float down = std::tan(fov.angleDown);
    const float up = std::tan(fov.angleUp);
    const float width = right - left;
    const float height = up - down;

    Mat44 projection = Mat44::Zero();
    if (std::fabs(width) < 1.0e-6f || std::fabs(height) < 1.0e-6f) {
        return Mat44::Identity();
    }

    // Right-handed, -Z-forward projection with a [0, 1] depth range.
    projection(0, 0) = 2.0f / width;
    projection(1, 1) = 2.0f / height;
    projection(2, 0) = (right + left) / width;
    projection(2, 1) = (up + down) / height;
    projection(2, 2) = -farZ / (farZ - nearZ);
    projection(2, 3) = -1.0f;
    projection(3, 2) = -(farZ * nearZ) / (farZ - nearZ);
    return projection;
}

} // namespace

MossXR_Session* Moss_XR_CreateSession(void) {
    if (!g_XR.context || g_XR.session) {
        return nullptr;
    }

    // Moss's public renderer abstraction does not currently expose the native
    // graphics binding handles required by OpenXR. We support headless XR
    // sessions (tracking/input) when the runtime advertises XR_MND_headless.
    // A rendered VR session needs a renderer-specific graphics-binding bridge.
    if (!g_XR.context->headlessExtensionEnabled) {
        return nullptr;
    }

    MossXR_Session* session = new (std::nothrow) MossXR_Session();
    if (!session) {
        return nullptr;
    }

    XrSessionCreateInfo createInfo{XR_TYPE_SESSION_CREATE_INFO};
    createInfo.systemId = g_XR.context->systemId;

    XrResult result = xrCreateSession(
        g_XR.context->instance, &createInfo, &session->session);
    if (XR_FAILED(result)) {
        delete session;
        return nullptr;
    }

    uint32_t referenceSpaceCount = 0;
    result = xrEnumerateReferenceSpaces(
        session->session, 0, &referenceSpaceCount, nullptr);
    if (XR_FAILED(result) || referenceSpaceCount == 0) {
        xrDestroySession(session->session);
        delete session;
        return nullptr;
    }

    std::vector<XrReferenceSpaceType> referenceSpaces(referenceSpaceCount);
    result = xrEnumerateReferenceSpaces(
        session->session, referenceSpaceCount, &referenceSpaceCount,
        referenceSpaces.data());
    if (XR_FAILED(result)) {
        xrDestroySession(session->session);
        delete session;
        return nullptr;
    }

    const bool hasLocal = std::find(
        referenceSpaces.begin(), referenceSpaces.end(),
        XR_REFERENCE_SPACE_TYPE_LOCAL) != referenceSpaces.end();
    const bool hasStage = std::find(
        referenceSpaces.begin(), referenceSpaces.end(),
        XR_REFERENCE_SPACE_TYPE_STAGE) != referenceSpaces.end();
    const bool hasView = std::find(
        referenceSpaces.begin(), referenceSpaces.end(),
        XR_REFERENCE_SPACE_TYPE_VIEW) != referenceSpaces.end();

    if (!hasLocal) {
        xrDestroySession(session->session);
        delete session;
        return nullptr;
    }

    XrReferenceSpaceCreateInfo spaceInfo{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;
    result = xrCreateReferenceSpace(
        session->session, &spaceInfo, &session->localSpace);
    if (XR_FAILED(result)) {
        xrDestroySession(session->session);
        delete session;
        return nullptr;
    }

    session->appSpace = session->localSpace;
    if (hasStage) {
        XrSpace stageSpace = XR_NULL_HANDLE;
        spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
        if (XR_SUCCEEDED(xrCreateReferenceSpace(
                session->session, &spaceInfo, &stageSpace))) {
            // The app space is owned separately so both spaces can be destroyed.
            session->appSpace = stageSpace;
        }
    }

    if (hasView) {
        spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
        xrCreateReferenceSpace(session->session, &spaceInfo, &session->viewSpace);
    }

    g_XR.session = session;
    return session;
}

void Moss_XR_DestroySession(MossXR_Session* session) {
    if (!session) {
        return;
    }

    // Hand trackers and action spaces are session-owned. Destroy them before
    // destroying the OpenXR session; the action sets themselves may outlive it.
    if (g_XR.session == session) {
        if (g_XR.leftHand) {
            Moss_XR_DestroyHand(g_XR.leftHand);
        }
        if (g_XR.rightHand) {
            Moss_XR_DestroyHand(g_XR.rightHand);
        }
        for (MossXR_ActionSet* set : g_XR.actionSets) {
            if (!set) {
                continue;
            }
            for (auto& entry : set->actions) {
                MossXR_Action* action = entry.second;
                if (action && action->poseSpace != XR_NULL_HANDLE) {
                    xrDestroySpace(action->poseSpace);
                    action->poseSpace = XR_NULL_HANDLE;
                }
            }
        }
    }

    if (session->running) {
        xrEndSession(session->session);
        session->running = false;
    }

    if (session->viewSpace != XR_NULL_HANDLE) {
        xrDestroySpace(session->viewSpace);
    }
    if (session->appSpace != XR_NULL_HANDLE &&
        session->appSpace != session->localSpace) {
        xrDestroySpace(session->appSpace);
    }
    if (session->localSpace != XR_NULL_HANDLE) {
        xrDestroySpace(session->localSpace);
    }
    if (session->session != XR_NULL_HANDLE) {
        xrDestroySession(session->session);
    }

    if (g_XR.session == session) {
        g_XR.session = nullptr;
    }
    delete session;
}

bool Moss_XR_BeginFrame(MossXR_Session* session) {
    if (!session || !session->running || session->frameBegun) {
        return false;
    }

    XrFrameWaitInfo waitInfo{XR_TYPE_FRAME_WAIT_INFO};
    XrResult result = xrWaitFrame(
        session->session, &waitInfo, &session->frameState);
    if (XR_FAILED(result)) {
        return false;
    }

    XrFrameBeginInfo beginInfo{XR_TYPE_FRAME_BEGIN_INFO};
    result = xrBeginFrame(session->session, &beginInfo);
    if (XR_FAILED(result)) {
        return false;
    }

    session->frameBegun = true;
    return true;
}

void Moss_XR_EndFrame(MossXR_Session* session) {
    if (!session || !session->frameBegun) {
        return;
    }

    XrFrameEndInfo endInfo{XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = session->frameState.predictedDisplayTime;
    endInfo.environmentBlendMode = session->environmentBlendMode;
    // No composition-layer API is currently exposed by Moss_XR.h. Submit a
    // valid zero-layer frame until renderer swapchain/layer integration lands.
    endInfo.layerCount = 0;
    endInfo.layers = nullptr;

    xrEndFrame(session->session, &endInfo);
    session->frameBegun = false;
}

MossXR_Time Moss_XR_GetPredictedDisplayTime(MossXR_Session* session) {
    if (!session) {
        return 0;
    }
    return static_cast<MossXR_Time>(session->frameState.predictedDisplayTime);
}

float Moss_XR_GetDeltaSeconds(void) {
    if (!g_XR.session || !g_XR.session->frameState.predictedDisplayPeriod) {
        return 0.0f;
    }
    return static_cast<float>(
        static_cast<double>(g_XR.session->frameState.predictedDisplayPeriod) * 1.0e-9);
}

void Moss_XR_HandleEvents(MossXR_Session* session) {
    if (!g_XR.context || !session) {
        return;
    }

    XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
    for (;;) {
        const XrResult pollResult = xrPollEvent(g_XR.context->instance, &event);
        if (pollResult == XR_EVENT_UNAVAILABLE) {
            break;
        }
        if (XR_FAILED(pollResult)) {
            break;
        }

        if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            const auto* stateEvent =
                reinterpret_cast<const XrEventDataSessionStateChanged*>(&event);
            if (stateEvent->session == session->session) {
                session->xrState = stateEvent->state;
                session->mossState = ToMossSessionState(stateEvent->state);

                if (stateEvent->state == XR_SESSION_STATE_READY && !session->running) {
                    XrSessionBeginInfo beginInfo{XR_TYPE_SESSION_BEGIN_INFO};
                    beginInfo.primaryViewConfigurationType =
                        g_XR.context->viewConfigurationType;
                    if (XR_SUCCEEDED(xrBeginSession(session->session, &beginInfo))) {
                        session->running = true;
                    }
                } else if (stateEvent->state == XR_SESSION_STATE_STOPPING) {
                    if (session->running) {
                        xrEndSession(session->session);
                        session->running = false;
                    }
                } else if (stateEvent->state == XR_SESSION_STATE_EXITING ||
                           stateEvent->state == XR_SESSION_STATE_LOSS_PENDING) {
                    session->running = false;
                }
            }
        }

        event = XrEventDataBuffer{XR_TYPE_EVENT_DATA_BUFFER};
    }
}

MossXR_SessionState Moss_XR_GetSessionState(MossXR_Session* session) {
    return session ? session->mossState : MossXR_SessionState::Unknown;
}

uint32_t Moss_XR_GetViewCount(MossXR_Session* /*session*/) {
    return g_XR.context ? g_XR.context->viewCount : 0;
}

bool Moss_XR_GetView(
    MossXR_Session* session,
    uint32_t index,
    MossXR_View* outView) {
    if (!session || !outView || !g_XR.context ||
        index >= g_XR.context->viewCount ||
        session->frameState.predictedDisplayTime == 0) {
        return false;
    }

    std::vector<XrView> views(
        g_XR.context->viewCount, XrView{XR_TYPE_VIEW});

    XrViewLocateInfo locateInfo{XR_TYPE_VIEW_LOCATE_INFO};
    locateInfo.viewConfigurationType = g_XR.context->viewConfigurationType;
    locateInfo.displayTime = session->frameState.predictedDisplayTime;
    locateInfo.space = session->appSpace;

    XrViewState viewState{XR_TYPE_VIEW_STATE};
    uint32_t viewCountOutput = 0;
    const XrResult result = xrLocateViews(
        session->session,
        &locateInfo,
        &viewState,
        static_cast<uint32_t>(views.size()),
        &viewCountOutput,
        views.data());
    if (XR_FAILED(result) || index >= viewCountOutput) {
        return false;
    }

    const XrView& xrView = views[index];
    MossXR_FromXrPose(xrView.pose, &outView->pose);
    outView->fov.left = xrView.fov.angleLeft;
    outView->fov.right = xrView.fov.angleRight;
    outView->fov.up = xrView.fov.angleUp;
    outView->fov.down = xrView.fov.angleDown;

    const Mat44 cameraWorld = Mat44::RotationTranslation(
        outView->pose.orientation, outView->pose.position);
    outView->view = cameraWorld.InversedRotationTranslation();
    outView->projection = CreateOpenXRProjection(xrView.fov, 0.05f, 1000.0f);
    return true;
}

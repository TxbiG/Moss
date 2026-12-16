#include "xr_intern.h"

#include <algorithm>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace {

bool CopyOpenXRName(char* destination, size_t destinationSize, const char* source) {
    if (!destination || destinationSize == 0 || !source || source[0] == '\0') {
        return false;
    }

    const size_t length = std::strlen(source);
    if (length >= destinationSize) {
        return false;
    }

    std::memcpy(destination, source, length + 1);
    return true;
}

XrActionType ToXrActionType(MossXR_ActionType type) {
    switch (type) {
        case MossXR_ActionType::Boolean: return XR_ACTION_TYPE_BOOLEAN_INPUT;
        case MossXR_ActionType::Float: return XR_ACTION_TYPE_FLOAT_INPUT;
        case MossXR_ActionType::Vec2: return XR_ACTION_TYPE_VECTOR2F_INPUT;
        case MossXR_ActionType::Pose: return XR_ACTION_TYPE_POSE_INPUT;
        case MossXR_ActionType::Haptic: return XR_ACTION_TYPE_VIBRATION_OUTPUT;
        default: return XR_ACTION_TYPE_MAX_ENUM;
    }
}

} // namespace

MossXR_ActionSet* Moss_XR_CreateActionSet(const char* name) {
    if (!g_XR.context || !name ||
        (g_XR.session && g_XR.session->actionSetsAttached)) {
        return nullptr;
    }

    MossXR_ActionSet* set = new (std::nothrow) MossXR_ActionSet();
    if (!set) {
        return nullptr;
    }

    XrActionSetCreateInfo createInfo{XR_TYPE_ACTION_SET_CREATE_INFO};
    if (!CopyOpenXRName(createInfo.actionSetName,
                        sizeof(createInfo.actionSetName), name) ||
        !CopyOpenXRName(createInfo.localizedActionSetName,
                        sizeof(createInfo.localizedActionSetName), name)) {
        delete set;
        return nullptr;
    }
    createInfo.priority = 0;

    if (XR_FAILED(xrCreateActionSet(
            g_XR.context->instance, &createInfo, &set->actionSet))) {
        delete set;
        return nullptr;
    }

    g_XR.actionSets.push_back(set);
    return set;
}

void Moss_XR_DestroyActionSet(MossXR_ActionSet* set) {
    if (!set) {
        return;
    }
    // OpenXR action sets attached to a live session must outlive that session.
    if (g_XR.session && g_XR.session->actionSetsAttached) {
        return;
    }

    for (auto& entry : set->actions) {
        MossXR_Action* action = entry.second;
        if (!action) {
            continue;
        }
        if (action->poseSpace != XR_NULL_HANDLE && g_XR.session) {
            xrDestroySpace(action->poseSpace);
            action->poseSpace = XR_NULL_HANDLE;
        }
        if (action->action != XR_NULL_HANDLE) {
            xrDestroyAction(action->action);
        }
        delete action;
    }
    set->actions.clear();

    if (set->actionSet != XR_NULL_HANDLE) {
        xrDestroyActionSet(set->actionSet);
    }

    auto& actionSets = g_XR.actionSets;
    actionSets.erase(
        std::remove(actionSets.begin(), actionSets.end(), set),
        actionSets.end());
    delete set;
}

MossXR_Action* Moss_XR_CreateAction(
    MossXR_ActionSet* set,
    const char* name,
    MossXR_ActionType type) {
    if (!g_XR.context || !set || !name ||
        (g_XR.session && g_XR.session->actionSetsAttached) ||
        set->actionSet == XR_NULL_HANDLE ||
        set->actions.find(name) != set->actions.end()) {
        return nullptr;
    }

    const XrActionType xrType = ToXrActionType(type);
    if (xrType == XR_ACTION_TYPE_MAX_ENUM) {
        return nullptr;
    }

    MossXR_Action* action = new (std::nothrow) MossXR_Action();
    if (!action) {
        return nullptr;
    }
    action->type = type;

    XrActionCreateInfo createInfo{XR_TYPE_ACTION_CREATE_INFO};
    if (!CopyOpenXRName(createInfo.actionName,
                        sizeof(createInfo.actionName), name) ||
        !CopyOpenXRName(createInfo.localizedActionName,
                        sizeof(createInfo.localizedActionName), name)) {
        delete action;
        return nullptr;
    }
    createInfo.actionType = xrType;

    XrResult result = xrCreateAction(
        set->actionSet, &createInfo, &action->action);
    if (XR_FAILED(result)) {
        delete action;
        return nullptr;
    }

    if (type == MossXR_ActionType::Pose && g_XR.session) {
        XrActionSpaceCreateInfo spaceInfo{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        spaceInfo.action = action->action;
        spaceInfo.poseInActionSpace.orientation.w = 1.0f;
        result = xrCreateActionSpace(
            g_XR.session->session, &spaceInfo, &action->poseSpace);
        if (XR_FAILED(result)) {
            action->poseSpace = XR_NULL_HANDLE;
        }
    }

    set->actions.emplace(name, action);
    return action;
}

void Moss_XR_DestroyAction(MossXR_Action* action) {
    if (!action) {
        return;
    }
    if (g_XR.session && g_XR.session->actionSetsAttached) {
        return;
    }

    for (MossXR_ActionSet* set : g_XR.actionSets) {
        if (!set) {
            continue;
        }
        for (auto iterator = set->actions.begin(); iterator != set->actions.end(); ++iterator) {
            if (iterator->second == action) {
                set->actions.erase(iterator);
                break;
            }
        }
    }

    if (action->poseSpace != XR_NULL_HANDLE && g_XR.session) {
        xrDestroySpace(action->poseSpace);
        action->poseSpace = XR_NULL_HANDLE;
    }
    if (action->action != XR_NULL_HANDLE) {
        xrDestroyAction(action->action);
    }
    delete action;
}

void Moss_XR_AttachActionSet(MossXR_Session* session, MossXR_ActionSet* set) {
    if (!session || !set || session->session == XR_NULL_HANDLE ||
        session->actionSetsAttached || set->actionSet == XR_NULL_HANDLE) {
        return;
    }

    // OpenXR attaches action sets in a single call per session. Attach all
    // action sets that Moss has created so far, rather than attaching one at a
    // time and violating that lifecycle rule.
    std::vector<XrActionSet> handles;
    handles.reserve(g_XR.actionSets.size());
    for (MossXR_ActionSet* actionSet : g_XR.actionSets) {
        if (actionSet && actionSet->actionSet != XR_NULL_HANDLE) {
            handles.push_back(actionSet->actionSet);
            session->attachedActionSets.push_back(actionSet);
        }
    }

    if (handles.empty()) {
        return;
    }

    XrSessionActionSetsAttachInfo attachInfo{
        XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = static_cast<uint32_t>(handles.size());
    attachInfo.actionSets = handles.data();

    if (XR_SUCCEEDED(xrAttachSessionActionSets(session->session, &attachInfo))) {
        session->actionSetsAttached = true;
    } else {
        session->attachedActionSets.clear();
    }
}

void Moss_XR_SyncActions(MossXR_Session* session) {
    if (!session || !session->running || !session->actionSetsAttached ||
        session->attachedActionSets.empty()) {
        return;
    }

    std::vector<XrActiveActionSet> activeSets;
    activeSets.reserve(session->attachedActionSets.size());
    for (MossXR_ActionSet* set : session->attachedActionSets) {
        if (set && set->actionSet != XR_NULL_HANDLE) {
            XrActiveActionSet active{};
            active.actionSet = set->actionSet;
            active.subactionPath = XR_NULL_PATH;
            activeSets.push_back(active);
        }
    }

    if (activeSets.empty()) {
        return;
    }

    XrActionsSyncInfo syncInfo{XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = static_cast<uint32_t>(activeSets.size());
    syncInfo.activeActionSets = activeSets.data();
    xrSyncActions(session->session, &syncInfo);
}

bool Moss_XR_GetActionBoolean(MossXR_Action* action) {
    if (!action || action->type != MossXR_ActionType::Boolean || !g_XR.session) {
        return false;
    }

    XrActionStateGetInfo getInfo{XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = action->action;

    XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
    if (XR_FAILED(xrGetActionStateBoolean(
            g_XR.session->session, &getInfo, &state))) {
        return false;
    }
    return state.isActive == XR_TRUE && state.currentState == XR_TRUE;
}

float Moss_XR_GetActionFloat(MossXR_Action* action) {
    if (!action || action->type != MossXR_ActionType::Float || !g_XR.session) {
        return 0.0f;
    }

    XrActionStateGetInfo getInfo{XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = action->action;

    XrActionStateFloat state{XR_TYPE_ACTION_STATE_FLOAT};
    if (XR_FAILED(xrGetActionStateFloat(
            g_XR.session->session, &getInfo, &state))) {
        return 0.0f;
    }
    return state.isActive == XR_TRUE ? state.currentState : 0.0f;
}

bool Moss_XR_GetActionPose(MossXR_Action* action, MossXR_Pose* outPose) {
    if (!action || !outPose || action->type != MossXR_ActionType::Pose ||
        !g_XR.session || !g_XR.session->running) {
        return false;
    }

    if (action->poseSpace == XR_NULL_HANDLE) {
        XrActionSpaceCreateInfo spaceInfo{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        spaceInfo.action = action->action;
        spaceInfo.poseInActionSpace.orientation.w = 1.0f;
        if (XR_FAILED(xrCreateActionSpace(
                g_XR.session->session, &spaceInfo, &action->poseSpace))) {
            return false;
        }
    }

    XrActionStateGetInfo getInfo{XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = action->action;
    XrActionStatePose state{XR_TYPE_ACTION_STATE_POSE};
    if (XR_FAILED(xrGetActionStatePose(
            g_XR.session->session, &getInfo, &state)) ||
        state.isActive != XR_TRUE) {
        return false;
    }

    XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
    if (XR_FAILED(xrLocateSpace(
            action->poseSpace,
            g_XR.session->appSpace,
            g_XR.session->frameState.predictedDisplayTime,
            &location)) || !MossXR_IsValidPose(location)) {
        return false;
    }

    MossXR_FromXrPose(location.pose, outPose);
    return true;
}

void Moss_XR_StopHaptic(MossXR_Action* action) {
    if (!action || action->type != MossXR_ActionType::Haptic ||
        !g_XR.session || action->action == XR_NULL_HANDLE) {
        return;
    }

    XrHapticActionInfo info{XR_TYPE_HAPTIC_ACTION_INFO};
    info.action = action->action;
    info.subactionPath = XR_NULL_PATH;
    xrStopHapticFeedback(g_XR.session->session, &info);
}

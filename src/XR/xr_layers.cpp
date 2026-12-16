#include "xr_intern.h"

// The uploaded Moss_XR.h does not yet expose swapchain or composition-layer
// creation/submission functions. The previous implementation in this file
// used backend-specific image structures without a renderer binding, duplicated
// anchor/layer functions from xr_actions.cpp, and referenced undeclared types.
// Keep this translation unit ready for the future renderer-integrated layer API.
static_assert(sizeof(XrCompositionLayerBaseHeader) > 0,
              "OpenXR composition-layer declarations must be available");

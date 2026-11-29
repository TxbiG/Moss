#pragma once

#include <Moss/Moss_stdinc.h>

MOSS_SUPPRESS_WARNINGS_BEGIN

struct MOSS_API_GCC_BUG_WORKAROUND [[nodiscard]] Moss_Rect { 
    Moss_Rect() = default;
    Moss_Rect(float x, float y, float width, float height) : x(x), y(y), width(width), height(height) {}

    float x, y, width, height; 
};
struct MOSS_API_GCC_BUG_WORKAROUND [[nodiscard]] Moss_Recti { 
    Moss_Recti() = default;
    Moss_Recti(int x, int y, int width, int height) : x(x), y(y), width(width), height(height) {}

    int x, y, width, height; 
};

MOSS_SUPPRESS_WARNINGS_END
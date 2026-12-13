#pragma once

#include "render/GL.h"

namespace vrc {

// Tileable RGBA noise texture; each channel holds fractal noise at a different
// base frequency. Used for ground detail, water ripples and clouds.
GLuint createNoiseTexture(int size = 512);

}  // namespace vrc

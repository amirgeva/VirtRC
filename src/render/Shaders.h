#pragma once

namespace vrc::shaders {

extern const char* kFrame;         // per-frame uniform block (all stages)
extern const char* kCommon;        // fragment helpers: lighting, shadows, fog, tone mapping

extern const char* kObjectVS;
extern const char* kObjectFS;
extern const char* kTerrainFS;     // uses kObjectVS
extern const char* kWaterFS;       // uses kObjectVS
extern const char* kSkyVS;
extern const char* kSkyFS;
extern const char* kDepthVS;
extern const char* kDepthFS;

}  // namespace vrc::shaders

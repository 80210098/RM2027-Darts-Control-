#include "robot_def.h"

#ifdef USE_CMAKE_BUILD
#include "dart_build.h"
#else
#define DART_BUILD_VERSION "local"
#define DART_BUILD_TIME __DATE__ " " __TIME__
#endif

// 固定保留在 ELF 中，供 Ozone 和离线构建检查直接读取。
const uint32_t firmware_control_mode = DART_CONTROL_MODE;
const uint32_t firmware_pid_capture = DART_PID_CAPTURE_ENABLE;
const char firmware_build_version[] = DART_BUILD_VERSION;
const char firmware_build_time[] = DART_BUILD_TIME;

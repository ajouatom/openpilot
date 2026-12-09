// raylib 6.0 rcore with the EGL pbuffer platform (rcore_egl_pbuffer.c).
//
// rcore.c includes no platform backend when no PLATFORM_* is defined, and the
// platform functions use rcore.c's static helpers (InitTimer, ...), so the
// platform file is appended to the same translation unit.
#include "rcore.c"
#include "rcore_egl_pbuffer.c"

// The startup UI loads this plugin only when the contract matches the raylib
// API it was built against (raylib 6.0 headers, unchanged in the wheel).
const char *openpilot_startup_ui_raylib_contract(void) {
    return "comma-deps-raylib-6.0.0.1.post103";
}

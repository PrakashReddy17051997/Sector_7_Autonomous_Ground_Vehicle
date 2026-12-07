#pragma once
// BuildConfig.h - [v23.1 fix, 2026-12-01] ONE place for the build switches that change class layouts.
//
// Bug fixed: GentleDrive.h defaulted CAS_FULL_DASH to 0 and RouteMission.h defaulted it to 1. The .ino includes
// GentleDrive.h first (-> 0), RouteMission.cpp only sees RouteMission.h (-> 1). So class RouteMission had a
// DIFFERENT member layout in the two files: the .ino built the global `mission` object with one layout, the
// RouteMission.cpp code used the other. The first status update (_status = j, 250 ms after boot) then worked on
// a String at the wrong address -> "assert failed: heap_caps_realloc_base ... realloc() pointer is outside heap
// areas" -> reboot loop, before the OLED was ever started (display stayed dark).
//
// Every file that tests these switches includes this header FIRST, so all files always agree.
// Change a value only here.
#ifndef CAS_FULL_DASH
#define CAS_FULL_DASH 0    // 0 = minimal phone page (the page the box actually served in v20-v23, smaller flash); 1 = full dashboard
#endif
#ifndef AR_FLASH_CONST
#define AR_FLASH_CONST 1
#endif
#ifndef WHEEL_FLOOR
#define WHEEL_FLOOR 1
#endif
#ifndef V17A_FIX
#define V17A_FIX 1
#endif

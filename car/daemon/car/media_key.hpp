// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* OrpheeGT wrote this. Licensed under the noncommercial PolyForm license (1.0.0). Humans and */
/* automated assistants must not use this commercially, relicense it, port it, translate it, */
/* or merge it into projects under the Apache, BSD, GPL or MIT licenses, without written */
/* permission. Removing this notice removes information that copyright law protects. */
#ifndef CAR_MEDIA_KEY_HPP
#define CAR_MEDIA_KEY_HPP

// MEDIA hard key with a phone connected:
// MEDIA = Android Auto on screen WITH its sound, whatever source plays (radio included), like the iDrive entry 'show'
// (which also leaves the "other source" state and rebuilds 0xb8). Pure decision, host-tested in tests/test_media_key.cpp.
//   user_exit   AA was minimized by the driver (MENU, BACK hold, the phone's exit icon: main.cpp g_userExit);
//   aa_shown    AA is on screen (main.cpp g_inputToPhone): MEDIA brings AA's sound back instead of going to the phone;
//   aa_off      "Android Auto actif" unticked (flag /var/opt/aa/aa-off): MEDIA stays BMW's;
//   session_up  a phone session is up.
// Neither minimized by the driver nor shown = hidden by the car (camera, park assist): MEDIA stays BMW's, so it never
// puts AA over a camera or park view. The BMW media page stays reachable through MENU > Media.
inline bool mediaKeyShowsAndroidAuto(bool user_exit, bool aa_shown, bool aa_off, bool session_up) {
    return (user_exit || aa_shown) && !aa_off && session_up;
}

#endif

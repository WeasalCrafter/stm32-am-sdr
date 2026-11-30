// Last tuned frequency, kept in the last 2 KB flash page so it survives power-off.
#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdint.h>

// Returns 1 and sets *f if a saved frequency exists, else 0 (blank page).
int  Settings_LoadFreq(int32_t *f);
// Saves f (no-op if it equals the last saved value). Blocks ~0.1 ms, or
// ~25 ms on the one save in 256 that has to erase the page first.
void Settings_SaveFreq(int32_t f);

#endif

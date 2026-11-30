// Saved settings in the last flash page (page 63, 0x0801F800-0x0801FFFF).
// The linker script stops FLASH at 126K so code never lands here.
//
// The page is used as a log: each save appends one 64-bit record
// (low word = frequency, high word = its bitwise inverse, as a validity check).
// The newest valid record wins. When the page is full it is erased and the log
// starts over, so the page is erased once per 256 saves - flash is rated for
// 10,000 erases, i.e. millions of saves.
#include "settings.h"
#include "main.h"

#define SETTINGS_PAGE   63
#define SETTINGS_ADDR   (FLASH_BASE + SETTINGS_PAGE * FLASH_PAGE_SIZE)
#define NSLOTS          ((int)(FLASH_PAGE_SIZE / 8))
#define ERASED          0xFFFFFFFFFFFFFFFFULL

static int nextSlot = -1;          // first erased slot, found by Settings_LoadFreq
static int32_t lastSaved;
static int haveSaved = 0;

static uint64_t slot(int i) {
  return *(volatile const uint64_t *)(SETTINGS_ADDR + 8 * i);
}

int Settings_LoadFreq(int32_t *f) {
  nextSlot = NSLOTS;               // assume full until an erased slot turns up
  haveSaved = 0;
  for (int i = 0; i < NSLOTS; i++) {
    uint64_t r = slot(i);
    if (r == ERASED) { nextSlot = i; break; }
    uint32_t lo = (uint32_t)r, hi = (uint32_t)(r >> 32);
    if (hi == ~lo) { lastSaved = (int32_t)lo; haveSaved = 1; }   // skip torn writes
  }
  if (haveSaved) *f = lastSaved;
  return haveSaved;
}

void Settings_SaveFreq(int32_t f) {
  if (nextSlot < 0) { int32_t dummy; Settings_LoadFreq(&dummy); }
  if (haveSaved && f == lastSaved) return;

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  if (nextSlot >= NSLOTS) {        // page full: erase and start the log over
    FLASH_EraseInitTypeDef er = {
      .TypeErase = FLASH_TYPEERASE_PAGES,
      .Banks     = FLASH_BANK_1,
      .Page      = SETTINGS_PAGE,
      .NbPages   = 1,
    };
    uint32_t badPage;
    if (HAL_FLASHEx_Erase(&er, &badPage) != HAL_OK) { HAL_FLASH_Lock(); return; }
    nextSlot = 0;
  }

  uint64_t rec = ((uint64_t)~(uint32_t)f << 32) | (uint32_t)f;
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, SETTINGS_ADDR + 8 * nextSlot, rec) == HAL_OK) {
    lastSaved = f;
    haveSaved = 1;
  }
  nextSlot++;                      // even on failure, never retry the same slot
  HAL_FLASH_Lock();
}

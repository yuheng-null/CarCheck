#ifndef JOURNAL_H
#define JOURNAL_H
#include "car.h"

typedef struct { uint32_t word[16]; } Slot;
enum { SAVED, FULL, FOREIGN, IO_ERROR };
int restore_settings(const Slot *slots, int count, unsigned sensor, Config *cfg);
int store_settings(const Slot *slots, int count, unsigned sensor, const Config *cfg,
                   int (*write_word)(const uint32_t *, uint32_t));
#endif

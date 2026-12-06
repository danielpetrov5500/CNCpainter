#pragma once

#include <stddef.h>

#define PAINTER_FRAME_SIZE 192

void painter_motors_init(void);

/* The writable request buffer is tokenized in place. Invalid envelopes get no reply. */
void painter_handle_frame(char *request, char *reply, size_t capacity);

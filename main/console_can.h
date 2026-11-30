// The serial console's CAN capture commands, can-ids and can-watch: argument parsing, change
// detection, the ID list and frame formatting. No ESP-IDF calls, so it can be tested on a PC
// (see test/host).
#ifndef CONSOLE_CAN_H
#define CONSOLE_CAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "vehicle_can_decode.h"

#define CONSOLE_CAN_IDS_DEFAULT_SECONDS 5
#define CONSOLE_CAN_IDS_MAX_SECONDS 60
#define CONSOLE_CAN_WATCH_DEFAULT_SECONDS 30
#define CONSOLE_CAN_WATCH_MAX_SECONDS 600
#define CONSOLE_CAN_WATCH_MAX_IDS 8
#define CONSOLE_CAN_LIST_MAX_IDS 256

// Room console_format_can_frame() always needs, including the terminating zero
#define CONSOLE_CAN_FRAME_TEXT_LEN 40

// Parses a standard CAN ID in hex, with or without 0x ("2F3", "0x2f3"), from 0 to 7FF
bool console_parse_can_id(const char *s, uint32_t *id);

// Parses a whole number of seconds from 1 to max
bool console_parse_seconds(const char *s, uint32_t max, uint32_t *out);

// Writes a frame as "2F3 [8] 0C 0C 00 00 00 00 00 00" (ID and data in hex)
void console_format_can_frame(const vehicle_can_frame_t *f, char *buf, size_t len);

// One CAN ID: its last frame, and how many frames it has had
typedef struct {
    vehicle_can_frame_t last;
    uint32_t count;
} console_can_id_t;

// can-watch: the IDs to watch (last.id), for how long, and what each has had so far
typedef struct {
    console_can_id_t ids[CONSOLE_CAN_WATCH_MAX_IDS];
    size_t count;
    uint32_t seconds;
} console_can_watch_t;

// Parses "can-watch [-t <seconds>] <id> [<id>...]", argv[0] being the command name. A repeated
// ID is watched once. Returns false if there are no IDs or too many, or an ID or time is bad.
bool console_parse_can_watch(int argc, char *const argv[], console_can_watch_t *out);

// Counts the frame if its ID is watched. Returns true if it is watched and is either the first
// for its ID or has different data from the last one.
bool console_can_watch_update(console_can_watch_t *w, const vehicle_can_frame_t *f);

// can-ids: every ID seen, up to CONSOLE_CAN_LIST_MAX_IDS. Frames of further IDs are only counted.
typedef struct {
    console_can_id_t ids[CONSOLE_CAN_LIST_MAX_IDS];
    size_t count;
    uint32_t unlisted_frames;
} console_can_list_t;

void console_can_list_add(console_can_list_t *list, const vehicle_can_frame_t *f);

// Sorts the list by ID, lowest first
void console_can_list_sort(console_can_list_t *list);

#endif // CONSOLE_CAN_H

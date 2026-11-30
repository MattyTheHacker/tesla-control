#include "console_can.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_STANDARD_ID 0x7FF

bool console_parse_can_id(const char *s, uint32_t *id) {
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
    }
    uint32_t value = 0;
    int digits = 0;
    for (; *s != '\0'; s++) {
        uint32_t digit;
        if (*s >= '0' && *s <= '9') {
            digit = (uint32_t)(*s - '0');
        } else if (*s >= 'a' && *s <= 'f') {
            digit = (uint32_t)(*s - 'a' + 10);
        } else if (*s >= 'A' && *s <= 'F') {
            digit = (uint32_t)(*s - 'A' + 10);
        } else {
            return false;
        }
        if (++digits > 3) {
            return false;
        }
        value = value * 16 + digit;
    }
    if (digits == 0 || value > MAX_STANDARD_ID) {
        return false;
    }
    *id = value;
    return true;
}

bool console_parse_seconds(const char *s, uint32_t max, uint32_t *out) {
    uint32_t value = 0;
    int digits = 0;
    for (; *s >= '0' && *s <= '9'; s++) {
        if (++digits > 5) {
            return false;
        }
        value = value * 10 + (uint32_t)(*s - '0');
    }
    if (digits == 0 || *s != '\0' || value < 1 || value > max) {
        return false;
    }
    *out = value;
    return true;
}

void console_format_can_frame(const vehicle_can_frame_t *f, char *buf, size_t len) {
    if (len == 0) {
        return;
    }
    const unsigned dlc = f->dlc > 8 ? 8 : f->dlc;
    int n = snprintf(buf, len, "%03lX [%u]", (unsigned long)f->id, dlc);
    for (unsigned i = 0; i < dlc && n >= 0 && (size_t)n < len; i++) {
        const int added = snprintf(buf + n, len - (size_t)n, " %02X", f->data[i]);
        n = added < 0 ? added : n + added;
    }
}

bool console_parse_can_watch(int argc, char *const argv[], console_can_watch_t *out) {
    memset(out, 0, sizeof(*out));
    out->seconds = CONSOLE_CAN_WATCH_DEFAULT_SECONDS;
    bool time_given = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-t") == 0) {
            if (time_given || i + 1 >= argc ||
                !console_parse_seconds(argv[i + 1], CONSOLE_CAN_WATCH_MAX_SECONDS, &out->seconds)) {
                return false;
            }
            time_given = true;
            i++;
            continue;
        }
        uint32_t id;
        if (!console_parse_can_id(argv[i], &id)) {
            return false;
        }
        bool repeated = false;
        for (size_t j = 0; j < out->count; j++) {
            repeated = repeated || out->ids[j].last.id == id;
        }
        if (repeated) {
            continue;
        }
        if (out->count == CONSOLE_CAN_WATCH_MAX_IDS) {
            return false;
        }
        out->ids[out->count++].last.id = id;
    }
    return out->count > 0;
}

// Stores f as e's last frame, with the data past its length cleared
static void store_frame(console_can_id_t *e, const vehicle_can_frame_t *f, uint8_t dlc) {
    e->last.id = f->id;
    e->last.dlc = dlc;
    memset(e->last.data, 0, sizeof(e->last.data));
    memcpy(e->last.data, f->data, dlc);
}

bool console_can_watch_update(console_can_watch_t *w, const vehicle_can_frame_t *f) {
    for (size_t i = 0; i < w->count; i++) {
        console_can_id_t *e = &w->ids[i];
        if (e->last.id != f->id) {
            continue;
        }
        const uint8_t dlc = f->dlc > 8 ? 8 : f->dlc;
        const bool changed = e->count == 0 || e->last.dlc != dlc || memcmp(e->last.data, f->data, dlc) != 0;
        e->count++;
        if (changed) {
            store_frame(e, f, dlc);
        }
        return changed;
    }
    return false;
}

void console_can_list_add(console_can_list_t *list, const vehicle_can_frame_t *f) {
    const uint8_t dlc = f->dlc > 8 ? 8 : f->dlc;
    for (size_t i = 0; i < list->count; i++) {
        if (list->ids[i].last.id == f->id) {
            list->ids[i].count++;
            store_frame(&list->ids[i], f, dlc);
            return;
        }
    }
    if (list->count == CONSOLE_CAN_LIST_MAX_IDS) {
        list->unlisted_frames++;
        return;
    }
    console_can_id_t *e = &list->ids[list->count++];
    e->count = 1;
    store_frame(e, f, dlc);
}

static int compare_ids(const void *a, const void *b) {
    const uint32_t ia = ((const console_can_id_t *)a)->last.id;
    const uint32_t ib = ((const console_can_id_t *)b)->last.id;
    return (ia > ib) - (ia < ib);
}

void console_can_list_sort(console_can_list_t *list) {
    qsort(list->ids, list->count, sizeof(list->ids[0]), compare_ids);
}

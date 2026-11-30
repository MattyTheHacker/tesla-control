// Tests for main/console_can.c
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "unity.h"
#include "console_can.h"

static vehicle_can_frame_t frame2(uint32_t id, uint8_t b0, uint8_t b1) {
    vehicle_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = 2;
    f.data[0] = b0;
    f.data[1] = b1;
    return f;
}

/* -------------------------------------------------------------------------- */
/* console_parse_can_id                                                       */
/* -------------------------------------------------------------------------- */
static void test_parse_can_id(void) {
    const struct {
        const char *text;
        uint32_t id;
    } good[] = {{"2F3", 0x2F3}, {"2f3", 0x2F3}, {"0x2f3", 0x2F3}, {"0X7FF", 0x7FF}, {"0", 0}, {"0x0", 0}, {"18", 0x18}};
    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        uint32_t id = 0xFFFFFFFF;
        TEST_ASSERT_TRUE_MESSAGE(console_parse_can_id(good[i].text, &id), good[i].text);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(good[i].id, id, good[i].text);
    }
}

static void test_parse_can_id_rejects_bad_text(void) {
    const char *bad[] = {"800", "0x800", "FFF", "", "0x", "1234", "0001", "2G3", "-1", " 2F3", "2F3 ", "0x0x1", "x2F3"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        uint32_t id;
        TEST_ASSERT_FALSE_MESSAGE(console_parse_can_id(bad[i], &id), bad[i]);
    }
}

/* -------------------------------------------------------------------------- */
/* console_parse_seconds                                                      */
/* -------------------------------------------------------------------------- */
static void test_parse_seconds(void) {
    uint32_t s = 0;
    TEST_ASSERT_TRUE(console_parse_seconds("1", 60, &s));
    TEST_ASSERT_EQUAL_UINT32(1, s);
    TEST_ASSERT_TRUE(console_parse_seconds("60", 60, &s));
    TEST_ASSERT_EQUAL_UINT32(60, s);
    TEST_ASSERT_TRUE(console_parse_seconds("00005", 60, &s));
    TEST_ASSERT_EQUAL_UINT32(5, s);

    const char *bad[] = {"0", "61", "", "5s", "-5", "+5", "5.0", "000005", "99999999999"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        TEST_ASSERT_FALSE_MESSAGE(console_parse_seconds(bad[i], 60, &s), bad[i]);
    }
}

/* -------------------------------------------------------------------------- */
/* console_format_can_frame                                                   */
/* -------------------------------------------------------------------------- */
static void test_format_can_frame(void) {
    char buf[CONSOLE_CAN_FRAME_TEXT_LEN];
    vehicle_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = 0x2F3;
    f.dlc = 8;
    f.data[0] = 0x0C;
    f.data[1] = 0x0C;
    console_format_can_frame(&f, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("2F3 [8] 0C 0C 00 00 00 00 00 00", buf);

    f = frame2(0x118, 0xAB, 0xCD);
    console_format_can_frame(&f, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("118 [2] AB CD", buf);

    f.id = 0x18;
    f.dlc = 0;
    console_format_can_frame(&f, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("018 [0]", buf);
}

static void test_format_can_frame_longest_fits(void) {
    char buf[CONSOLE_CAN_FRAME_TEXT_LEN];
    vehicle_can_frame_t f;
    f.id = 0x7FF;
    f.dlc = 15; // shown as 8, the most a classic frame holds
    memset(f.data, 0xFF, sizeof(f.data));
    console_format_can_frame(&f, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("7FF [8] FF FF FF FF FF FF FF FF", buf);
}

static void test_format_can_frame_truncates(void) {
    const vehicle_can_frame_t f = frame2(0x2F3, 0x0C, 0x0D);
    char buf[12];
    console_format_can_frame(&f, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("2F3 [2] 0C ", buf);
    char tiny[4];
    console_format_can_frame(&f, tiny, sizeof(tiny));
    TEST_ASSERT_EQUAL_STRING("2F3", tiny);
    char untouched[2] = {'x', '\0'};
    console_format_can_frame(&f, untouched, 0);
    TEST_ASSERT_EQUAL_STRING("x", untouched);
}

/* -------------------------------------------------------------------------- */
/* console_parse_can_watch                                                    */
/* -------------------------------------------------------------------------- */
static bool parse_watch(console_can_watch_t *w, int argc, const char *const *words) {
    char *argv[16];
    for (int i = 0; i < argc; i++) {
        argv[i] = (char *)words[i];
    }
    return console_parse_can_watch(argc, argv, w);
}

static void test_parse_can_watch(void) {
    console_can_watch_t w;
    const char *one[] = {"can-watch", "2F3"};
    TEST_ASSERT_TRUE(parse_watch(&w, 2, one));
    TEST_ASSERT_EQUAL_size_t(1, w.count);
    TEST_ASSERT_EQUAL_HEX32(0x2F3, w.ids[0].last.id);
    TEST_ASSERT_EQUAL_UINT32(0, w.ids[0].count);
    TEST_ASSERT_EQUAL_UINT32(CONSOLE_CAN_WATCH_DEFAULT_SECONDS, w.seconds);

    const char *timed[] = {"can-watch", "-t", "60", "2F3", "0x243"};
    TEST_ASSERT_TRUE(parse_watch(&w, 5, timed));
    TEST_ASSERT_EQUAL_size_t(2, w.count);
    TEST_ASSERT_EQUAL_HEX32(0x243, w.ids[1].last.id);
    TEST_ASSERT_EQUAL_UINT32(60, w.seconds);

    const char *time_last[] = {"can-watch", "2F3", "-t", "600"};
    TEST_ASSERT_TRUE(parse_watch(&w, 4, time_last));
    TEST_ASSERT_EQUAL_UINT32(600, w.seconds);
}

static void test_parse_can_watch_repeated_id_once(void) {
    console_can_watch_t w;
    const char *words[] = {"can-watch", "2F3", "0x2f3", "243", "2F3"};
    TEST_ASSERT_TRUE(parse_watch(&w, 5, words));
    TEST_ASSERT_EQUAL_size_t(2, w.count);
}

static void test_parse_can_watch_id_limit(void) {
    console_can_watch_t w;
    const char *eight[] = {"can-watch", "1", "2", "3", "4", "5", "6", "7", "8"};
    TEST_ASSERT_TRUE(parse_watch(&w, 9, eight));
    TEST_ASSERT_EQUAL_size_t(CONSOLE_CAN_WATCH_MAX_IDS, w.count);
    const char *nine[] = {"can-watch", "1", "2", "3", "4", "5", "6", "7", "8", "9"};
    TEST_ASSERT_FALSE(parse_watch(&w, 10, nine));
}

static void test_parse_can_watch_rejects_bad_lines(void) {
    console_can_watch_t w;
    const char *no_ids[] = {"can-watch"};
    TEST_ASSERT_FALSE(parse_watch(&w, 1, no_ids));
    const char *only_time[] = {"can-watch", "-t", "5"};
    TEST_ASSERT_FALSE(parse_watch(&w, 3, only_time));
    const char *no_time_value[] = {"can-watch", "2F3", "-t"};
    TEST_ASSERT_FALSE(parse_watch(&w, 3, no_time_value));
    const char *two_times[] = {"can-watch", "-t", "5", "2F3", "-t", "6"};
    TEST_ASSERT_FALSE(parse_watch(&w, 6, two_times));
    const char *zero_time[] = {"can-watch", "-t", "0", "2F3"};
    TEST_ASSERT_FALSE(parse_watch(&w, 4, zero_time));
    const char *long_time[] = {"can-watch", "-t", "601", "2F3"};
    TEST_ASSERT_FALSE(parse_watch(&w, 4, long_time));
    const char *bad_id[] = {"can-watch", "2F3", "zzz"};
    TEST_ASSERT_FALSE(parse_watch(&w, 3, bad_id));
}

/* -------------------------------------------------------------------------- */
/* console_can_watch_update                                                   */
/* -------------------------------------------------------------------------- */
static void test_watch_shows_first_and_changed_frames(void) {
    console_can_watch_t w;
    const char *words[] = {"can-watch", "2F3"};
    TEST_ASSERT_TRUE(parse_watch(&w, 2, words));

    vehicle_can_frame_t f = frame2(0x2F3, 1, 2);
    TEST_ASSERT_TRUE(console_can_watch_update(&w, &f));  // first
    TEST_ASSERT_FALSE(console_can_watch_update(&w, &f)); // same data
    f.data[1] = 3;
    TEST_ASSERT_TRUE(console_can_watch_update(&w, &f)); // changed byte
    f.dlc = 1;
    TEST_ASSERT_TRUE(console_can_watch_update(&w, &f)); // changed length
    TEST_ASSERT_EQUAL_UINT32(4, w.ids[0].count);
    TEST_ASSERT_EQUAL_UINT8(1, w.ids[0].last.dlc);
}

static void test_watch_ignores_bytes_past_length(void) {
    console_can_watch_t w;
    const char *words[] = {"can-watch", "2F3"};
    TEST_ASSERT_TRUE(parse_watch(&w, 2, words));
    vehicle_can_frame_t f = frame2(0x2F3, 1, 2);
    f.data[5] = 0x11;
    TEST_ASSERT_TRUE(console_can_watch_update(&w, &f));
    TEST_ASSERT_EQUAL_UINT8(0, w.ids[0].last.data[5]); // not stored past the length
    f.data[5] = 0x22;
    TEST_ASSERT_FALSE(console_can_watch_update(&w, &f));
}

static void test_watch_skips_other_ids(void) {
    console_can_watch_t w;
    const char *words[] = {"can-watch", "2F3"};
    TEST_ASSERT_TRUE(parse_watch(&w, 2, words));
    const vehicle_can_frame_t f = frame2(0x243, 1, 2);
    TEST_ASSERT_FALSE(console_can_watch_update(&w, &f));
    TEST_ASSERT_EQUAL_UINT32(0, w.ids[0].count);
}

/* -------------------------------------------------------------------------- */
/* console_can_list_*                                                         */
/* -------------------------------------------------------------------------- */
static console_can_list_t s_list; // static, as it is too big for a test task's stack

static void test_list_counts_and_keeps_last_frame(void) {
    memset(&s_list, 0, sizeof(s_list));
    vehicle_can_frame_t a = frame2(0x2F3, 1, 1);
    const vehicle_can_frame_t b = frame2(0x118, 2, 2);
    console_can_list_add(&s_list, &a);
    console_can_list_add(&s_list, &b);
    a.data[0] = 9;
    console_can_list_add(&s_list, &a);

    TEST_ASSERT_EQUAL_size_t(2, s_list.count);
    TEST_ASSERT_EQUAL_HEX32(0x2F3, s_list.ids[0].last.id);
    TEST_ASSERT_EQUAL_UINT32(2, s_list.ids[0].count);
    TEST_ASSERT_EQUAL_UINT8(9, s_list.ids[0].last.data[0]);
    TEST_ASSERT_EQUAL_UINT32(1, s_list.ids[1].count);
}

static void test_list_sorts_by_id(void) {
    memset(&s_list, 0, sizeof(s_list));
    const uint32_t ids[] = {0x33A, 0x118, 0x7FF, 0x000, 0x257};
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        const vehicle_can_frame_t f = frame2(ids[i], (uint8_t)i, 0);
        console_can_list_add(&s_list, &f);
    }
    console_can_list_sort(&s_list);
    const uint32_t sorted[] = {0x000, 0x118, 0x257, 0x33A, 0x7FF};
    for (size_t i = 0; i < sizeof(sorted) / sizeof(sorted[0]); i++) {
        TEST_ASSERT_EQUAL_HEX32(sorted[i], s_list.ids[i].last.id);
    }
    TEST_ASSERT_EQUAL_UINT8(1, s_list.ids[1].last.data[0]); // each frame moved with its ID
}

static void test_list_counts_ids_past_the_limit(void) {
    memset(&s_list, 0, sizeof(s_list));
    for (uint32_t id = 0; id < CONSOLE_CAN_LIST_MAX_IDS; id++) {
        const vehicle_can_frame_t f = frame2(id, 0, 0);
        console_can_list_add(&s_list, &f);
    }
    const vehicle_can_frame_t extra = frame2(0x7FF, 0, 0);
    console_can_list_add(&s_list, &extra);
    console_can_list_add(&s_list, &extra);
    const vehicle_can_frame_t listed = frame2(5, 0, 0);
    console_can_list_add(&s_list, &listed); // a listed ID is still counted when the list is full

    TEST_ASSERT_EQUAL_size_t(CONSOLE_CAN_LIST_MAX_IDS, s_list.count);
    TEST_ASSERT_EQUAL_UINT32(2, s_list.unlisted_frames);
    TEST_ASSERT_EQUAL_UINT32(2, s_list.ids[5].count);
}

void run_console_can_tests(void) {
    RUN_TEST(test_parse_can_id);
    RUN_TEST(test_parse_can_id_rejects_bad_text);
    RUN_TEST(test_parse_seconds);
    RUN_TEST(test_format_can_frame);
    RUN_TEST(test_format_can_frame_longest_fits);
    RUN_TEST(test_format_can_frame_truncates);
    RUN_TEST(test_parse_can_watch);
    RUN_TEST(test_parse_can_watch_repeated_id_once);
    RUN_TEST(test_parse_can_watch_id_limit);
    RUN_TEST(test_parse_can_watch_rejects_bad_lines);
    RUN_TEST(test_watch_shows_first_and_changed_frames);
    RUN_TEST(test_watch_ignores_bytes_past_length);
    RUN_TEST(test_watch_skips_other_ids);
    RUN_TEST(test_list_counts_and_keeps_last_frame);
    RUN_TEST(test_list_sorts_by_id);
    RUN_TEST(test_list_counts_ids_past_the_limit);
}

/**
 * @file test_main.c
 * @brief Host tests for main's pure status-LED policy (main_status_led.h):
 *        the LTE fold, every row of the color/pattern table, the release
 *        case, and the one-level palette rule the AW2023 pattern engine
 *        needs. Expected output: 9 Tests 0 Failures 0 Ignored.
 */
#include <stdlib.h>
#include <string.h>

#include "unity.h"

#include "main_status_led.h"

void setUp(void)
{
}

void tearDown(void)
{
}

static void expect(const status_led_inputs_t *in, bool occupied,
                   led_manager_mode_t mode, uint8_t r, uint8_t g, uint8_t b)
{
    led_manager_state_t out = { .mode = (led_manager_mode_t)99, .r = 1 };

    TEST_ASSERT_EQUAL(occupied, status_led_policy(in, &out));
    TEST_ASSERT_EQUAL_INT(mode, out.mode);
    TEST_ASSERT_EQUAL_UINT8(r, out.r);
    TEST_ASSERT_EQUAL_UINT8(g, out.g);
    TEST_ASSERT_EQUAL_UINT8(b, out.b);
}

/* ---- the LTE fold ---------------------------------------------------------- */

static void test_lte_fold_disabled_wins(void)
{
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_OFF,
                          status_led_lte_from(false, "connected", false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_OFF,
                          status_led_lte_from(false, "connecting", true));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_OFF,
                          status_led_lte_from(false, NULL, false));
}

static void test_lte_fold_stages(void)
{
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTED,
                          status_led_lte_from(true, "connected", false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_LOST,
                          status_led_lte_from(true, "ppp_disconnected",
                                              false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_LOST,
                          status_led_lte_from(true, "network_detached",
                                              false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTING,
                          status_led_lte_from(true, "not_started", false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTING,
                          status_led_lte_from(true, "connecting", false));
    /* a spelling this fold does not know, and no stage at all, both read
       as "still working on it", never as a fault */
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTING,
                          status_led_lte_from(true, "something_new", false));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTING,
                          status_led_lte_from(true, NULL, false));
}

static void test_lte_fold_sim_fault(void)
{
    /* the SIM verdict is learned once per start: it beats the retry
       stages, but a link that is up proves the SIM fine */
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_SIM_FAULT,
                          status_led_lte_from(true, "not_started", true));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_SIM_FAULT,
                          status_led_lte_from(true, "connecting", true));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_SIM_FAULT,
                          status_led_lte_from(true, "network_detached",
                                              true));
    TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTED,
                          status_led_lte_from(true, "connected", true));
}

/* ---- the table ------------------------------------------------------------- */

static void test_faults_are_red_and_unmodulated(void)
{
    status_led_inputs_t in = { .lte = STATUS_LED_LTE_SIM_FAULT };

    /* solid red waits for a person: the fix and the VPN change nothing */
    expect(&in, true, LED_MANAGER_SOLID, 255, 0, 0);
    in.gps_fix = true;
    in.vpn_connected = true;
    in.sta_connected = true;
    expect(&in, true, LED_MANAGER_SOLID, 255, 0, 0);

    /* slow red blink: the supervisor is retrying by itself */
    in.lte = STATUS_LED_LTE_LOST;
    expect(&in, true, LED_MANAGER_BLINK_SLOW, 255, 0, 0);
    in.gps_fix = false;
    expect(&in, true, LED_MANAGER_BLINK_SLOW, 255, 0, 0);
}

static void test_connecting_is_amber_with_fix_pattern(void)
{
    status_led_inputs_t in = { .lte = STATUS_LED_LTE_CONNECTING };

    expect(&in, true, LED_MANAGER_SOLID, 255, STATUS_LED_AMBER_GREEN, 0);
    in.gps_fix = true;
    expect(&in, true, LED_MANAGER_BREATHE, 255, STATUS_LED_AMBER_GREEN, 0);
    /* a VPN cannot be up without an uplink; a STA on the side does not
       change what the LTE-centric color says */
    in.vpn_connected = true;
    in.sta_connected = true;
    expect(&in, true, LED_MANAGER_BREATHE, 255, STATUS_LED_AMBER_GREEN, 0);
}

static void test_uplink_up_green_blue_with_fix_pattern(void)
{
    status_led_inputs_t in = { .lte = STATUS_LED_LTE_CONNECTED };

    expect(&in, true, LED_MANAGER_SOLID, 0, 255, 0);
    in.gps_fix = true;
    expect(&in, true, LED_MANAGER_BREATHE, 0, 255, 0); /* the headline case */
    in.vpn_connected = true;
    expect(&in, true, LED_MANAGER_BREATHE, 0, 0, 255);
    in.gps_fix = false;
    expect(&in, true, LED_MANAGER_SOLID, 0, 0, 255);
}

static void test_lte_off_follows_the_sta_or_releases(void)
{
    status_led_inputs_t in = { .lte = STATUS_LED_LTE_OFF };

    /* nothing to report: STATUS released, the idle indication shows */
    expect(&in, false, LED_MANAGER_OFF, 0, 0, 0);
    in.gps_fix = true;
    expect(&in, false, LED_MANAGER_OFF, 0, 0, 0);

    /* the WiFi station is the uplink once it holds an IP */
    in.sta_connected = true;
    expect(&in, true, LED_MANAGER_BREATHE, 0, 255, 0);
    in.vpn_connected = true;
    in.gps_fix = false;
    expect(&in, true, LED_MANAGER_SOLID, 0, 0, 255);
}

static void test_palette_levels(void)
{
    /* every channel is dark or full, except amber's green: the one mixed
       color sits at red 255 / green STATUS_LED_AMBER_GREEN, and the AW2023
       pattern engine was seen to hold that ratio through a breath (bench
       2026-10-23), so nothing here needs matching levels */
    for (int lte = STATUS_LED_LTE_OFF; lte <= STATUS_LED_LTE_SIM_FAULT; lte++)
    {
        for (int bits = 0; bits < 8; bits++)
        {
            status_led_inputs_t in =
            {
                .lte = (status_led_lte_t)lte,
                .sta_connected = (bits & 1) != 0,
                .vpn_connected = (bits & 2) != 0,
                .gps_fix = (bits & 4) != 0,
            };
            led_manager_state_t out;
            bool occupied = status_led_policy(&in, &out);

            TEST_ASSERT_TRUE(out.r == 0 || out.r == 255);
            TEST_ASSERT_TRUE(out.b == 0 || out.b == 255);

            if (out.g == STATUS_LED_AMBER_GREEN)
            {
                /* amber: red full, blue dark, the connecting state only */
                TEST_ASSERT_EQUAL_INT(255, out.r);
                TEST_ASSERT_EQUAL_INT(0, out.b);
                TEST_ASSERT_EQUAL_INT(STATUS_LED_LTE_CONNECTING, in.lte);
            }
            else
            {
                TEST_ASSERT_TRUE(out.g == 0 || out.g == 255);
            }

            if (occupied)
            {
                TEST_ASSERT_TRUE(out.mode != LED_MANAGER_OFF);
                TEST_ASSERT_TRUE(out.r + out.g + out.b > 0);
            }
            else
            {
                TEST_ASSERT_EQUAL_INT(LED_MANAGER_OFF, out.mode);
            }
        }
    }
}

static void test_names(void)
{
    led_manager_state_t s = { .mode = LED_MANAGER_SOLID, .g = 255 };

    TEST_ASSERT_EQUAL_STRING("green", status_led_color_name(&s));
    s.r = 255;
    TEST_ASSERT_EQUAL_STRING("amber", status_led_color_name(&s));
    s.g = 0;
    TEST_ASSERT_EQUAL_STRING("red", status_led_color_name(&s));
    s.b = 255;
    TEST_ASSERT_EQUAL_STRING("magenta", status_led_color_name(&s));
    s.r = 0;
    TEST_ASSERT_EQUAL_STRING("blue", status_led_color_name(&s));
    s.g = 255;
    TEST_ASSERT_EQUAL_STRING("cyan", status_led_color_name(&s));
    s.r = 255;
    TEST_ASSERT_EQUAL_STRING("white", status_led_color_name(&s));
    s.mode = LED_MANAGER_OFF;
    TEST_ASSERT_EQUAL_STRING("off", status_led_color_name(&s));

    TEST_ASSERT_EQUAL_STRING("breathe",
                             status_led_mode_name(LED_MANAGER_BREATHE));
    TEST_ASSERT_EQUAL_STRING("blink_slow",
                             status_led_mode_name(LED_MANAGER_BLINK_SLOW));
    TEST_ASSERT_EQUAL_STRING("sim_fault",
                             status_led_lte_name(STATUS_LED_LTE_SIM_FAULT));
    TEST_ASSERT_EQUAL_STRING("off", status_led_lte_name(STATUS_LED_LTE_OFF));
}

void app_main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lte_fold_disabled_wins);
    RUN_TEST(test_lte_fold_stages);
    RUN_TEST(test_lte_fold_sim_fault);
    RUN_TEST(test_faults_are_red_and_unmodulated);
    RUN_TEST(test_connecting_is_amber_with_fix_pattern);
    RUN_TEST(test_uplink_up_green_blue_with_fix_pattern);
    RUN_TEST(test_lte_off_follows_the_sta_or_releases);
    RUN_TEST(test_palette_levels);
    RUN_TEST(test_names);
    exit(UNITY_END()); /* the CI verdict is this process's exit code */
}

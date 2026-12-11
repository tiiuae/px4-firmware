/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

/**
 * @file eeprom_test_config.h
 * Shared EEPROM assembly-test policy used by production manifests and the test
 * adapter. Normal firmware does not include this header or reserve test storage.
 * Hardware geometry and bus/address remain in the selected board's configuration.
 */
#define PRODTEST_EEPROM_TEST_PATH "/fs/mtd_eeprom_test"
#define PRODTEST_EEPROM_TEST_PAGES 1

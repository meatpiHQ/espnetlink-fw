/**
 * @file api_http_layout.h
 * @brief The partition layout's id (api_http_layout.c): the pure MD5 and the
 *        table walk of the WiCAN's partition_migrate, plus the cached read.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** RFC 1321. */
void pm_md5(const uint8_t *data, size_t len, uint8_t digest[16]);

/** The MD5 of the table's entries up to and excluding the MD5 marker entry
 *  (or the end), lowercase hex into @p out. False when no table parses. */
bool pm_table_md5(const uint8_t *buf, size_t len, char out[33]);

/** The layout id of the table in flash ("" and false when unreadable). */
bool api_layout_md5(char out[33]);

#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void fb_console_init(uint32_t *fb, uint32_t w, uint32_t h, uint32_t pitch_px, uint32_t fmt);
void fb_console_clear(uint32_t bg_rgb);
void fb_stats_capture(char *buf, size_t size);
void fb_console_putc(char c);
void fb_console_puts(const char *s);
void fb_console_put_hex(uint64_t v);
void fb_console_put_dec(uint64_t v);
void fb_console_set_color(uint32_t fg_rgb, uint32_t bg_rgb);
void fb_console_set_cursor(uint32_t col, uint32_t row);
void fb_console_set_overlay(bool on);
void fb_console_set_serial(uint64_t pl011_base);
void fb_console_show_error_screen(const char *title, const char *detail);
/* Read back console text log for saving to \chimera.log */
const char *fb_console_log_ptr(void);
uint32_t fb_console_log_len(void);

#pragma once

// Creates and starts the serial consumer task (priority 1).
// This is the only place in the firmware that maps SystemEventID_t to
// human-readable strings. Must be called after system_queues_init().
void serial_consumer_start(void);

// Formatted log output for Core 0 tasks. Same line format as the consumer:
//   @<sec>.<dec> <TAG>: <key>=<val> <key>=<val> ...
// Only key=val pairs: short lowercase keys, no units, no trailing newline.
// Strings that may contain spaces go in single quotes. Tags starting with '!'
// are always printed; the rest depend on log_filter_is_enabled(tag).
void serial_log(const char *tag, const char *fmt, ...);

/* Copyright 2026 Intelligent Robotics Lab
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/* A C program that uses the interface exactly as the header describes it.
 * Usage: smoke <shm dir>. Prints "ok" and exits 0 if everything behaves. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "crom/crom.h"

#define TYPE "std_msgs/msg/String"

/* A little-endian CDR message: the 4-byte header, then the text (D-163). */
#define HEADER "\0\1\0\0"
#define CDR(text) ((const uint8_t *)HEADER text)

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      fprintf(stderr, "line %d: %s (last error: %s)\n", __LINE__, #condition, crom_last_error()); \
      return 1; \
    } \
  } while (0)

static int64_t fill(uint8_t * buffer, size_t capacity, void * user)
{
  const char * text = (const char *)user;
  size_t len = strlen(text);
  if (len + 4 > capacity) {
    return -1;
  }
  memcpy(buffer, HEADER, 4);
  memcpy(buffer + 4, text, len);
  return (int64_t)(len + 4);
}

static int64_t refuse(uint8_t * buffer, size_t capacity, void * user)
{
  (void)buffer; (void)capacity; (void)user;
  return -1;
}

struct seen_t
{
  size_t count;
  char last[64];
};

static void receive(const uint8_t * data, size_t len, const crom_sample_info_t * info, void * user)
{
  struct seen_t * seen = (struct seen_t *)user;
  seen->count++;
  if (len >= 4 && len - 4 < sizeof(seen->last)) {
    memcpy(seen->last, data + 4, len - 4);
    seen->last[len - 4] = 0;
  }
  (void)info;
}

int main(int argc, char ** argv)
{
  if (argc != 2) {
    return 2;
  }
  CHECK(crom_abi_major() == CROM_ABI_MAJOR);
  (void)crom_abi_minor();
  CHECK(strcmp(crom_last_error(), "") == 0);

  crom_options_t options = CROM_OPTIONS_INIT;
  CHECK(crom_options_default(&options) == CROM_OK);
  CHECK(options.size == sizeof options);
  CHECK(options.capacity == 0 && options.max_readers == 64 && options.depth == 10);
  CHECK(options.wait_free_readers == 0 && !options.fixed && !options.integrity);
  CHECK(options.reliable && !options.transient_local);

  crom_component_t * component = NULL;
  CHECK(crom_component_create_in("c_smoke", NULL, 3, argv[1], &component) == CROM_OK);
  CHECK(component != NULL);

  crom_out_t * out = NULL;
  crom_in_t * in = NULL;
  options.capacity = 128;
  options.fixed = true;
  CHECK(crom_connect_out(component, "/c_topic", TYPE, &options, &out) == CROM_OK);
  CHECK(crom_connect_in(component, "c_relative", TYPE, NULL, &in) == CROM_OK);
  CHECK(strcmp(crom_out_topic(out), "/c_topic") == 0);
  CHECK(strcmp(crom_in_topic(in), "/c_relative") == 0);
  CHECK(crom_out_capacity(out) == 128);

  /* Nothing to read before anyone writes. */
  bool flag = true;
  const uint8_t * data = (const uint8_t *)"untouched";
  size_t len = 99;
  crom_sample_info_t info = CROM_SAMPLE_INFO_INIT;
  info.seq = 7;
  info.stamp_ns = 7;
  info.writer = 7;
  CHECK(crom_in_updated(in, &flag) == CROM_OK && !flag);
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && !flag && data == NULL && len == 0);
  CHECK(!crom_in_has_writer(in) && crom_in_writers(in) == 0);

  /* Remap the input to the topic that is written, then exchange data. */
  CHECK(crom_in_remap(in, "/c_topic", -1, &flag) == CROM_OK && flag);
  CHECK(strcmp(crom_in_topic(in), "/c_topic") == 0);
  uint64_t seq = 0;
  CHECK(crom_out_set(out, CDR("first"), 9, &seq) == CROM_OK && seq == 1);
  CHECK(crom_in_wait(in, 5000000000LL, &flag) == CROM_OK && flag);
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && flag);
  CHECK(len == 9 && memcmp(data + 4, "first", 5) == 0 && info.seq == 1 && info.stamp_ns > 0);
  CHECK(crom_in_has_writer(in) && crom_in_writers(in) == 1);
  /* Taken: not handed out again, but still the latest. */
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && !flag);
  CHECK(crom_in_latest(in, &data, &len, &info, &flag) == CROM_OK && flag && len == 9);

  /* Written in place. */
  char text[] = "second, in place";
  CHECK(crom_out_set_with(out, fill, text, &seq) == CROM_OK && seq == 2);
  struct seen_t seen = {0, ""};
  size_t count = 0;
  CHECK(crom_in_drain(in, receive, &seen, &count) == CROM_OK);
  CHECK(count == 1 && seen.count == 1 && strcmp(seen.last, "second, in place") == 0);

  /* Failures are reported, described, and leave everything working. */
  CHECK(crom_out_set_with(out, refuse, NULL, &seq) == CROM_ERR_MESSAGE && seq == 2);
  CHECK(strlen(crom_last_error()) > 0);
  uint8_t big[200] = {0, 1, 0, 0};
  CHECK(crom_out_set(out, big, sizeof(big), &seq) == CROM_ERR_TOO_LARGE && seq == 2);
  CHECK(strstr(crom_last_error(), "200") != NULL);
  CHECK(crom_out_set(NULL, big, 1, NULL) == CROM_ERR_ARGUMENT);
  CHECK(crom_connect_in(component, "bad name!", TYPE, NULL, &in) == CROM_ERR_NAME);
  CHECK(crom_connect_in(component, "/x", "no_such/msg/Type", NULL, &in) == CROM_ERR_TYPE);
  CHECK(crom_out_set(out, CDR("third"), 9, NULL) == CROM_OK);
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && flag && info.seq == 3);

  /* Three cycles at 1 kHz on a picture of the input. */
  /* Its size set, the rest zero (what a zero says: not said), then what it asks. */
  crom_schedule_t schedule = CROM_SCHEDULE_INIT;
  CHECK(crom_schedule_every(1000000, &schedule) == CROM_OK);
  schedule.max_cycles = 3;
  schedule.handle_signals = false;
  crom_cycle_t * cycle = NULL;
  crom_tick_t tick = CROM_TICK_INIT;
  crom_run_report_t report = CROM_RUN_REPORT_INIT;
  uint64_t steps = 0;
  CHECK(crom_cycle_create(component, &schedule, &cycle) == CROM_OK && cycle != NULL);
  CHECK(crom_out_set(out, CDR("cycle"), 9, NULL) == CROM_OK);
  for (;; ) {
    CHECK(crom_cycle_begin(cycle, &in, 1, &tick) == CROM_OK);
    if (tick.kind == CROM_TICK_STOP) {
      CHECK(tick.stop == CROM_STOP_MAX_CYCLES);
      break;
    }
    CHECK(tick.kind == CROM_TICK_STEP && tick.cycle == ++steps);
    CHECK(crom_out_set(out, CDR("later"), 9, NULL) == CROM_OK);
    CHECK(crom_in_latest(in, &data, &len, &info, &flag) == CROM_OK && flag);
    CHECK(memcmp(data + 4, steps == 1 ? "cycle" : "later", 5) == 0);
    CHECK(crom_cycle_trace(cycle, "work", crom_monotonic_ns() - 1000, crom_monotonic_ns()) == CROM_OK);
    CHECK(crom_cycle_trace(cycle, NULL, 0, 1) == CROM_ERR_ARGUMENT);
    CHECK(crom_cycle_trace(cycle, "", 0, 1) == CROM_ERR_ARGUMENT);
    CHECK(crom_cycle_end(cycle, &in, 1) == CROM_OK);
  }
  CHECK(crom_cycle_report(cycle, &report) == CROM_OK && report.steps == 3 && report.held == 0);
  CHECK(crom_cycle_begin(NULL, &in, 1, &tick) == CROM_ERR_ARGUMENT);
  /* Starting and stopping as in ROS 2 (D-129): init, ok, shutdown with a reason, why. */
  const char * args[] = {"smoke", "--ros-args"};
  CHECK(crom_init(2, args) == CROM_OK && crom_init(0, NULL) == CROM_OK && crom_init(-1, NULL) == CROM_ERR_ARGUMENT);
  CHECK(crom_ok());
  int32_t why_kind = -1, why_signal = -1;
  char * why_text = NULL;
  CHECK(crom_why(&why_kind, &why_signal, &why_text) == CROM_OK && why_kind == CROM_WHY_NONE && why_text == NULL);
  CHECK(crom_shutdown("smoke test") == CROM_OK && !crom_ok());
  CHECK(crom_why(&why_kind, &why_signal, &why_text) == CROM_OK && why_kind == CROM_WHY_REQUESTED);
  CHECK(why_text != NULL && strcmp(why_text, "smoke test") == 0 && why_signal == 0);
  crom_string_free(why_text);
  crom_shutdown_clear();
  CHECK(crom_ok());
  crom_cycle_destroy(cycle);
  crom_cycle_destroy(NULL);
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && flag);

  char * json = NULL;
  CHECK(crom_type_description(component, TYPE, &json) == CROM_OK);
  CHECK(json != NULL && strstr(json, "std_msgs/msg/String") != NULL);
  crom_string_free(json);
  crom_string_free(NULL);

  /* The component can go first: its endpoints keep working. */
  crom_component_destroy(component);
  CHECK(crom_out_set(out, CDR("fourth"), 10, NULL) == CROM_OK);
  CHECK(crom_in_take(in, &data, &len, &info, &flag) == CROM_OK && flag && len == 10);
  crom_in_destroy(in);
  crom_out_destroy(out);
  crom_in_destroy(NULL);
  crom_out_destroy(NULL);
  crom_component_destroy(NULL);
  printf("ok\n");
  return 0;
}

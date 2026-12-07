// Prints every sample and liveliness token seen through a Zenoh router.
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include "zenoh.h"

static void hex(const char *label, const z_loaned_bytes_t *b, size_t max) {
  if (b == NULL) { printf("  %s: <none>\n", label); return; }
  z_owned_slice_t s;
  z_bytes_to_slice(b, &s);
  size_t n = z_slice_len(z_loan(s));
  const uint8_t *d = z_slice_data(z_loan(s));
  printf("  %s (%zu B):", label, n);
  for (size_t i = 0; i < n && i < max; i++) printf(" %02x", d[i]);
  printf("\n");
  z_drop(z_move(s));
}

static void on_sample(z_loaned_sample_t *sample, void *ctx) {
  z_view_string_t k;
  z_keyexpr_as_view_string(z_sample_keyexpr(sample), &k);
  printf("%s %s %.*s\n", (const char *)ctx,
         z_sample_kind(sample) == Z_SAMPLE_KIND_PUT ? "PUT" : "DEL",
         (int)z_string_len(z_loan(k)), z_string_data(z_loan(k)));
  if (strcmp((const char *)ctx, "DATA") == 0) {
    hex("payload", z_sample_payload(sample), 48);
    hex("attachment", z_sample_attachment(sample), 64);
  }
  fflush(stdout);
}

int main(int argc, char **argv) {
  int seconds = argc > 1 ? atoi(argv[1]) : 5;
  z_owned_config_t config;
  z_config_default(&config);
  zc_config_insert_json5(z_loan_mut(config), "mode", "\"client\"");
  zc_config_insert_json5(z_loan_mut(config), "connect/endpoints", "[\"tcp/localhost:7447\"]");
  z_owned_session_t s;
  if (z_open(&s, z_move(config), NULL) < 0) { printf("open failed\n"); return 1; }

  z_view_keyexpr_t all, lv;
  z_view_keyexpr_from_str(&all, "**");
  z_view_keyexpr_from_str(&lv, "@ros2_lv/**");

  z_owned_closure_sample_t cb1, cb2;
  z_closure(&cb1, on_sample, NULL, (void *)"DATA");
  z_closure(&cb2, on_sample, NULL, (void *)"LIVE");
  z_owned_subscriber_t sub, lsub;
  z_declare_subscriber(z_loan(s), &sub, z_loan(all), z_move(cb1), NULL);
  z_liveliness_subscriber_options_t lo;
  z_liveliness_subscriber_options_default(&lo);
  lo.history = true;
  z_liveliness_declare_subscriber(z_loan(s), &lsub, z_loan(lv), z_move(cb2), &lo);

  sleep(seconds);
  z_drop(z_move(lsub));
  z_drop(z_move(sub));
  z_drop(z_move(s));
  return 0;
}

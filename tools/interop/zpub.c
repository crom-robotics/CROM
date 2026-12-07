// Publishes std String on /chatter the way rmw_zenoh does, without any ROS code.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "zenoh.h"

#define TYPE "example_interfaces::msg::dds_::String_"
#define HASH "RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b"

int main(int argc, char **argv) {
  int count = argc > 1 ? atoi(argv[1]) : 5;
  z_owned_config_t config;
  z_config_default(&config);
  zc_config_insert_json5(z_loan_mut(config), "mode", "\"client\"");
  zc_config_insert_json5(z_loan_mut(config), "connect/endpoints", "[\"tcp/localhost:7447\"]");
  z_owned_session_t s;
  if (z_open(&s, z_move(config), NULL) < 0) { printf("open failed\n"); return 1; }

  z_id_t zid = z_info_zid(z_loan(s));
  z_owned_string_t zs;
  z_id_to_string(&zid, &zs);
  char id[64];
  snprintf(id, sizeof id, "%.*s", (int)z_string_len(z_loan(zs)), z_string_data(z_loan(zs)));
  printf("zid %s\n", id);

  // Graph: one token for the node, one for its publisher.
  char node_ke[512], pub_ke[1024];
  snprintf(node_ke, sizeof node_ke, "@ros2_lv/0/%s/0/0/NN/%%/%%/crom_talker", id);
  snprintf(pub_ke, sizeof pub_ke, "@ros2_lv/0/%s/0/1/MP/%%/%%/crom_talker/%%chatter/" TYPE "/" HASH "/::,7:,:,:,,", id);
  z_view_keyexpr_t k1, k2, kd;
  z_view_keyexpr_from_str(&k1, node_ke);
  z_view_keyexpr_from_str(&k2, pub_ke);
  z_owned_liveliness_token_t t1, t2;
  if (z_liveliness_declare_token(z_loan(s), &t1, z_loan(k1), NULL) < 0) printf("token 1 failed\n");
  if (z_liveliness_declare_token(z_loan(s), &t2, z_loan(k2), NULL) < 0) printf("token 2 failed\n");

  z_view_keyexpr_from_str(&kd, "0/chatter/" TYPE "/" HASH);
  z_owned_publisher_t pub;
  z_declare_publisher(z_loan(s), &pub, z_loan(kd), NULL);

  uint8_t gid[16];
  for (int i = 0; i < 16; i++) gid[i] = (uint8_t)(0xC0 + i);

  for (int64_t seq = 1; seq <= count; seq++) {
    char text[64];
    int n = snprintf(text, sizeof text, "Hello from CROM: %lld", (long long)seq);
    // CDR little endian: 4-byte header, uint32 length including NUL, bytes.
    uint8_t payload[128] = {0x00, 0x01, 0x00, 0x00};
    uint32_t len = (uint32_t)n + 1;
    memcpy(payload + 4, &len, 4);
    memcpy(payload + 8, text, len);

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    int64_t stamp = (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
    // Attachment: int64 sequence, int64 timestamp, length-prefixed 16-byte GID.
    uint8_t att[33];
    memcpy(att, &seq, 8);
    memcpy(att + 8, &stamp, 8);
    att[16] = 16;
    memcpy(att + 17, gid, 16);

    z_owned_bytes_t zp, za;
    z_bytes_copy_from_buf(&zp, payload, 8 + len);
    z_bytes_copy_from_buf(&za, att, sizeof att);
    z_publisher_put_options_t o;
    z_publisher_put_options_default(&o);
    o.attachment = z_move(za);
    z_publisher_put(z_loan(pub), z_move(zp), &o);
    usleep(500000);
  }
  z_drop(z_move(pub));
  z_drop(z_move(t2));
  z_drop(z_move(t1));
  z_drop(z_move(s));
  return 0;
}

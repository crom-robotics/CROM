// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "crom_zenoh_shim.h"

#include <stdlib.h>
#include <string.h>

#include "zenoh.h"

struct crom_z_session { z_owned_session_t session; };
struct crom_z_publisher { z_owned_publisher_t publisher; };
struct crom_z_token { z_owned_liveliness_token_t token; };

typedef struct {
  crom_z_sample_fn call;
  // Set instead of `call` for subscribers that read the payload themselves.
  crom_z_raw_fn call_raw;
  crom_z_drop_fn drop;
  void *ctx;
} crom_z_closure;

struct crom_z_subscriber { z_owned_subscriber_t subscriber; };

static void on_sample(z_loaned_sample_t *sample, void *arg) {
  crom_z_closure *c = (crom_z_closure *)arg;
  z_view_string_t key;
  z_keyexpr_as_view_string(z_sample_keyexpr(sample), &key);

  const z_loaned_bytes_t *att_bytes = z_sample_attachment(sample);
  z_owned_slice_t att;
  if (att_bytes != NULL) {
    z_bytes_to_slice(att_bytes, &att);
  }

  if (c->call_raw != NULL) {
    const z_loaned_bytes_t *body = z_sample_payload(sample);
    c->call_raw(c->ctx, z_string_data(z_loan(key)), z_string_len(z_loan(key)),
                body, z_bytes_len(body),
                att_bytes != NULL ? z_slice_data(z_loan(att)) : NULL,
                att_bytes != NULL ? z_slice_len(z_loan(att)) : 0,
                z_sample_kind(sample) == Z_SAMPLE_KIND_PUT ? 0 : 1);
    if (att_bytes != NULL) {
      z_drop(z_move(att));
    }
    return;
  }

  z_owned_slice_t payload;
  z_bytes_to_slice(z_sample_payload(sample), &payload);

  c->call(c->ctx, z_string_data(z_loan(key)), z_string_len(z_loan(key)),
          z_slice_data(z_loan(payload)), z_slice_len(z_loan(payload)),
          att_bytes != NULL ? z_slice_data(z_loan(att)) : NULL,
          att_bytes != NULL ? z_slice_len(z_loan(att)) : 0,
          z_sample_kind(sample) == Z_SAMPLE_KIND_PUT ? 0 : 1);

  if (att_bytes != NULL) {
    z_drop(z_move(att));
  }
  z_drop(z_move(payload));
}

size_t crom_z_payload_read(const void *payload, uint8_t *dst, size_t len) {
  z_bytes_reader_t reader = z_bytes_get_reader((const z_loaned_bytes_t *)payload);
  return z_bytes_reader_read(&reader, dst, len);
}

static void on_drop(void *arg) {
  crom_z_closure *c = (crom_z_closure *)arg;
  c->drop(c->ctx);
  free(c);
}

crom_z_session *crom_z_open(const char *const *keys, const char *const *values, size_t n, int *bad_entry) {
  if (bad_entry != NULL) {
    *bad_entry = -1;
  }
  z_owned_config_t config;
  if (z_config_default(&config) < 0) {
    return NULL;
  }
  for (size_t i = 0; i < n; i++) {
    if (zc_config_insert_json5(z_loan_mut(config), keys[i], values[i]) < 0) {
      if (bad_entry != NULL) {
        *bad_entry = (int)i;
      }
      z_drop(z_move(config));
      return NULL;
    }
  }
  crom_z_session *s = (crom_z_session *)malloc(sizeof(crom_z_session));
  if (s == NULL) {
    z_drop(z_move(config));
    return NULL;
  }
  if (z_open(&s->session, z_move(config), NULL) < 0) {
    free(s);
    return NULL;
  }
  return s;
}

void crom_z_close(crom_z_session *s) {
  if (s == NULL) {
    return;
  }
  z_drop(z_move(s->session));
  free(s);
}

int crom_z_zid(const crom_z_session *s, char *out, size_t out_len) {
  z_id_t zid = z_info_zid(z_loan(s->session));
  z_owned_string_t text;
  z_id_to_string(&zid, &text);
  size_t len = z_string_len(z_loan(text));
  int result = -1;
  if (len + 1 <= out_len) {
    memcpy(out, z_string_data(z_loan(text)), len);
    out[len] = '\0';
    result = (int)len;
  }
  z_drop(z_move(text));
  return result;
}

crom_z_publisher *crom_z_declare_publisher(crom_z_session *s, const char *key) {
  z_view_keyexpr_t ke;
  if (z_view_keyexpr_from_str(&ke, key) < 0) {
    return NULL;
  }
  crom_z_publisher *p = (crom_z_publisher *)malloc(sizeof(crom_z_publisher));
  if (p == NULL) {
    return NULL;
  }
  if (z_declare_publisher(z_loan(s->session), &p->publisher, z_loan(ke), NULL) < 0) {
    free(p);
    return NULL;
  }
  return p;
}

int crom_z_put(crom_z_publisher *p, const uint8_t *payload, size_t payload_len,
               const uint8_t *att, size_t att_len) {
  z_owned_bytes_t body;
  if (z_bytes_copy_from_buf(&body, payload, payload_len) < 0) {
    return -1;
  }
  z_publisher_put_options_t options;
  z_publisher_put_options_default(&options);
  z_owned_bytes_t attachment;
  if (att != NULL) {
    if (z_bytes_copy_from_buf(&attachment, att, att_len) < 0) {
      z_drop(z_move(body));
      return -1;
    }
    options.attachment = z_move(attachment);
  }
  return z_publisher_put(z_loan(p->publisher), z_move(body), &options) < 0 ? -1 : 0;
}

void crom_z_undeclare_publisher(crom_z_publisher *p) {
  if (p == NULL) {
    return;
  }
  z_drop(z_move(p->publisher));
  free(p);
}

static crom_z_subscriber *declare(crom_z_session *s, const char *key, int liveliness, int history,
                                  crom_z_sample_fn call, crom_z_raw_fn call_raw, crom_z_drop_fn drop, void *ctx) {
  z_view_keyexpr_t ke;
  crom_z_closure *c = (crom_z_closure *)malloc(sizeof(crom_z_closure));
  crom_z_subscriber *sub = (crom_z_subscriber *)malloc(sizeof(crom_z_subscriber));
  if (c == NULL || sub == NULL || z_view_keyexpr_from_str(&ke, key) < 0) {
    free(c);
    free(sub);
    drop(ctx);
    return NULL;
  }
  c->call = call;
  c->call_raw = call_raw;
  c->drop = drop;
  c->ctx = ctx;
  z_owned_closure_sample_t closure;
  z_closure(&closure, on_sample, on_drop, c);
  z_result_t r;
  if (liveliness) {
    z_liveliness_subscriber_options_t options;
    z_liveliness_subscriber_options_default(&options);
    options.history = history != 0;
    r = z_liveliness_declare_subscriber(z_loan(s->session), &sub->subscriber, z_loan(ke), z_move(closure), &options);
  } else {
    r = z_declare_subscriber(z_loan(s->session), &sub->subscriber, z_loan(ke), z_move(closure), NULL);
  }
  if (r < 0) {
    // zenoh-c already ran the closure's drop, which released c and ctx.
    free(sub);
    return NULL;
  }
  return sub;
}

crom_z_subscriber *crom_z_declare_subscriber(crom_z_session *s, const char *key,
                                             crom_z_sample_fn call, crom_z_drop_fn drop, void *ctx) {
  return declare(s, key, 0, 0, call, NULL, drop, ctx);
}

crom_z_subscriber *crom_z_declare_subscriber_raw(crom_z_session *s, const char *key,
                                                 crom_z_raw_fn call, crom_z_drop_fn drop, void *ctx) {
  return declare(s, key, 0, 0, NULL, call, drop, ctx);
}

crom_z_subscriber *crom_z_declare_liveliness_subscriber(crom_z_session *s, const char *key, int history,
                                                        crom_z_sample_fn call, crom_z_drop_fn drop, void *ctx) {
  return declare(s, key, 1, history, call, NULL, drop, ctx);
}

void crom_z_undeclare_subscriber(crom_z_subscriber *sub) {
  if (sub == NULL) {
    return;
  }
  z_drop(z_move(sub->subscriber));
  free(sub);
}

crom_z_token *crom_z_declare_token(crom_z_session *s, const char *key) {
  z_view_keyexpr_t ke;
  if (z_view_keyexpr_from_str(&ke, key) < 0) {
    return NULL;
  }
  crom_z_token *t = (crom_z_token *)malloc(sizeof(crom_z_token));
  if (t == NULL) {
    return NULL;
  }
  if (z_liveliness_declare_token(z_loan(s->session), &t->token, z_loan(ke), NULL) < 0) {
    free(t);
    return NULL;
  }
  return t;
}

void crom_z_undeclare_token(crom_z_token *t) {
  if (t == NULL) {
    return;
  }
  z_drop(z_move(t->token));
  free(t);
}

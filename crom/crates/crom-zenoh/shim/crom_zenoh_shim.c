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

int crom_z_init_log(const char *filter) { return zc_init_log_from_env_or(filter) < 0 ? -1 : 0; }

crom_z_session *crom_z_open(const char *file, const char *const *keys, const char *const *values, size_t n,
                            int *bad_entry) {
  if (bad_entry != NULL) {
    *bad_entry = -1;
  }
  z_owned_config_t config;
  /* A configuration file (TLS, access control...) first, then the entries over it. */
  if (file != NULL) {
    if (zc_config_from_file(&config, file) < 0) {
      if (bad_entry != NULL) {
        *bad_entry = -2;
      }
      return NULL;
    }
  } else if (z_config_default(&config) < 0) {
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

static void count_zid(const z_id_t *id, void *context) {
  (void)id;
  *(int *)context += 1;
}

int crom_z_routers(const crom_z_session *s) {
  int count = 0;
  z_owned_closure_zid_t closure;
  z_closure_zid(&closure, count_zid, NULL, &count);
  if (z_info_routers_zid(z_loan(s->session), z_move(closure)) < 0) {
    return -1;
  }
  return count;
}

crom_z_publisher *crom_z_declare_publisher(crom_z_session *s, const char *key, int block) {
  z_view_keyexpr_t ke;
  if (z_view_keyexpr_from_str(&ke, key) < 0) {
    return NULL;
  }
  crom_z_publisher *p = (crom_z_publisher *)malloc(sizeof(crom_z_publisher));
  if (p == NULL) {
    return NULL;
  }
  z_publisher_options_t options;
  z_publisher_options_default(&options);
  options.congestion_control = block ? Z_CONGESTION_CONTROL_BLOCK : Z_CONGESTION_CONTROL_DROP;
  if (z_declare_publisher(z_loan(s->session), &p->publisher, z_loan(ke), &options) < 0) {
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

int crom_z_put_lent(crom_z_publisher *p, const uint8_t *payload, size_t payload_len,
                    const uint8_t *att, size_t att_len,
                    void (*released)(void *data, void *context), void *context) {
  z_owned_bytes_t body;
  if (z_bytes_from_buf(&body, (uint8_t *)payload, payload_len, released, context) < 0) {
    /* Zenoh did not take it: said here, so that it is said exactly once. */
    released((void *)payload, context);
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

struct crom_z_queryable { z_owned_queryable_t queryable; };
struct crom_z_query { z_owned_query_t query; };

typedef struct {
  crom_z_query_fn call;
  crom_z_drop_fn drop;
  void *ctx;
} crom_z_query_closure;

static void on_query(z_loaned_query_t *query, void *arg) {
  crom_z_query_closure *c = (crom_z_query_closure *)arg;
  const z_loaned_bytes_t *body = z_query_payload(query);
  const z_loaned_bytes_t *att_bytes = z_query_attachment(query);
  z_owned_slice_t payload;
  z_owned_slice_t att;
  if (body != NULL) {
    z_bytes_to_slice(body, &payload);
  }
  if (att_bytes != NULL) {
    z_bytes_to_slice(att_bytes, &att);
  }
  c->call(c->ctx, query,
          body != NULL ? z_slice_data(z_loan(payload)) : NULL,
          body != NULL ? z_slice_len(z_loan(payload)) : 0,
          att_bytes != NULL ? z_slice_data(z_loan(att)) : NULL,
          att_bytes != NULL ? z_slice_len(z_loan(att)) : 0);
  if (att_bytes != NULL) {
    z_drop(z_move(att));
  }
  if (body != NULL) {
    z_drop(z_move(payload));
  }
}

static void on_query_drop(void *arg) {
  crom_z_query_closure *c = (crom_z_query_closure *)arg;
  c->drop(c->ctx);
  free(c);
}

crom_z_queryable *crom_z_declare_queryable(crom_z_session *s, const char *key,
                                           crom_z_query_fn call, crom_z_drop_fn drop, void *ctx) {
  z_view_keyexpr_t ke;
  crom_z_query_closure *c = (crom_z_query_closure *)malloc(sizeof(crom_z_query_closure));
  crom_z_queryable *q = (crom_z_queryable *)malloc(sizeof(crom_z_queryable));
  if (c == NULL || q == NULL || z_view_keyexpr_from_str(&ke, key) < 0) {
    free(c);
    free(q);
    drop(ctx);
    return NULL;
  }
  c->call = call;
  c->drop = drop;
  c->ctx = ctx;
  z_owned_closure_query_t closure;
  z_closure(&closure, on_query, on_query_drop, c);
  z_queryable_options_t options;
  z_queryable_options_default(&options);
  options.complete = true;
  if (z_declare_queryable(z_loan(s->session), &q->queryable, z_loan(ke), z_move(closure), &options) < 0) {
    // zenoh-c already ran the closure's drop, which released c and ctx.
    free(q);
    return NULL;
  }
  return q;
}

void crom_z_undeclare_queryable(crom_z_queryable *q) {
  if (q == NULL) {
    return;
  }
  z_drop(z_move(q->queryable));
  free(q);
}

crom_z_query *crom_z_query_keep(const void *query) {
  crom_z_query *q = (crom_z_query *)malloc(sizeof(crom_z_query));
  if (q == NULL) {
    return NULL;
  }
  z_query_clone(&q->query, (const z_loaned_query_t *)query);
  return q;
}

int crom_z_query_reply(crom_z_query *q, const char *key, const uint8_t *payload, size_t payload_len,
                       const uint8_t *att, size_t att_len) {
  z_view_keyexpr_t ke;
  if (z_view_keyexpr_from_str(&ke, key) < 0) {
    return -1;
  }
  z_owned_bytes_t body;
  if (z_bytes_copy_from_buf(&body, payload, payload_len) < 0) {
    return -1;
  }
  z_query_reply_options_t options;
  z_query_reply_options_default(&options);
  z_owned_bytes_t attachment;
  if (att != NULL) {
    if (z_bytes_copy_from_buf(&attachment, att, att_len) < 0) {
      z_drop(z_move(body));
      return -1;
    }
    options.attachment = z_move(attachment);
  }
  return z_query_reply(z_loan(q->query), z_loan(ke), z_move(body), &options) < 0 ? -1 : 0;
}

void crom_z_query_drop(crom_z_query *q) {
  if (q == NULL) {
    return;
  }
  z_drop(z_move(q->query));
  free(q);
}

typedef struct {
  crom_z_reply_fn call;
  crom_z_drop_fn drop;
  void *ctx;
} crom_z_reply_closure;

static void on_reply(z_loaned_reply_t *reply, void *arg) {
  crom_z_reply_closure *c = (crom_z_reply_closure *)arg;
  if (!z_reply_is_ok(reply)) {
    const z_loaned_reply_err_t *error = z_reply_err(reply);
    z_owned_slice_t text;
    z_bytes_to_slice(z_reply_err_payload(error), &text);
    c->call(c->ctx, 0, z_slice_data(z_loan(text)), z_slice_len(z_loan(text)), NULL, 0);
    z_drop(z_move(text));
    return;
  }
  const z_loaned_sample_t *sample = z_reply_ok(reply);
  const z_loaned_bytes_t *att_bytes = z_sample_attachment(sample);
  z_owned_slice_t payload;
  z_owned_slice_t att;
  z_bytes_to_slice(z_sample_payload(sample), &payload);
  if (att_bytes != NULL) {
    z_bytes_to_slice(att_bytes, &att);
  }
  c->call(c->ctx, 1, z_slice_data(z_loan(payload)), z_slice_len(z_loan(payload)),
          att_bytes != NULL ? z_slice_data(z_loan(att)) : NULL,
          att_bytes != NULL ? z_slice_len(z_loan(att)) : 0);
  if (att_bytes != NULL) {
    z_drop(z_move(att));
  }
  z_drop(z_move(payload));
}

static void on_reply_drop(void *arg) {
  crom_z_reply_closure *c = (crom_z_reply_closure *)arg;
  c->drop(c->ctx);
  free(c);
}

int crom_z_get(crom_z_session *s, const char *key, const uint8_t *payload, size_t payload_len,
               const uint8_t *att, size_t att_len, uint64_t timeout_ms,
               crom_z_reply_fn call, crom_z_drop_fn drop, void *ctx) {
  return crom_z_ask(s, key, NULL, payload, payload_len, att, att_len, timeout_ms, 0, 0, call, drop, ctx);
}

int crom_z_ask(crom_z_session *s, const char *key, const char *parameters,
                 const uint8_t *payload, size_t payload_len,
                 const uint8_t *att, size_t att_len, uint64_t timeout_ms, int all, int any_key,
                 crom_z_reply_fn call, crom_z_drop_fn drop, void *ctx) {
  z_view_keyexpr_t ke;
  crom_z_reply_closure *c = (crom_z_reply_closure *)malloc(sizeof(crom_z_reply_closure));
  z_owned_bytes_t body;
  if (c == NULL || z_view_keyexpr_from_str(&ke, key) < 0 ||
      z_bytes_copy_from_buf(&body, payload, payload_len) < 0) {
    free(c);
    drop(ctx);
    return -1;
  }
  c->call = call;
  c->drop = drop;
  c->ctx = ctx;
  z_get_options_t options;
  z_get_options_default(&options);
  options.target = all ? Z_QUERY_TARGET_ALL : Z_QUERY_TARGET_ALL_COMPLETE;
  if (any_key) {
    options.accept_replies = Z_REPLY_KEYEXPR_ANY;
  }
  options.consolidation = z_query_consolidation_none();
  options.timeout_ms = timeout_ms;
  options.payload = z_move(body);
  z_owned_bytes_t attachment;
  if (att != NULL) {
    if (z_bytes_copy_from_buf(&attachment, att, att_len) < 0) {
      z_drop(z_move(body));
      free(c);
      drop(ctx);
      return -1;
    }
    options.attachment = z_move(attachment);
  }
  z_owned_closure_reply_t closure;
  z_closure(&closure, on_reply, on_reply_drop, c);
  // On failure zenoh-c already ran the closure's drop, which released c and ctx.
  return z_get(z_loan(s->session), z_loan(ke), parameters != NULL ? parameters : "", z_move(closure),
               &options) < 0 ? -1 : 0;
}

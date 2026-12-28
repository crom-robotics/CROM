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

// Small, stable C surface over libzenohc. zenoh-c types are opaque blobs whose
// size changes between versions; keeping them behind pointers here means the
// Rust side never has to know their layout.

#ifndef CROM_ZENOH_SHIM_H_
#define CROM_ZENOH_SHIM_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct crom_z_session crom_z_session;
typedef struct crom_z_publisher crom_z_publisher;
typedef struct crom_z_subscriber crom_z_subscriber;
typedef struct crom_z_token crom_z_token;
typedef struct crom_z_queryable crom_z_queryable;
// A query kept to be answered later, outside the callback that received it.
typedef struct crom_z_query crom_z_query;

// kind: 0 = put, 1 = delete. att is NULL when the sample has no attachment.
// Pointers are valid only during the call.
typedef void (*crom_z_sample_fn)(void *ctx, const char *key, size_t key_len,
                                 const uint8_t *payload, size_t payload_len,
                                 const uint8_t *att, size_t att_len, int kind);
typedef void (*crom_z_drop_fn)(void *ctx);

// Like crom_z_sample_fn, but the payload is handed over without copying it: read it
// with crom_z_payload_read during the call.
typedef void (*crom_z_raw_fn)(void *ctx, const char *key, size_t key_len,
                              const void *payload, size_t payload_len,
                              const uint8_t *att, size_t att_len, int kind);
// Copies up to len bytes of a payload into dst. Returns how many were copied.
size_t crom_z_payload_read(const void *payload, uint8_t *dst, size_t len);

// Sends Zenoh's log to stdout: RUST_LOG if set and valid, else filter. Returns 0, or <0.
// Later calls change nothing.
int crom_z_init_log(const char *filter);

// Opens a session. keys/values are n pairs of JSON5 config entries.
// Returns NULL on failure; *bad_entry is the index of a rejected entry, or -1.
crom_z_session *crom_z_open(const char *file, const char *const *keys, const char *const *values, size_t n,
                            int *bad_entry);
void crom_z_close(crom_z_session *s);
// Writes the session id as lowercase hex, NUL terminated. Returns its length, or -1.
int crom_z_zid(const crom_z_session *s, char *out, size_t out_len);
/* Number of routers the session is connected to, or -1. */
int crom_z_routers(const crom_z_session *s);

// block != 0: a put waits for room on a congested link (D-175); 0: Zenoh drops it.
crom_z_publisher *crom_z_declare_publisher(crom_z_session *s, const char *key, int block);
int crom_z_put(crom_z_publisher *p, const uint8_t *payload, size_t payload_len,
               const uint8_t *att, size_t att_len);
/* Puts `payload` without copying it (D-115): Zenoh calls `released(payload, context)` once it
 * is done with it, exactly once, also when the put fails. Until then the bytes must stay. */
int crom_z_put_lent(crom_z_publisher *p, const uint8_t *payload, size_t payload_len,
                    const uint8_t *att, size_t att_len,
                    void (*released)(void *data, void *context), void *context);
void crom_z_undeclare_publisher(crom_z_publisher *p);

// drop(ctx) is called exactly once, when the subscriber is gone and no call is running.
// If declaration fails, drop(ctx) is called before returning NULL.
crom_z_subscriber *crom_z_declare_subscriber(crom_z_session *s, const char *key,
                                             crom_z_sample_fn call, crom_z_drop_fn drop, void *ctx);
// Subscriber whose callback reads the payload itself, straight into its destination.
crom_z_subscriber *crom_z_declare_subscriber_raw(crom_z_session *s, const char *key,
                                                 crom_z_raw_fn call, crom_z_drop_fn drop, void *ctx);
// Liveliness subscriber; with history != 0 it first reports the tokens already alive.
crom_z_subscriber *crom_z_declare_liveliness_subscriber(crom_z_session *s, const char *key, int history,
                                                        crom_z_sample_fn call, crom_z_drop_fn drop, void *ctx);
void crom_z_undeclare_subscriber(crom_z_subscriber *sub);

crom_z_token *crom_z_declare_token(crom_z_session *s, const char *key);
void crom_z_undeclare_token(crom_z_token *t);

// A query arrived. `query` and the buffers are valid only during the call; keep the
// query with crom_z_query_keep to answer it later. att is NULL without attachment.
typedef void (*crom_z_query_fn)(void *ctx, const void *query,
                                const uint8_t *payload, size_t payload_len,
                                const uint8_t *att, size_t att_len);
// Declares a complete queryable on a key expression. drop(ctx) is called exactly once,
// also when the declaration fails.
crom_z_queryable *crom_z_declare_queryable(crom_z_session *s, const char *key,
                                           crom_z_query_fn call, crom_z_drop_fn drop, void *ctx);
void crom_z_undeclare_queryable(crom_z_queryable *q);

// Keeps a query beyond its callback. Returns NULL on failure.
crom_z_query *crom_z_query_keep(const void *query);
// Answers a kept query on `key`. Returns 0 on success.
int crom_z_query_reply(crom_z_query *q, const char *key, const uint8_t *payload, size_t payload_len,
                       const uint8_t *att, size_t att_len);
// Lets a kept query go: whoever asked is told that no more answers come.
void crom_z_query_drop(crom_z_query *q);

// An answer to a query: ok != 0 with its payload and attachment, ok == 0 for an error
// answer (the payload is then its text). Pointers are valid only during the call.
typedef void (*crom_z_reply_fn)(void *ctx, int ok, const uint8_t *payload, size_t payload_len,
                                const uint8_t *att, size_t att_len);
// Queries every complete queryable of `key`, without consolidating the answers.
// timeout_ms == 0 is the default of the session. drop(ctx) is called exactly once, when
// no more answers will come (also when the query cannot be sent). Returns 0 on success.
int crom_z_get(crom_z_session *s, const char *key, const uint8_t *payload, size_t payload_len,
               const uint8_t *att, size_t att_len, uint64_t timeout_ms,
               crom_z_reply_fn call, crom_z_drop_fn drop, void *ctx);

// Like crom_z_get, saying more: `parameters` is the text after the `?` of a selector (may
// be NULL), `all` != 0 asks every queryable and not only the complete ones, and `any_key`
// != 0 takes answers on keys other than the one asked.
int crom_z_ask(crom_z_session *s, const char *key, const char *parameters,
                 const uint8_t *payload, size_t payload_len,
                 const uint8_t *att, size_t att_len, uint64_t timeout_ms, int all, int any_key,
                 crom_z_reply_fn call, crom_z_drop_fn drop, void *ctx);

#ifdef __cplusplus
}
#endif

#endif  // CROM_ZENOH_SHIM_H_

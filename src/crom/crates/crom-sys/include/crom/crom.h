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

/* CROM C interface.
 *
 * Components read and write topics as encoded messages (CDR, with its 4-byte
 * header): the language on top brings the message types. It is the boundary
 * the C++ and Python APIs are built on.
 *
 * Rules that hold for every function:
 *  - It returns a status. On failure, crom_last_error() describes it and the
 *    output arguments are left untouched.
 *  - A null pointer where one is required, or text that is not UTF-8, is
 *    CROM_ERR_ARGUMENT, never a crash.
 *  - A handle is used by one thread at a time. Different handles may be used
 *    from different threads.
 *  - Destroying a null handle does nothing.
 */

#ifndef CROM__CROM_H_
#define CROM__CROM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Version of this interface; crom_abi_version() gives the one of the library in use. */
#define CROM_ABI_VERSION 1u

typedef enum crom_status_t
{
  CROM_OK = 0,
  /* A null pointer, text that is not UTF-8, or a value out of range. */
  CROM_ERR_ARGUMENT = 1,
  /* A node, namespace or topic name breaks the ROS naming rules. */
  CROM_ERR_NAME = 2,
  /* Bad ROS_DOMAIN_ID or CROM_SHM_DIR. */
  CROM_ERR_DOMAIN = 3,
  /* The message type is not installed or its definition is invalid. */
  CROM_ERR_TYPE = 4,
  /* The topic exists with another type. */
  CROM_ERR_TYPE_MISMATCH = 5,
  /* The message does not fit in the buffers of the topic. */
  CROM_ERR_TOO_LARGE = 6,
  /* The message could not be encoded (the fill callback failed). */
  CROM_ERR_MESSAGE = 7,
  /* Shared memory failure (for example, no reader place left). */
  CROM_ERR_SHM = 8,
  /* File system failure. */
  CROM_ERR_IO = 9,
  /* A defect inside CROM was contained; the handle involved should be destroyed. */
  CROM_ERR_INTERNAL = 10
} crom_status_t;

/* A component: it appears on the ROS graph as a node. */
typedef struct crom_component_t crom_component_t;
/* A topic open for reading. */
typedef struct crom_in_t crom_in_t;
/* A topic open for writing. */
typedef struct crom_out_t crom_out_t;

/* Settings of one connection. */
typedef struct crom_options_t
{
  /* Largest message in bytes. Writers size their buffers with it. */
  size_t capacity;
  /* How many readers a written topic admits at once. */
  uint32_t max_readers;
  /* History depth announced on the ROS graph. */
  uint32_t depth;
  /* Reliable or best effort, as announced on the ROS graph. */
  bool reliable;
  /* Transient local or volatile, as announced on the ROS graph. */
  bool transient_local;
} crom_options_t;

/* Where a sample comes from. */
typedef struct crom_sample_info_t
{
  /* Sequence number given by its writer, starting at 1. */
  uint64_t seq;
  /* Source timestamp, nanoseconds since the Unix epoch. */
  int64_t stamp_ns;
  /* Which writer of the topic it comes from, among those this input has seen. */
  uint64_t writer;
} crom_sample_info_t;

/* Writes a message into `buffer` (of `capacity` bytes) and returns its size, or a
 * negative number to publish nothing. It must not throw or long-jump. */
typedef int64_t (* crom_fill_fn)(uint8_t * buffer, size_t capacity, void * user);

/* Receives one sample; `data` is only valid during the call. It must not throw or long-jump. */
typedef void (* crom_sample_fn)(
  const uint8_t * data, size_t len, const crom_sample_info_t * info, void * user);

/* Version of the interface the library implements. */
uint32_t crom_abi_version(void);

/* Text of the last failure in this thread; an empty string if there was none.
 * Valid until the next failing call in this thread. Never null. */
const char * crom_last_error(void);

/* 64 KiB messages, 8 readers, ROS default QoS. */
crom_options_t crom_options_default(void);

/* Creates a component in the domain given by the environment (ROS_DOMAIN_ID,
 * CROM_SHM_DIR). `node_namespace` may be null for the root namespace. */
crom_status_t crom_component_create(
  const char * name, const char * node_namespace, crom_component_t ** component);

/* Creates a component in domain `domain_id`, with its shared memory in `shm_dir`
 * (null for the default directory of the domain). */
crom_status_t crom_component_create_in(
  const char * name, const char * node_namespace, uint32_t domain_id, const char * shm_dir,
  crom_component_t ** component);

/* Its inputs and outputs keep working and are destroyed on their own. */
void crom_component_destroy(crom_component_t * component);

/* The description of a type and of every type it uses, as JSON text. Free it with crom_string_free(). */
crom_status_t crom_type_description(crom_component_t * component, const char * ros_type, char ** json);

/* The fields, constants and default values of an installed type and of every type it
 * contains, as JSON text: what a language that builds its message classes at run time
 * needs. Free it with crom_string_free(). */
crom_status_t crom_describe_type(const char * ros_type, char ** json);

/* Frees text returned by this library. */
void crom_string_free(char * text);

/* Connects to a topic for reading. `options` may be null for the defaults.
 * The topic does not need to exist yet. */
crom_status_t crom_connect_in(
  crom_component_t * component, const char * topic, const char * ros_type,
  const crom_options_t * options, crom_in_t ** input);

/* Connects to a topic for writing. `options` may be null for the defaults. */
crom_status_t crom_connect_out(
  crom_component_t * component, const char * topic, const char * ros_type,
  const crom_options_t * options, crom_out_t ** output);

void crom_in_destroy(crom_in_t * input);
void crom_out_destroy(crom_out_t * output);

/* Fully qualified topic name. Valid until the handle is remapped or destroyed. */
const char * crom_in_topic(const crom_in_t * input);
const char * crom_out_topic(const crom_out_t * output);

/* Whether a sample newer than the last one taken is available. */
crom_status_t crom_in_updated(crom_in_t * input, bool * updated);

/* Blocks until crom_in_updated() would be true, for at most `timeout_ns` (negative: no wait). */
crom_status_t crom_in_wait(crom_in_t * input, int64_t timeout_ns, bool * updated);

/* The newest sample, if it has not been taken yet: `*available` tells. `*data` points
 * into shared memory and stays valid and unchanged until the next call on this input. */
crom_status_t crom_in_take(
  crom_in_t * input, const uint8_t ** data, size_t * len, crom_sample_info_t * info,
  bool * available);

/* The newest sample the topic holds, taken before or not. Same validity as crom_in_take(). */
crom_status_t crom_in_latest(
  crom_in_t * input, const uint8_t ** data, size_t * len, crom_sample_info_t * info,
  bool * available);

/* Calls `receive` with the new sample of every writer of the topic, oldest first.
 * `count` (may be null) gets how many there were. */
crom_status_t crom_in_drain(
  crom_in_t * input, crom_sample_fn receive, void * user, size_t * count);

/* Points the input at another topic of the same type. With `wait_ns` >= 0 it only
 * switches once the new topic has data, within that time; `switched` (may be null) tells. */
crom_status_t crom_in_remap(crom_in_t * input, const char * topic, int64_t wait_ns, bool * switched);

/* Whether the topic has a live writer, and how many, as of the last read. */
bool crom_in_has_writer(const crom_in_t * input);
size_t crom_in_writers(const crom_in_t * input);

/* Largest message the topic accepts. */
size_t crom_out_capacity(const crom_out_t * output);

/* Publishes a copy of `data`. `seq` (may be null) gets its sequence number. */
crom_status_t crom_out_set(crom_out_t * output, const uint8_t * data, size_t len, uint64_t * seq);

/* Lends a shared memory buffer to `fill` and publishes what it wrote, without copying it. */
crom_status_t crom_out_set_with(crom_out_t * output, crom_fill_fn fill, void * user, uint64_t * seq);

/* Moves the output to another topic name. */
crom_status_t crom_out_remap(crom_out_t * output, const char * topic);

#ifdef __cplusplus
}
#endif

#endif  /* CROM__CROM_H_ */

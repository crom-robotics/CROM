# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The C interface of CROM (libcrom_c), loaded with ctypes."""

import ctypes
import enum
import math
import os

# The interface this module is written for (Aud-23): it runs with a library 1.M, M >= 14.
ABI_MAJOR, ABI_MINOR = 1, 14


class Status(enum.IntEnum):
    """What went wrong. The values are those of ``crom_status_t``."""

    ARGUMENT = 1
    """An argument is missing, malformed or outside the supported range."""

    NAME = 2
    """A name violates the ROS naming rules."""

    DOMAIN = 3
    """The domain identifier or shared-memory directory is invalid."""

    TYPE = 4
    """The message type is unavailable or its definition is invalid."""

    TYPE_MISMATCH = 5
    """The existing endpoint uses a different message type."""

    TOO_LARGE = 6
    """The message exceeds the capacity of the topic's buffers."""

    MESSAGE = 7
    """Message encoding or decoding failed."""

    SHM = 8
    """The shared-memory operation failed, such as when every reader slot is occupied."""

    IO = 9
    """A file-system or other input/output operation failed."""

    INTERNAL = 10
    """CROM contained an internal failure. Release the affected handle."""

    UNANSWERED = 11
    """A request received no answer within its deadline."""

    WOULD_BLOCK = 12
    """The caller or execution context requires an operation that can finish without waiting."""

    TRANSFORM = 13
    """The requested transform between frames was unavailable."""

    CLOSED = 14
    """The handle is closed, or the system seal forbids the operation."""

    ACTIVITY = 15
    """A port was assigned to or used by an activity that does not own it."""

    MODE = 16
    """The requested system mode or its mode controller is unavailable."""

    POISONED = 17
    """An interrupted update left the guarded state requiring recovery."""

    LOST = 18
    """One or more service answers were overwritten before the client read them."""


class Error(Exception):
    """Every failure of the CROM API. ``status`` says what kind it is."""

    def __init__(self, status, text):
        super().__init__(text)
        self.status = Status(status)


class Sized(ctypes.Structure):
    """A struct of the C interface that starts with its size (Aud-23): set when it is made,
    so that the library reads and writes no more of it than this module knows."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.size = ctypes.sizeof(self)


def sized_array(cls, count):
    """`count` structs of `cls` for the library to write, each with its size set."""
    array = (cls * count)()
    for item in array:
        item.size = ctypes.sizeof(cls)
    return array


def at(pointer, i):
    """The `i`-th of a list the library gives: stepped by the size of its first (Aud-23),
    which may be larger than the struct this module knows."""
    first = pointer[0]
    return type(first).from_address(ctypes.addressof(first) + i * first.size)


class COptions(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('capacity', ctypes.c_size_t),
        ('max_readers', ctypes.c_uint32),
        ('depth', ctypes.c_uint32),
        ('reliable', ctypes.c_bool),
        ('transient_local', ctypes.c_bool),
        ('local', ctypes.c_bool),
        ('history', ctypes.c_uint32),
        ('wait_free_readers', ctypes.c_uint32),
        ('fixed', ctypes.c_bool),
        ('integrity', ctypes.c_bool),
        ('valid_for_ns', ctypes.c_uint64),
        ('wait_free', ctypes.c_bool),
    ]


class CSampleInfo(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('seq', ctypes.c_uint64),
        ('stamp_ns', ctypes.c_int64),
        ('writer', ctypes.c_uint64),
        # What the input was bound to when it gave it (1.14, D-166).
        ('generation', ctypes.c_uint64),
        # Messages of the same writer lost just before it (1.14, D-171).
        ('lost', ctypes.c_uint64),
    ]


class CGoalId(ctypes.Structure):
    _fields_ = [('bytes', ctypes.c_uint8 * 16)]


class CSchedule(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('period_ns', ctypes.c_int64),
        ('deadline_ns', ctypes.c_int64),
        ('max_cycles', ctypes.c_uint64),
        ('handle_signals', ctypes.c_bool),
        ('pin_cpu', ctypes.c_bool),
        ('realtime', ctypes.c_int32),
        ('cpu', ctypes.c_uint32),
        ('start_state', ctypes.c_int32),
        ('managed', ctypes.c_bool),
        ('on_miss', ctypes.c_int32),
        ('miss_after', ctypes.c_uint32),
        ('miss_within', ctypes.c_uint32),
        ('on_stale', ctypes.c_int32),
        ('stale_after', ctypes.c_uint32),
        ('budget_ns', ctypes.c_int64),
        ('stuck_after_ns', ctypes.c_int64),
        ('on_stuck', ctypes.c_int32),
        ('on_daemon_lost', ctypes.c_int32),
        ('daemon_lost_after_ns', ctypes.c_int64),
        ('on_alloc', ctypes.c_int32),
        ('lifecycle_services', ctypes.c_int32),
        ('run_flags', ctypes.c_uint32),
        ('at_most_ns', ctypes.c_int64),
        ('priority', ctypes.c_int32),
        ('offset_ns', ctypes.c_int64),
    ]


class CTick(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('kind', ctypes.c_int32),
        ('stop', ctypes.c_int32),
        ('cycle', ctypes.c_uint64),
        ('now_ns', ctypes.c_int64),
        ('late_ns', ctypes.c_int64),
        ('time_reset', ctypes.c_int32),
        ('mode_changed', ctypes.c_int32),
        ('deadline_misses', ctypes.c_uint64),
        ('skipped', ctypes.c_uint64),
    ]


class CRunReport(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('stop', ctypes.c_int32),
        ('steps', ctypes.c_uint64),
        ('held', ctypes.c_uint64),
        ('deadline_misses', ctypes.c_uint64),
        ('skipped', ctypes.c_uint64),
        ('max_step_ns', ctypes.c_int64),
        ('max_late_ns', ctypes.c_int64),
        ('realtime_priority', ctypes.c_int32),
        ('budget_overruns', ctypes.c_uint64),
        ('allocations', ctypes.c_uint64),
        ('name', ctypes.c_char * 256),
        ('withheld', ctypes.c_uint64),
    ]


TICK_STEP, TICK_HELD, TICK_STOP, TICK_TRANSITION, TICK_REST = 0, 1, 2, 3, 4

class CTicket(ctypes.Structure):
    """crom_ticket_t."""

    _fields_ = [('client', ctypes.c_uint64), ('seq', ctypes.c_uint64)]


class CParamValue(ctypes.Structure):
    """crom_param_value_t."""

    _fields_ = [
        ('type', ctypes.c_uint8),
        ('bool_value', ctypes.c_uint8),
        ('integer_value', ctypes.c_int64),
        ('double_value', ctypes.c_double),
        ('string_value', ctypes.c_char_p),
        ('array', ctypes.c_void_p),
        ('count', ctypes.c_size_t),
    ]


class CTransform(ctypes.Structure):
    """crom_transform_t."""

    _fields_ = [('translation', ctypes.c_double * 3), ('rotation', ctypes.c_double * 4)]


class CStampedTransform(ctypes.Structure):
    """crom_stamped_transform_t."""

    _fields_ = [
        ('transform', CTransform), ('stamp_ns', ctypes.c_int64), ('extrapolated', ctypes.c_bool)]


class CVector3(ctypes.Structure):
    """crom_vector3_t."""

    _fields_ = [('x', ctypes.c_double), ('y', ctypes.c_double), ('z', ctypes.c_double)]


class CQuaternion(ctypes.Structure):
    """crom_quaternion_t."""

    _fields_ = [('x', ctypes.c_double), ('y', ctypes.c_double), ('z', ctypes.c_double),
                ('w', ctypes.c_double)]


class CWrench(ctypes.Structure):
    """crom_wrench_t."""

    _fields_ = [('force', CVector3), ('torque', CVector3)]


class CCovariance(ctypes.Structure):
    """crom_covariance_t."""

    _fields_ = [('values', ctypes.c_double * 36)]


class CPoseWithCovariance(ctypes.Structure):
    """crom_pose_with_covariance_t."""

    _fields_ = [('pose', CTransform), ('covariance', CCovariance)]


class CVelocity(ctypes.Structure):
    """crom_velocity_t."""

    _fields_ = [('linear', CVector3), ('angular', CVector3), ('stamp_ns', ctypes.c_int64)]


class CParamOptions(Sized):
    """crom_param_options_t."""

    _fields_ = [
        ('size', ctypes.c_size_t),
        ('description', ctypes.c_char_p),
        ('read_only', ctypes.c_uint8),
        ('has_range', ctypes.c_uint8),
        ('required', ctypes.c_uint8),
        ('min', ctypes.c_double),
        ('max', ctypes.c_double),
    ]


SAMPLE_FN = ctypes.CFUNCTYPE(
    None, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(CSampleInfo), ctypes.c_void_p)

# Accepts (CROM_OK) or refuses one sample of crom_in_drain_each (1.14, D-166): crom_decode_fn.
DECODE_FN = ctypes.CFUNCTYPE(
    ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(CSampleInfo), ctypes.c_void_p)

TRANSITION_FN = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_int32)
# The code of an event loop and its stop (1.14, D-178): crom_serve_fn, crom_stop_fn.
SERVE_FN = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p)
STOP_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
# Writes a message into a buffer the library lends: crom_fill_fn.
FILL_FN = ctypes.CFUNCTYPE(ctypes.c_int64, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p)

# One message, encoded: crom_bytes_fn.
BytesFn = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p)

# The code of a step of a chain or an activity (D-87): crom_step_fn.
RATE_FN = ctypes.CFUNCTYPE(ctypes.c_double, ctypes.c_void_p)
QUIET_FN = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p)
DROP_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
STEP_FN = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(CTick))
# Answers one request of crom_server_serve (1.13, D-163): crom_answer_fn.
ANSWER_FN = ctypes.CFUNCTYPE(
    ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p)
# Decides on one goal of crom_action_server_accept (1.13, D-163): crom_decide_fn.
DECIDE_FN = ctypes.CFUNCTYPE(
    ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_bool))

# Kinds of crom_port_t.
PORT_IN, PORT_OUT = 1, 2
PORT_SHARED_READER, PORT_SHARED_WRITER = 3, 4
PORT_MAILBOX_RECEIVER, PORT_MAILBOX_SENDER = 5, 6
# Servers as ports of an activity on requests (1.10, D-161).
PORT_SERVER, PORT_ACTION_SERVER, PORT_GOALS_SERVER = 7, 8, 9
# crom_run_flag_t (1.10, D-161): when an activity runs besides its clock, and where.
RUN_ON_NEW_DATA, RUN_ON_REQUEST, RUN_WITHOUT_CLOCK, RUN_IN_CALLING_THREAD = 1, 2, 4, 8
# crom_lifecycle_services_t (1.8, D-157; BY_START 1.13, D-163).
LIFECYCLE_SERVICES_OFFERED, LIFECYCLE_SERVICES_NOT_OFFERED, LIFECYCLE_SERVICES_BY_START = 1, 2, 3


class CPort(ctypes.Structure):
    _fields_ = [('kind', ctypes.c_int32), ('handle', ctypes.c_void_p)]


class CStage(Sized):
    _fields_ = [
        ('size', ctypes.c_size_t),
        ('component', ctypes.c_void_p),
        ('cycle', ctypes.c_char_p),
        ('period_ns', ctypes.c_int64),
        ('deadline_ns', ctypes.c_int64),
        ('start_state', ctypes.c_int32),
        ('ports', ctypes.POINTER(CPort)),
        ('port_count', ctypes.c_size_t),
        ('step', STEP_FN),
        ('transition', TRANSITION_FN),
        ('user', ctypes.c_void_p),
        # Triggers of its chain (1.2, D-144): those it may raise, those that make it run.
        ('raises', ctypes.POINTER(ctypes.c_void_p)),
        ('raises_count', ctypes.c_size_t),
        ('on', ctypes.POINTER(ctypes.c_void_p)),
        ('on_count', ctypes.c_size_t),
        ('at_most_every_ns', ctypes.c_int64),
        # Rates asked each time the component becomes active (1.4, D-147).
        ('rate', RATE_FN),
        ('at_most_rate', RATE_FN),
        # It also runs on the data of its own inputs (1.9, D-156).
        ('on_new_data', ctypes.c_bool),
    ]


def _load():
    name = 'libcrom_c.so.0'
    # The loader's own search first; then next to the packages of the ROS environment,
    # for a process whose library path was not set up (an IDE, a service).
    candidates = [name]
    for variable in ('AMENT_PREFIX_PATH', 'CONDA_PREFIX'):
        for prefix in os.environ.get(variable, '').split(os.pathsep):
            if prefix:
                candidates.append(os.path.join(prefix, 'lib', name))
    failure = None
    for candidate in candidates:
        try:
            return ctypes.CDLL(candidate)
        except OSError as error:
            failure = failure or error
    raise ImportError(f'cannot load the CROM library ({name}): {failure}')


def _declare(lib):
    c = ctypes
    void_p, char_p, size_t = c.c_void_p, c.c_char_p, c.c_size_t
    out_ptr = c.POINTER(void_p)
    signatures = {
        'crom_abi_major': (c.c_uint32, []),
        'crom_abi_minor': (c.c_uint32, []),
        'crom_options_default': (c.c_int, [c.POINTER(COptions)]),
        'crom_last_error': (char_p, []),
        'crom_component_create': (c.c_int, [char_p, char_p, out_ptr]),
        'crom_component_create_in': (c.c_int, [char_p, char_p, c.c_uint32, char_p, out_ptr]),
        'crom_component_follow': (c.c_int, [void_p, void_p]),
        'crom_component_follow_with': (c.c_int, [void_p, void_p, TRANSITION_FN, void_p]),
        'crom_component_transition': (
            c.c_int, [void_p, c.c_int32, TRANSITION_FN, void_p, c.POINTER(c.c_bool)]),
        'crom_component_state': (c.c_int, [void_p, c.POINTER(c.c_int32)]),
        'crom_component_name': (c.c_char_p, [void_p]),
        'crom_state_name': (c.c_char_p, [c.c_int32]),
        'crom_transition_name': (c.c_char_p, [c.c_int32]),
        'crom_component_namespace': (c.c_char_p, [void_p]),
        'crom_component_mode_epoch': (c.c_uint32, [void_p]),
        'crom_observe_component': (c.c_int, [void_p, char_p, out_ptr, void_p]),
        'crom_observed_free': (None, [void_p]),
        'crom_topic_watch_create': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_topic_watch_look': (c.c_int, [void_p, void_p]),
        'crom_topic_watch_destroy': (None, [void_p]),
        'crom_manager_create': (c.c_int, [void_p, c.c_int64, out_ptr]),
        'crom_manager_destroy': (None, [void_p]),
        'crom_manager_transition': (c.c_int, [void_p, char_p, c.c_int32, out_ptr]),
        'crom_manager_system_view': (c.c_int, [void_p, char_p, char_p, out_ptr]),
        'crom_manager_set_parameters': (c.c_int, [void_p, char_p, void_p, void_p, size_t, out_ptr]),
        'crom_asked_outcome': (c.c_int, [void_p, c.POINTER(c.c_int32), c.POINTER(c.c_int32), void_p]),
        'crom_asked_wait': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_int32), c.POINTER(c.c_int32), void_p, void_p]),
        'crom_asked_destroy': (None, [void_p]),
        'crom_component_create_with': (c.c_int, [
            char_p, char_p, c.POINTER(c.c_char_p), c.c_size_t, out_ptr]),
        'crom_component_destroy': (None, [void_p]),
        'crom_describe_type': (c.c_int, [char_p, c.POINTER(void_p)]),
        'crom_string_free': (None, [void_p]),
        'crom_clock_pin': (c.c_int, [char_p]),
        'crom_clock_pinned': (c.c_int, [c.POINTER(void_p)]),
        'crom_clock_restart': (c.c_int, [c.POINTER(c.c_uint32), c.POINTER(c.c_uint32)]),
        'crom_type_definition': (c.c_int, [char_p, c.POINTER(void_p)]),
        'crom_types_installed': (c.c_int, [c.POINTER(void_p)]),
        'crom_system_view': (c.c_int, [void_p, char_p, char_p, c.POINTER(void_p)]),
        'crom_system_watch_create': (c.c_int, [void_p, out_ptr]),
        'crom_system_watch_look': (c.c_int, [void_p, c.POINTER(void_p)]),
        'crom_system_watch_graph': (c.c_int, [void_p, c.c_bool, c.POINTER(void_p)]),
        'crom_system_watch_usage': (c.c_int, [void_p, c.POINTER(void_p)]),
        'crom_system_watch_destroy': (None, [void_p]),
        'crom_remote_ports': (c.c_int, [void_p, void_p, void_p]),
        'crom_remote_remap': (c.c_int, [char_p, void_p, c.c_size_t, c.c_int64, c.c_int64, void_p, void_p, void_p]),
        'crom_remote_reset': (c.c_int, [char_p, c.c_int64, void_p, void_p, void_p]),
        'crom_remote_check': (c.c_int, [char_p, void_p, c.c_size_t, c.c_int64, c.c_int64, void_p, void_p, void_p]),
        'crom_remote_free': (None, [void_p]),
        'crom_modes_create': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_modes_destroy': (None, [void_p]),
        'crom_modes_status': (c.c_int, [void_p, void_p, void_p]),
        'crom_modes_history': (c.c_int, [void_p, c.c_size_t, void_p, void_p, void_p]),
        'crom_modes_answer_free': (None, [void_p]),
        'crom_modes_set': (c.c_int, [void_p, char_p, char_p, out_ptr]),
        'crom_mode_request_outcome': (c.c_int, [void_p, c.POINTER(c.c_int32), void_p, void_p, c.POINTER(c.c_int32)]),
        'crom_mode_request_wait': (c.c_int, [
            void_p, c.c_int64, c.POINTER(c.c_int32), void_p, void_p, c.POINTER(c.c_int32), void_p]),
        'crom_mode_request_destroy': (None, [void_p]),
        'crom_connect_in': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_connect_out': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_in_destroy': (None, [void_p]),
        'crom_out_destroy': (None, [void_p]),
        'crom_in_topic': (char_p, [void_p]),
        'crom_out_topic': (char_p, [void_p]),
        'crom_in_updated': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_in_age': (c.c_int, [void_p, c.POINTER(c.c_int64), c.POINTER(c.c_bool)]),
        'crom_in_wait': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_in_fresh': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_in_expired': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_in_take': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(CSampleInfo),
            c.POINTER(c.c_bool)]),
        'crom_in_latest': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(CSampleInfo),
            c.POINTER(c.c_bool)]),
        'crom_in_drain': (c.c_int, [void_p, SAMPLE_FN, void_p, c.POINTER(size_t)]),
        'crom_in_drain_each': (c.c_int, [void_p, DECODE_FN, void_p, c.POINTER(size_t)]),
        'crom_in_settle': (c.c_int, [void_p, c.c_bool, c.POINTER(CSampleInfo), c.POINTER(c.c_bool)]),
        'crom_duration_ns': (c.c_int, [c.c_double, char_p, c.POINTER(c.c_int64)]),
        'crom_in_remap': (c.c_int, [void_p, char_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_in_has_writer': (c.c_bool, [void_p]),
        'crom_in_writers': (size_t, [void_p]),
        'crom_in_refused': (c.c_uint64, [void_p]),
        'crom_in_invalid_times': (c.c_uint64, [void_p]),
        'crom_in_lost': (c.c_uint64, [void_p]),
        'crom_in_busy': (c.c_uint64, [void_p]),
        'crom_server_lost': (c.c_uint64, [void_p]),
        'crom_client_lost': (c.c_uint64, [void_p]),
        'crom_in_max_age': (c.c_int64, [void_p]),
        'crom_out_capacity': (size_t, [void_p]),
        'crom_out_readers': (size_t, [void_p]),
        'crom_out_set': (c.c_int, [void_p, char_p, size_t, c.POINTER(c.c_uint64)]),
        'crom_out_set_with': (c.c_int, [void_p, FILL_FN, void_p, c.POINTER(c.c_uint64)]),
        'crom_out_remap': (c.c_int, [void_p, char_p]),
        'crom_in_set_max_age': (c.c_int, [void_p, c.c_int64]),
        'crom_cycle_create': (c.c_int, [void_p, c.POINTER(CSchedule), out_ptr]),
        'crom_cycle_create_named': (c.c_int, [void_p, char_p, c.POINTER(CSchedule), out_ptr]),
        'crom_cycle_destroy': (None, [void_p]),
        'crom_cycle_begin': (c.c_int, [void_p, c.POINTER(void_p), size_t, c.POINTER(CTick)]),
        'crom_cycle_begin_within': (c.c_int, [
            void_p, void_p, c.POINTER(void_p), size_t, c.POINTER(CTick)]),
        'crom_cycle_end': (c.c_int, [void_p, c.POINTER(void_p), size_t]),
        'crom_cycle_stop': (c.c_int, [void_p]),
        'crom_cycle_transition_done': (c.c_int, [void_p, c.c_bool]),
        'crom_cycle_report': (c.c_int, [void_p, c.POINTER(CRunReport)]),
        'crom_log': (c.c_int, [void_p, c.c_int32, char_p]),
        'crom_log_n': (c.c_int, [void_p, c.c_int32, char_p, c.c_size_t]),
        'crom_log_set_level': (c.c_int, [void_p, c.c_int32]),
        'crom_monotonic_ns': (c.c_uint64, []),
        'crom_cycle_trace': (c.c_int, [void_p, char_p, c.c_uint64, c.c_uint64]),
        'crom_serve': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_server_destroy': (None, [void_p]),
        'crom_server_take': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(CTicket),
            c.POINTER(c.c_bool)]),
        'crom_server_reply': (c.c_int, [void_p, c.POINTER(CTicket), char_p, size_t]),
        'crom_server_wait': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_server_serve': (c.c_int, [
            void_p, ANSWER_FN, void_p, c.POINTER(size_t), c.POINTER(void_p)]),
        'crom_reply_set': (c.c_int, [void_p, char_p, size_t]),
        'crom_client_create': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_client_destroy': (None, [void_p]),
        'crom_client_ready': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_client_call': (c.c_int, [void_p, char_p, size_t, c.POINTER(c.c_uint64)]),
        'crom_client_take': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_uint64),
            c.POINTER(c.c_bool)]),
        'crom_client_wait': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_client_answer': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool)]),
        'crom_in_step': (c.c_bool, []),
        'crom_service_timeout': (c.c_int64, []),
        'crom_action_timeout': (c.c_int64, []),
        'crom_client_ask': (c.c_int, [
            void_p, char_p, size_t, c.c_int64, c.POINTER(void_p), c.POINTER(size_t), void_p]),
        'crom_client_call_wait': (c.c_int, [
            void_p, char_p, size_t, c.c_int64, c.POINTER(void_p), c.POINTER(size_t),
            c.POINTER(c.c_bool)]),
        'crom_serve_action': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_action_server_destroy': (None, [void_p]),
        'crom_action_server_when_busy': (c.c_int, [void_p, c.c_int32]),
        'crom_action_server_poll': (c.c_int, [void_p]),
        'crom_action_server_offer': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool)]),
        'crom_action_server_decide': (c.c_int, [void_p, c.c_bool]),
        'crom_action_server_accept': (c.c_int, [
            void_p, DECIDE_FN, void_p, c.POINTER(c.c_bool), c.POINTER(void_p)]),
        'crom_action_server_goal': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool),
            c.POINTER(c.c_bool)]),
        'crom_action_server_stop_requested': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_action_server_feedback': (c.c_int, [void_p, char_p, size_t]),
        'crom_action_server_finish': (c.c_int, [void_p, c.c_int32, char_p, size_t]),
        'crom_serve_action_goals': (c.c_int, [void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_goals_server_destroy': (None, [void_p]),
        'crom_goals_server_poll': (c.c_int, [void_p]),
        'crom_goals_server_take_goal': (c.c_int, [
            void_p, c.POINTER(CGoalId), c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool)]),
        'crom_goals_server_decide': (c.c_int, [void_p, c.POINTER(CGoalId), c.c_bool]),
        'crom_goals_server_status': (c.c_int, [void_p, c.POINTER(CGoalId), c.POINTER(c.c_int32)]),
        'crom_goals_server_take_cancel': (c.c_int, [
            void_p, c.POINTER(CGoalId), c.POINTER(c.c_bool)]),
        'crom_goals_server_pursued': (c.c_int, [
            void_p, c.POINTER(CGoalId), size_t, c.POINTER(size_t)]),
        'crom_goals_server_feedback': (c.c_int, [void_p, c.POINTER(CGoalId), char_p, size_t]),
        'crom_goals_server_finish': (c.c_int, [
            void_p, c.POINTER(CGoalId), c.c_int32, char_p, size_t]),
        'crom_action_client_create': (c.c_int, [
            void_p, char_p, char_p, c.POINTER(COptions), out_ptr]),
        'crom_action_client_destroy': (None, [void_p]),
        'crom_action_client_ready': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_action_client_send': (c.c_int, [void_p, char_p, size_t]),
        'crom_action_client_feedback': (c.c_int, [
            void_p, c.c_bool, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool)]),
        'crom_action_client_result': (c.c_int, [
            void_p, c.POINTER(c.c_int32), c.POINTER(void_p), c.POINTER(size_t),
            c.POINTER(c.c_bool)]),
        'crom_action_client_busy': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_action_client_stop': (c.c_int, [void_p]),
        'crom_action_client_wait': (c.c_int, [void_p, c.c_int64, c.POINTER(c.c_bool)]),
        'crom_action_client_ask': (c.c_int, [
            void_p, char_p, size_t, c.c_int64, BytesFn, void_p, c.POINTER(c.c_int32),
            c.POINTER(void_p), c.POINTER(size_t), void_p]),
        'crom_param_declare': (c.c_int, [
            void_p, char_p, c.POINTER(CParamValue), c.POINTER(CParamOptions), out_ptr]),
        'crom_param_destroy': (None, [void_p]),
        'crom_param_get': (c.c_int, [void_p, c.POINTER(CParamValue)]),
        'crom_param_updated': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_param_set': (c.c_int, [void_p, c.POINTER(CParamValue)]),
        'crom_param_given': (c.c_int, [void_p, char_p, c.POINTER(c.c_bool)]),
        'crom_component_serve_parameters': (c.c_int, [void_p]),
        'crom_component_parameter_names': (c.c_int, [void_p, out_ptr]),
        'crom_param_find': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_component_freeze_parameters': (c.c_int, [void_p, char_p]),
        'crom_now_ns': (c.c_int, [void_p, c.POINTER(c.c_int64)]),
        'crom_cycle_lead': (c.c_int, [void_p, void_p]),
        'crom_tf_create': (c.c_int, [void_p, out_ptr]),
        'crom_tf_create_for': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_tf_destroy': (None, [void_p]),
        'crom_tf_update': (c.c_int, [void_p]),
        'crom_tf_at': (c.c_int, [void_p, char_p, char_p, c.c_int64, c.POINTER(CStampedTransform)]),
        'crom_tf_latest': (c.c_int, [void_p, char_p, char_p, c.POINTER(CStampedTransform)]),
        'crom_tf_at_through': (c.c_int, [
            void_p, char_p, c.c_int64, char_p, c.c_int64, char_p, c.POINTER(CStampedTransform)]),
        'crom_tf_set_future_extrapolation': (c.c_int, [void_p, c.c_int64]),
        'crom_tf_set_extrapolation_window': (c.c_int, [void_p, c.c_int64]),
        'crom_tf_set_cache': (c.c_int, [void_p, c.c_int64]),
        'crom_tf_set': (c.c_int, [
            void_p, char_p, char_p, c.c_int64, c.POINTER(CTransform), c.c_bool, c.POINTER(c.c_bool)]),
        'crom_tf_broadcaster_create': (c.c_int, [void_p, out_ptr]),
        'crom_tf_broadcaster_create_with': (c.c_int, [void_p, c.POINTER(COptions), out_ptr]),
        'crom_tf_broadcaster_destroy': (None, [void_p]),
        'crom_tf_send': (c.c_int, [void_p, char_p, char_p, c.c_int64, c.POINTER(CTransform)]),
        'crom_tf_send_static': (c.c_int, [void_p, char_p, char_p, c.POINTER(CTransform)]),
        'crom_transform_then': (c.c_int, [
            c.POINTER(CTransform), c.POINTER(CTransform), c.POINTER(CTransform)]),
        'crom_transform_inverse': (c.c_int, [c.POINTER(CTransform), c.POINTER(CTransform)]),
        'crom_transform_apply': (c.c_int, [c.POINTER(CTransform), c.POINTER(c.c_double * 3)]),
        'crom_transform_from_xy_yaw': (c.c_int, [
            c.c_double, c.c_double, c.c_double, c.POINTER(CTransform)]),
        'crom_transform_yaw': (c.c_double, [c.POINTER(CTransform)]),
        'crom_transform_rotate': (CVector3, [CTransform, CVector3]),
        'crom_transform_quaternion': (CQuaternion, [CTransform, CQuaternion]),
        'crom_transform_wrench': (CWrench, [CTransform, CWrench]),
        'crom_transform_covariance': (CCovariance, [CTransform, CCovariance]),
        'crom_transform_pose_with_covariance': (CPoseWithCovariance, [CTransform, CPoseWithCovariance]),
        'crom_tf_velocity': (c.c_int, [
            void_p, char_p, char_p, char_p, CVector3, char_p, c.c_int64, c.c_int64, c.POINTER(CVelocity)]),
        'crom_init': (c.c_int, [c.c_int, c.POINTER(char_p)]),
        'crom_ok': (c.c_bool, []),
        'crom_shutdown': (c.c_int, [char_p]),
        'crom_why': (c.c_int, [c.POINTER(c.c_int32), c.POINTER(c.c_int32), c.POINTER(void_p)]),
        'crom_schedule_hz': (c.c_int, [c.c_double, c.POINTER(CSchedule)]),
        'crom_schedule_at_most_hz': (c.c_int, [c.POINTER(CSchedule), c.c_double]),
        'crom_schedule_every': (c.c_int, [c.c_int64, c.POINTER(CSchedule)]),
        'crom_schedule_check': (c.c_int, [c.POINTER(CSchedule)]),
        'crom_schedule_set': (c.c_int, [c.POINTER(CSchedule), c.c_int32, c.c_int64]),
        'crom_rate_create_hz': (c.c_int, [c.c_double, out_ptr]),
        'crom_rate_create': (c.c_int, [c.c_int64, out_ptr]),
        'crom_rate_sleep': (c.c_int, [void_p]),
        'crom_rate_missed': (c.c_uint64, [void_p]),
        'crom_rate_period_ns': (c.c_int64, [void_p]),
        'crom_rate_destroy': (None, [void_p]),
        'crom_throttle_create': (c.c_int, [c.c_int64, out_ptr]),
        'crom_throttle_allow': (c.c_bool, [void_p]),
        'crom_throttle_destroy': (None, [void_p]),
        'crom_shutdown_clear': (None, []),
        'crom_chain_create': (c.c_int, [char_p, c.POINTER(CSchedule), out_ptr]),
        'crom_chain_add': (c.c_int, [void_p, c.POINTER(CStage)]),
        'crom_chain_run': (c.c_int, [void_p, c.POINTER(CRunReport), c.POINTER(CRunReport), size_t]),
        'crom_chain_destroy': (None, [void_p]),
        'crom_chain_trigger': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_trigger_raise': (c.c_int, [void_p]),
        'crom_chain_trigger_on': (c.c_int, [void_p, char_p, c.POINTER(char_p), c.c_size_t, out_ptr]),
        'crom_chain_trigger_on_ports': (c.c_int, [void_p, char_p, c.POINTER(void_p), c.c_size_t, out_ptr]),
        'crom_trigger_watch': (c.c_int, [void_p, c.POINTER(void_p), c.c_size_t]),
        'crom_trigger_fired': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_trigger_has_new': (c.c_int, [void_p, c.c_size_t, c.POINTER(c.c_bool)]),
        'crom_trigger_has_new_topic': (c.c_int, [void_p, char_p, c.POINTER(c.c_bool)]),
        'crom_trigger_destroy': (None, [void_p]),
        'crom_activity_create': (c.c_int, [
            void_p, char_p, c.POINTER(CSchedule), c.POINTER(CStage), out_ptr]),
        'crom_activity_destroy': (None, [void_p]),
        'crom_event_loop_create': (c.c_int, [void_p, char_p, char_p, SERVE_FN, STOP_FN, void_p, out_ptr]),
        'crom_event_loop_destroy': (None, [void_p]),
        'crom_activity_set_step': (c.c_int, [void_p, c.POINTER(CStage)]),
        'crom_activity_on_new_data_of': (c.c_int, [void_p, c.POINTER(void_p), c.c_size_t]),
        'crom_activity_on_topics': (c.c_int, [void_p, c.POINTER(char_p), c.c_size_t]),
        'crom_chain_add_on_request': (c.c_int, [void_p, c.POINTER(CStage)]),
        'crom_component_schedule': (c.c_int, [void_p, c.POINTER(CSchedule), c.POINTER(CStage), out_ptr]),
        'crom_run': (c.c_int, [
            void_p, c.c_int32, TRANSITION_FN, void_p, c.POINTER(void_p), size_t,
            c.POINTER(void_p), size_t, c.POINTER(CRunReport), size_t]),
        'crom_run_components': (c.c_int, [
            c.POINTER(void_p), size_t, c.POINTER(void_p), size_t, c.POINTER(void_p), size_t,
            c.POINTER(CRunReport), size_t]),
        'crom_component_start_in': (c.c_int, [void_p, c.c_int32]),
        'crom_component_on_transition': (c.c_int, [void_p, TRANSITION_FN, void_p]),
        'crom_component_trigger': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_component_guarded': (c.c_int, [void_p, char_p, out_ptr]),
        'crom_step_stop': (c.c_int, [void_p]),
        'crom_component_when_quiet': (c.c_int, [void_p, QUIET_FN, DROP_FN, void_p]),
        'crom_component_in_quiet': (c.c_int, [void_p, QUIET_FN, void_p, c.c_int64]),
        'crom_transition_fail': (c.c_int, [char_p]),
        'crom_ns_add': (c.c_int64, [c.c_int64, c.c_int64]),
        'crom_ns_sub': (c.c_int64, [c.c_int64, c.c_int64]),
        'crom_ns_scale': (c.c_int, [c.c_int64, c.c_double, c.POINTER(c.c_int64)]),
        'crom_ns_from_seconds': (c.c_int, [c.c_double, c.POINTER(c.c_int64)]),
        'crom_ns_to_msg': (c.c_int, [c.c_int64, c.POINTER(c.c_int32), c.POINTER(c.c_uint32)]),
        'crom_ns_from_msg': (c.c_int64, [c.c_int32, c.c_uint32]),
        'crom_step_trace': (c.c_int, [void_p, char_p, c.c_uint64, c.c_uint64]),
        'crom_type_room': (c.c_int, [char_p, char_p, size_t, c.POINTER(size_t)]),
        'crom_shared_create': (c.c_int, [char_p, size_t, out_ptr]),
        'crom_shared_writer': (c.c_int, [void_p, out_ptr]),
        'crom_shared_reader': (c.c_int, [void_p, out_ptr]),
        'crom_shared_publish': (c.c_int, [void_p, char_p, size_t, c.POINTER(c.c_uint64)]),
        'crom_shared_get': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_uint64), c.POINTER(c.c_bool)]),
        'crom_shared_begin': (c.c_int, [void_p, c.POINTER(c.c_uint32)]),
        'crom_shared_commit': (c.c_int, [void_p, c.POINTER(c.c_uint64)]),
        'crom_shared_pin': (c.c_int, [
            void_p, c.POINTER(c.c_uint32), c.POINTER(c.c_uint64), c.POINTER(c.c_bool)]),
        'crom_shared_destroy': (None, [void_p]),
        'crom_shared_writer_destroy': (None, [void_p]),
        'crom_shared_reader_destroy': (None, [void_p]),
        'crom_mailbox_create': (c.c_int, [char_p, size_t, size_t, out_ptr]),
        'crom_mailbox_sender': (c.c_int, [void_p, out_ptr]),
        'crom_mailbox_receiver': (c.c_int, [void_p, out_ptr]),
        'crom_mailbox_send': (c.c_int, [void_p, char_p, size_t, c.POINTER(c.c_bool)]),
        'crom_mailbox_take': (c.c_int, [
            void_p, c.POINTER(void_p), c.POINTER(size_t), c.POINTER(c.c_bool)]),
        'crom_mailbox_claim': (c.c_int, [
            void_p, c.POINTER(c.c_uint64), c.POINTER(c.c_uint32), c.POINTER(c.c_bool)]),
        'crom_mailbox_commit': (c.c_int, [void_p, c.c_uint64]),
        'crom_mailbox_peek': (c.c_int, [void_p, c.POINTER(c.c_uint32), c.POINTER(c.c_bool)]),
        'crom_mailbox_release': (c.c_int, [void_p, c.POINTER(c.c_bool)]),
        'crom_mailbox_destroy': (None, [void_p]),
        'crom_mailbox_sender_destroy': (None, [void_p]),
        'crom_mailbox_receiver_destroy': (None, [void_p]),
        'crom_testing_domain_create': (c.c_int, [c.POINTER(void_p), c.POINTER(c.c_uint32)]),
        'crom_testing_fake_daemon_create': (c.c_int, [char_p, c.c_uint32, out_ptr]),
        'crom_testing_fake_daemon_destroy': (None, [void_p]),
    }
    for name, (result, arguments) in signatures.items():
        function = getattr(lib, name)
        function.restype = result
        function.argtypes = arguments


lib = _load()
_declare(lib)
if lib.crom_abi_major() != ABI_MAJOR or lib.crom_abi_minor() < ABI_MINOR:
    raise ImportError(
        f'the CROM library implements interface {lib.crom_abi_major()}.{lib.crom_abi_minor()}, '
        f'but this module was written for interface {ABI_MAJOR}.{ABI_MINOR}')


def fail_transition(error):
    """Tell the core that code for a transition failed with ``error`` (an exception): the
    transition is not made, the error processing of ROS 2 follows, and the run that drives it
    ends with this error."""
    text = f'{type(error).__name__}: {error}'.encode('utf-8', 'replace').replace(b'\0', b' ')
    lib.crom_transition_fail(text)


def check(status):
    """Turn a failed call of the C interface into an exception."""
    if status != 0:
        raise Error(status, lib.crom_last_error().decode('utf-8', 'replace'))


def text(value, what):
    """Text argument for the C interface; anything that is not text is refused here."""
    if not isinstance(value, str):
        raise Error(Status.ARGUMENT, f'{what} must be a string, not {type(value).__name__}')
    if '\0' in value:
        raise Error(Status.ARGUMENT, f'{what} contains a NUL character')
    return value.encode('utf-8')


def describe_type(ros_type):
    """JSON description of an installed message type."""
    pointer = ctypes.c_void_p()
    check(lib.crom_describe_type(text(ros_type, 'the type'), ctypes.byref(pointer)))
    try:
        return ctypes.string_at(pointer).decode('utf-8')
    finally:
        lib.crom_string_free(pointer)


def taken_text(pointer):
    """A text the library gave (freed here): what crom_string_free() takes back."""
    try:
        return ctypes.string_at(pointer).decode('utf-8')
    finally:
        lib.crom_string_free(pointer)


def duration(seconds, what):
    """How long something lasts (valid_for, max_age, periods, deadlines), in seconds, to the
    nanoseconds of the library: converted and judged by the core, the same in every language
    (D-166): negative, NaN, infinite, or under half a nanosecond but not zero is an error."""
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
        raise Error(Status.ARGUMENT, f'{what} must be a number of seconds')
    nanoseconds = ctypes.c_int64()
    check(lib.crom_duration_ns(float(seconds), what.encode(), ctypes.byref(nanoseconds)))
    return nanoseconds.value


def ns(seconds, what):
    """Seconds of a wait to the nanoseconds of the library, as they are: whether they make
    sense is the library's to say (D-118); infinite is no limit. Durations: duration()."""
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or math.isnan(seconds):
        raise Error(Status.ARGUMENT, f'{what} must be a number of seconds')
    # Beyond 64 bits it saturates: a wait of float('inf') is CROM_WAIT_FOREVER.
    nanoseconds = seconds * 1e9
    if nanoseconds >= 2**63:
        return 2**63 - 1
    if nanoseconds <= -2**63:
        return -2**63
    return int(round(nanoseconds))

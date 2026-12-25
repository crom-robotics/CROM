#!/usr/bin/env python3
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

"""A cell of the matrix of D-173 in Python: `matrix_cell.py <feature> <model>`."""

import os
import sys
import time

import crom

String = crom.message('std_msgs/msg/String')
AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
Fibonacci = crom.action('example_interfaces/action/Fibonacci')


class Feature:
    """What a feature puts in the step; the model decides how the step runs."""

    clock = 20.0
    two_steps = False

    def __init__(self):
        self.inputs, self.outputs, self.data, self.servers, self.on = [], [], [], [], []
        self.helper_outputs, self.helper_raises = [], []
        self.ports_of, self.topics_of = None, None
        self.rate = None
        self.start = None
        self.out = None

    def ports(self, cell, ctx):
        pass

    def step(self, cycle):
        pass

    def helper(self, cycle):
        pass

    def on_transition(self, name):
        print(f'T {name}', flush=True)
        return True

    def before_run(self, cell):
        pass

    def say(self, text):
        self.out.set(String(data=text))


def text_of(message):
    return None if message is None else message.data


class Topic(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.inputs = [self.input]

    def step(self, cycle):
        value = text_of(self.input.get())
        if value is not None:
            self.say(f'echo {value}')


class Drain(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.inputs = [self.input]

    def step(self, cycle):
        for message, _ in self.input.drain():
            self.say(f'got {message.data}')


class Service(Feature):
    def ports(self, cell, ctx):
        self.server = cell.serve(AddTwoInts, '/m/add')
        self.outputs = [self.server]

    def step(self, cycle):
        self.server.serve(lambda r: AddTwoInts.Response(sum=r.a + r.b))


class Action(Feature):
    def ports(self, cell, ctx):
        self.server = cell.serve_action(Fibonacci, '/m/fib')
        self.outputs = [self.server]
        self.sequence = []

    def step(self, cycle):
        goal = self.server.goal()
        if goal is None:
            return
        if self.server.started:
            self.sequence = [0, 1]
        if len(self.sequence) > goal.order:
            self.server.succeed(Fibonacci.Result(sequence=self.sequence[:goal.order + 1]))
        else:
            self.server.feedback(Fibonacci.Feedback(sequence=list(self.sequence)))
            self.sequence.append(self.sequence[-1] + self.sequence[-2])


class Parameter(Feature):
    def ports(self, cell, ctx):
        self.gain = cell.param('gain', 1.0)

    def step(self, cycle):
        self.say(f'gain {self.gain.get()}')


class RateParam(Feature):
    clock = 50.0

    def ports(self, cell, ctx):
        self.param = cell.param('rate', 5.0)
        self.rate = self.param.get

    def step(self, cycle):
        self.say(f'tick {cycle.now.nanoseconds}')


class Tf(Feature):
    def ports(self, cell, ctx):
        self.tf = cell.tf()

    def step(self, cycle):
        found = self.tf.latest('odom', 'base')
        if found is not None:
            self.say(f'tf {found.transform.translation[0]:.3f}')


class TfView(Feature):
    def ports(self, cell, ctx):
        self.tf = cell.tf()

    def step(self, cycle):
        first = self.tf.latest('odom', 'base')
        time.sleep(0.12)
        second = self.tf.latest('odom', 'base')
        if first is not None and second is not None:
            self.say(f'view {first.transform.translation[0]:.3f} {second.transform.translation[0]:.3f}')


class Lifecycle(Feature):
    def __init__(self):
        super().__init__()
        self.start = 'inactive'
        self.steps = 0

    def before_run(self, cell):
        # By hand, before the run: the component's own code makes it.
        cell.transition('configure')

    def step(self, cycle):
        self.steps += 1
        self.say(f'active {self.steps}')


class LifecycleError(Feature):
    def on_transition(self, name):
        print(f'T {name}', flush=True)
        if name == 'configure':
            raise RuntimeError('no device')
        return True

    def step(self, cycle):
        self.say('stepped')


class Modes(Feature):
    def before_run(self, cell):
        self.modes = cell.modes()
        self.steps = 0

    def step(self, cycle):
        self.steps += 1
        if self.steps == 5:
            self.modes.set('degraded', 'the matrix')
            self.say('asked degraded')
        if self.steps > 5 and cycle.mode_changed:
            self.say('mode_changed')


class SharedState(Feature):
    two_steps = True

    def ports(self, cell, ctx):
        state, notices = crom.Shared('state'), crom.Mailbox('notices', 64)
        self.writer, self.reader = state.writer(), state.reader()
        self.sender, self.receiver = notices.sender(), notices.receiver()
        self.inputs = [self.reader, self.receiver]
        self.helper_outputs = [self.writer, self.sender]
        self.count = 0

    def helper(self, cycle):
        self.count += 1
        self.writer.publish(f's{self.count}')
        self.sender.send(f'n{self.count}')

    def step(self, cycle):
        value = self.reader.get()
        if value is not None:
            self.say(f'shared {value}')
        for notice in self.receiver.drain():
            self.say(f'notice {notice}')


class TriggerData(Feature):
    clock = 1.0

    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.inputs = [self.input]
        self.data = [self.input]

    def step(self, cycle):
        value = text_of(self.input.get())
        if value is not None:
            self.say(f'seen {value}')


class TriggerPort(Feature):
    clock = 1.0

    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.ports_of = [self.input]

    def step(self, cycle):
        for message, _ in self.input.drain():
            self.say(f'seen {message.data}')


class TriggerTopic(TriggerPort):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.topics_of = ['/m/in']


class TriggerNamed(Feature):
    clock = 1.0
    two_steps = True

    def ports(self, cell, ctx):
        self.news = ctx.trigger('news')
        self.on = [self.news]
        self.helper_raises = [self.news]
        self.count = 0

    def helper(self, cycle):
        self.news.raise_()

    def step(self, cycle):
        self.count += 1
        self.say(f'woken {self.count}')


class TriggerRequest(Service):
    clock = 1.0

    def ports(self, cell, ctx):
        super().ports(cell, ctx)
        self.servers = [self.server]
        self.outputs = []


class MaxAge(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.input.max_age = 0.2
        self.inputs = [self.input]

    def step(self, cycle):
        value = self.input.get()
        age = cycle.now - self.input.info.stamp
        self.say(f'fresh {text_of(value)} {age.nanoseconds // 1_000_000}')


class ValidFor(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.inputs = [self.input]

    def step(self, cycle):
        # Held once the message expired: a step never sees it after that.
        self.say(f'valid {text_of(self.input.get())} {cycle.now.nanoseconds}')


class Integrity(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in', crom.Options(integrity=True))
        self.inputs = [self.input]

    def step(self, cycle):
        self.say(f'integrity {text_of(self.input.get())} {self.input.refused}')


class Acceptance(Feature):
    def ports(self, cell, ctx):
        self.input = cell.connect_in(String, '/m/in')
        self.inputs = [self.input]

    def step(self, cycle):
        value = text_of(self.input.get())
        if value is not None:
            self.say(f'accept {value} {self.input.refused} {self.input.info.seq}')


FEATURES = {
    'topic': Topic, 'drain': Drain, 'service': Service, 'action': Action, 'parameter': Parameter,
    'rate_param': RateParam, 'tf': Tf, 'tf_view': TfView, 'lifecycle': Lifecycle,
    'lifecycle_error': LifecycleError, 'modes': Modes, 'shared': SharedState,
    'trigger_data': TriggerData, 'trigger_port': TriggerPort, 'trigger_topic': TriggerTopic,
    'trigger_named': TriggerNamed, 'trigger_request': TriggerRequest, 'max_age': MaxAge,
    'valid_for': ValidFor, 'integrity': Integrity, 'acceptance': Acceptance,
}


class OfComponent:
    """What a feature makes that depends on the model: triggers of the component."""

    def __init__(self, cell):
        self.cell = cell

    def trigger(self, name):
        return self.cell.trigger(name)


class OfChain:
    """Triggers of a chain."""

    def __init__(self, chain):
        self.chain = chain

    def trigger(self, name):
        return self.chain.trigger(name)


def make(feature, cell):
    """The report output, the feature's ports, its start and its code for transitions."""
    feature.cell = cell
    feature.out = cell.connect_out(String, '/m/out', crom.Options(history=64))
    if feature.start:
        cell.start_in(feature.start)


def wake(feature, extra):
    """The schedule of the step of the feature, as keywords of activity() and schedule()."""
    keywords = dict(inputs=feature.inputs, outputs=[feature.out, *feature.outputs],
                    on_new_data=list(feature.data) + extra, on_request=feature.servers, on=feature.on)
    if feature.ports_of:
        keywords['on_new_data_of'] = feature.ports_of
    if feature.topics_of:
        keywords['on_topics'] = feature.topics_of
    if feature.rate is not None:
        keywords['hz_from'] = feature.rate
    if feature.clock < 20:
        # What wakes it besides a slow clock wakes it at most 20 times a second.
        keywords['at_most'] = 20.0
    return keywords


def model_run(feature):
    cell = crom.Component('cell')
    feature.ports(cell, OfComponent(cell))
    make(feature, cell)
    cell.on_transition = feature.on_transition
    feature.before_run(cell)
    keywords = {k: v for k, v in wake(feature, []).items() if k not in ('outputs',) and v}
    return cell.run(feature.step, hz=feature.clock, **keywords)


class CellNode(crom.Component):
    """The class form (D-157, D-174): step() and on_transition() of the class."""

    def __init__(self, feature, tick):
        super().__init__('cell')
        self.feature = feature
        feature.ports(self, OfComponent(self))
        make(feature, self)
        extra = []
        if tick:
            self.tick = self.connect_in(String, '/m/tick')
            extra = [self.tick]
        keywords = wake(feature, extra)
        if not tick:
            keywords['hz'] = feature.clock
        self.schedule(**keywords)

    def step(self, cycle):
        self.feature.step(cycle)

    def on_transition(self, name):
        return self.feature.on_transition(name)


def model_schedule(feature):
    cell = CellNode(feature, tick=False)
    feature.before_run(cell)
    return cell.run()


def model_on_data_calling(feature):
    cell = CellNode(feature, tick=True)
    feature.before_run(cell)
    return cell.run()


def two_activities(feature, calling, tick):
    cell = crom.Component('cell')
    feature.ports(cell, OfComponent(cell))
    make(feature, cell)
    cell.on_transition = feature.on_transition
    extra = [cell.connect_in(String, '/m/tick')] if tick else []
    keywords = wake(feature, extra)
    if not tick:
        keywords['hz'] = feature.clock
    cell.activity('work', feature.step, in_calling_thread=calling, **keywords)
    cell.activity('beat', feature.helper, hz=10.0, outputs=feature.helper_outputs, raises=feature.helper_raises)
    feature.before_run(cell)
    return crom.run(cell)


def model_activity(feature):
    return two_activities(feature, calling=False, tick=False)


def model_calling_thread(feature):
    return two_activities(feature, calling=True, tick=False)


def model_on_data(feature):
    return two_activities(feature, calling=False, tick=True)


def model_chain(feature):
    cell, head = crom.Component('cell'), crom.Component('head')
    rate = max(feature.clock, 10.0)
    chain = crom.Chain('line', hz=rate)
    feature.ports(cell, OfChain(chain))
    make(feature, cell)
    cell.on_transition = feature.on_transition
    # A component of the run has its main cycles there: its step in the chain has a name.
    stage = dict(inputs=[*feature.inputs, *feature.servers, feature.out, *feature.outputs], cycle='line')
    if feature.data:
        stage['on_new_data'] = True
    on = list(feature.on)
    if feature.ports_of:
        on.append(chain.trigger_on_ports('data', feature.ports_of))
    if feature.topics_of:
        on.append(chain.trigger_on('data', feature.topics_of))
    if on:
        stage['on'] = on
    if feature.servers:
        stage['on_request'] = True
    if feature.rate is not None:
        stage['hz'] = feature.rate
    elif feature.clock < rate:
        stage['hz'] = feature.clock
    chain.add(head, feature.helper, [*feature.helper_outputs], raises=feature.helper_raises, cycle='line')
    chain.add(cell, feature.step, **stage)
    feature.before_run(cell)
    return crom.run(cell, head, chain)


MODELS = {
    'run': model_run, 'schedule': model_schedule, 'activity': model_activity,
    'calling_thread': model_calling_thread, 'chain': model_chain, 'on_data': model_on_data,
    'on_data_calling': model_on_data_calling,
}


def check_table():
    """Every feature and model of matrix.yaml has its code here (generate.py writes the list)."""
    generated = os.environ.get('MATRIX_GENERATED')
    if not generated:
        return
    sys.path.insert(0, generated)
    import matrix_table
    missing = set(matrix_table.FEATURES) - set(FEATURES) | set(matrix_table.MODELS) - set(MODELS)
    if missing:
        raise SystemExit(f'matrix_cell.py: no code for {sorted(missing)} of matrix.yaml')


def main():
    check_table()
    feature_name, model_name = sys.argv[1], sys.argv[2]
    crom.init()
    feature = FEATURES[feature_name]()
    try:
        reports = MODELS[model_name](feature)
    except Exception as error:  # noqa: BLE001
        if feature_name != 'lifecycle_error':
            raise
        print(f'END {error}', flush=True)
        print(f'STATE {feature.cell.state}', flush=True)
        return 0
    print(f'REPORT {reports}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())

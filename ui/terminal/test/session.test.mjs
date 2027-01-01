import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createInterface} from 'node:readline';
import {fileURLToPath} from 'node:url';
import {test} from 'node:test';
import http from 'node:http';
import {Client} from '../src/client.mjs';
import {Controller} from '../src/controller.mjs';
import {Chat} from '../src/app.mjs';
import {Transcript} from '../src/view.mjs';

async function fixture(t) {
  const child = spawn('python', ['-u', '-m', 'ui.terminal.test.service'], {
    cwd: fileURLToPath(new URL('../../../', import.meta.url)), stdio: ['pipe', 'pipe', 'pipe'],
  });
  let errors = '';
  child.stdin.on('error', () => {});
  child.stderr.on('data', bytes => { errors += bytes; });
  const lines = createInterface({input: child.stdout})[Symbol.asyncIterator]();
  const next = async () => {
    const value = await lines.next();
    if (value.done) throw new Error(`Test service stopped: ${errors}`);
    return JSON.parse(value.value);
  };
  t.after(async () => {
    if (child.exitCode === null) {
      const exited = once(child, 'exit'); child.stdin.end('{"op":"stop"}\n');
      const timeout = setTimeout(() => child.kill('SIGKILL'), 2000);
      await exited; clearTimeout(timeout);
    }
  });
  const {endpoint} = await next();
  return {client: await Client.fromFile(endpoint),
    call: async data => { child.stdin.write(JSON.stringify(data) + '\n'); return next(); }};
}

async function until(client, condition) {
  for (let i = 0; i < 200; i++) {
    const {state} = await client.snapshot();
    if (condition(state)) return state;
    await new Promise(resolve => setTimeout(resolve, 10));
  }
  throw new Error('Session state did not converge.');
}

test('Pi client shares the real owner queue, events, interruption and reconnect', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const view = new Transcript();
  const controller = new Controller(client, view, 'pi-client');
  await controller.refresh();
  const first = await controller.send('Inspect the block');
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: first.id, data: {}}});
  const other = new Client(client.origin, client.token);
  t.after(() => other.close());
  const second = await other.command('enqueue', {client_id: 'browser', request_id: 'b', text: 'Put it in the bowl'});
  let state = await until(client, s => s.active === first.id && s.messages.length === 2);
  assert.equal(state.messages[1].status, 'queued');
  await call({op: 'frame', frame: {kind: 'text_delta', turn_id: first.id, data: {item_id: 'answer', text: 'Inspecting **camera**'}}});
  await call({op: 'frame', frame: {kind: 'item', turn_id: first.id, data: {item_id: 'tool', kind: 'tool', text: 'read image', phase: 'completed', output: 'frame saved\nline 2\nline 3\nline 4\nline 5'}}});
  for (let i = 0; i < 100 && view.tools.size === 0; i++) {
    await controller.refresh(); await new Promise(resolve => setTimeout(resolve, 5));
  }
  assert.equal(view.tools.size, 1);
  // Folded: the first three output lines and a count of the rest; /tools opens it all.
  let rendered = view.render(80).join('\n');
  assert.match(rendered, /Inspecting/);
  assert.match(rendered, /⎿ .*frame saved/);
  assert.match(rendered, /line 3/);
  assert.doesNotMatch(rendered, /line 4/);
  assert.match(rendered, /\+2 lines \(\/tools\)/);
  view.toggleTool(`${first.id}:tool`);
  rendered = view.render(80).join('\n');
  assert.match(rendered, /line 5/);
  assert.doesNotMatch(rendered, /\+2 lines/);
  await client.command('interrupt', {message_id: first.id});
  await call({op: 'frame', frame: {kind: 'turn_finished', turn_id: first.id, data: {status: 'interrupted'}}});
  // As in a coding agent's own terminal: the interrupt stops the turn, and
  // the queued message goes next without a resume.
  state = await until(client, s => s.active === second.id);
  assert.equal(state.paused, false);
  client.close();
  const reconnected = new Controller(other, new Transcript(), 'reconnected');
  await reconnected.refresh();
  assert.equal(reconnected.state.messages.length, 2);
  const {writes} = await call({op: 'writes'});
  assert.deepEqual(writes.filter(w => w.submit).map(w => w.submit), [first.id, second.id]);
  assert.equal(writes.filter(w => w.interrupt).length, 1);
});

test('refresh after a send cannot reuse a snapshot taken before acceptance', async () => {
  let release;
  const barrier = new Promise(resolve => { release = resolve; });
  let messages = [], snapshots = 0;
  const client = {
    async snapshot() {
      const state = {messages: [...messages]};
      if (++snapshots === 1) await barrier;
      return {state};
    },
    async events() { return []; },
    async command(op, message) { messages.push(message); return message; },
  };
  const controller = new Controller(client, {snapshot() {}, event() {}});
  const poll = controller.refresh();
  await controller.send('Inspect only');
  const afterSend = controller.refresh();
  release();
  await Promise.all([poll, afterSend]);
  assert.equal(controller.state.messages[0]?.text, 'Inspect only');
  assert.equal(snapshots, 2);
});

test('a failed earlier poll does not prevent the next refresh', async () => {
  let reject;
  const barrier = new Promise((resolve, fail) => { reject = fail; });
  let snapshots = 0;
  const client = {
    async snapshot() {
      if (++snapshots === 1) await barrier;
      return {state: {messages: []}};
    },
    async events() { return []; },
  };
  const controller = new Controller(client, {snapshot() {}, event() {}});
  const failed = assert.rejects(controller.refresh(), /offline/);
  const next = controller.refresh();
  reject(new Error('offline'));
  await Promise.all([failed, next]);
  assert.equal(snapshots, 2);
  assert.deepEqual(controller.state.messages, []);
});

test('events accepted after a snapshot wait for its next consistent state', async () => {
  const view = new Transcript();
  const active = {id: 'active', text: 'Inspect', status: 'running'};
  const extra = {id: 'extra', text: 'New camera configuration', status: 'steering', joined: 'active'};
  let delivered = false;
  const before = {seq: 1, kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
    item_id: 'before', kind: 'message', text: 'Before the update', phase: 'completed'}}};
  const records = [before,
    {seq: 2, kind: 'agent_event', data: {kind: 'steer_delivered', turn_id: 'active', data: {message_id: 'extra'}}},
    {seq: 3, kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
      item_id: 'after', kind: 'message', text: 'After the update', phase: 'completed'}}}];
  const client = {
    async snapshot() { return {cursor: delivered ? 3 : 1, state: {messages: [active,
      {...extra, status: delivered ? 'steered' : 'steering'}]}}; },
    async events(after) { return records.filter(record => record.seq > after); },
  };
  const controller = new Controller(client, view);
  await controller.refresh();
  assert.equal(controller.cursor, 1);
  assert.doesNotMatch(view.render(80).join('\n'), /After the update/);
  delivered = true;
  await controller.refresh();
  const rendered = view.render(80).join('\n');
  assert.ok(rendered.indexOf('Before the update') < rendered.indexOf('New camera configuration'));
  assert.ok(rendered.indexOf('New camera configuration') < rendered.indexOf('After the update'));
  assert.equal(controller.cursor, 3);
});

test('lost send acknowledgement retries the same ID without duplicate execution', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  t.after(() => client.close());
  const realCommand = client.command.bind(client);
  let loseReply = true;
  client.command = async (...args) => {
    const result = await realCommand(...args);
    if (loseReply) { loseReply = false; throw new Error('Lost acknowledgement after server acceptance'); }
    return result;
  };
  const controller = new Controller(client, new Transcript(), 'ack-client');
  await assert.rejects(controller.send('Inspect once'), /Lost acknowledgement/);
  const requestId = controller.pending.request_id;
  await assert.rejects(controller.send('Do not duplicate'), /last message arrived/);
  const result = await controller.retry();
  assert.equal(result.request_id, requestId);
  const {state} = await client.snapshot();
  assert.equal(state.messages.length, 1);
  const {writes} = await call({op: 'writes'});
  assert.equal(writes.filter(w => w.submit).length, 1);
});

test('client rejects remote endpoints and does not follow redirects', async t => {
  for (const url of ['https://127.0.0.1:1234', 'http://example.com:1234', 'http://127.0.0.1:1234/path', 'http://user@127.0.0.1:1234']) {
    assert.throws(() => new Client(url, 'token'), /local HTTP/);
  }
  let hits = 0;
  const server = http.createServer((req, res) => {
    hits++; res.writeHead(302, {'Location': 'http://example.com', 'Content-Type': 'application/json'}); res.end('{"error":"redirect"}');
  }).listen(0, '127.0.0.1');
  await once(server, 'listening'); t.after(() => server.close());
  const client = new Client(`http://127.0.0.1:${server.address().port}`, 'test');
  t.after(() => client.close());
  await assert.rejects(client.snapshot(), /redirect/);
  assert.equal(hits, 1);
});

class Terminal {
  columns = 80;
  rows = 24;
  kittyProtocolActive = false;
  output = '';
  start(input, resize) { this.input = input; this.resize = resize; }
  stop() { this.stopped = true; }
  write(data) { this.output += data; }
  async drainInput() {}
  moveBy() {}
  hideCursor() {}
  showCursor() {}
  clearLine() {}
  clearFromCursor() {}
  clearScreen() {}
  setTitle() {}
  setProgress() {}
}

test('settings distinguish pending requests, native rejection and later confirmation', async () => {
  const state = {messages: [], requests: {}, connected: true, closed: false, settings: {model: 'old'}};
  const records = [];
  const publish = (kind, data) => records.push({seq: records.length + 1, kind: 'agent_event', data: {kind, data}});
  let reject = false;
  const client = {
    async snapshot() { return {state, cursor: records.length}; },
    async events(after) { return records.filter(event => event.seq > after); }, close() {},
    async command(operation, {setting, value}) {
      if (reject) publish('setting_rejected', {setting, value, reason: 'native model unavailable'});
    },
  };
  const chat = new Chat(client, {terminal: new Terminal()});
  try {
    assert.equal(await chat.configure('model', 'new'), false);
    assert.equal(state.settings.model, 'old');
    assert.match(chat.notice.render(100).join(''), /Updating model/);
    state.settings.model = 'new';
    publish('setting', {setting: 'model', value: 'new'});
    await chat.refresh();
    assert.match(chat.notice.render(100).join(''), /Model changed to new/);
    assert.doesNotMatch(chat.notice.render(100).join(''), /Waiting|Selected/);
    reject = true;
    await assert.rejects(chat.configure('model', 'unavailable'), /native model unavailable/);
    assert.doesNotMatch(chat.notice.render(100).join(''), /Model changed to unavailable/);
  } finally { chat.stop(); }
});

test('Pi keyboard editor submits, queues, interrupts on Escape or Ctrl+C and detaches', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  assert.equal(typeof terminal.input, 'function');
  // Exercise Pi's own input handling, not Chat.submit directly.
  terminal.input('Inspect'); terminal.input('\r');
  let state = await until(client, s => !!s.active);
  const id = state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: id, data: {}}});
  while (chat.busy) await new Promise(r => setTimeout(r, 5));
  terminal.input('Then wait'); terminal.input('\r');
  await until(client, s => s.messages.length === 2);
  while (chat.busy) await new Promise(r => setTimeout(r, 5));
  // Escape stops the turn at once, as in a coding agent's own terminal.
  terminal.input('\x1b');
  assert.equal(chat.panel, null);
  await until(client, s => s.messages[0].cancel_requested);
  await call({op: 'frame', frame: {kind: 'turn_finished', turn_id: id, data: {status: 'interrupted'}}});
  // ...and what was queued goes next.
  await until(client, s => s.messages[1].status === 'dispatching' || s.messages[1].status === 'running');
  const second = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: second, data: {}}});
  await chat.refresh();
  terminal.input('Keep this draft');
  chat.busy = true;
  terminal.input('\x03');
  await until(client, s => s.messages[1].cancel_requested);
  assert.equal(chat.editor.getText(), 'Keep this draft');
  assert.equal(chat.done, false);
  chat.busy = false;
  await call({op: 'frame', frame: {kind: 'turn_finished', turn_id: second, data: {status: 'interrupted'}}});
  await until(client, s => !s.active);
  await chat.refresh();
  terminal.input('\x03');
  assert.equal(chat.editor.getText(), '');
  assert.equal(chat.done, false);
  const observer = new Client(client.origin, client.token);
  t.after(() => observer.close());
  terminal.input('\x04');
  assert.equal(chat.done, false);
  terminal.input('\x04');
  await running;
  state = (await observer.snapshot()).state;
  assert.equal(state.closed, false);
  assert.equal(state.paused, false);
  assert.equal(terminal.stopped, true);
});

test('queued edits and question replies use the existing owner contracts', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20, history: true});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Inspect');
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: id, data: {}}});
  await chat.submit('Later');
  await chat.submit('/queue');
  terminal.input('\r'); await new Promise(r => setTimeout(r, 10));
  terminal.input('\x1b[B'); terminal.input('\r'); await new Promise(r => setTimeout(r, 10));
  terminal.input('\x15'); terminal.input('Inspect only'); terminal.input('\r');
  await until(client, s => s.messages[1].text === 'Inspect only');
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: id, data: {
    request_id: 'q', questions: [{id: 'target', text: 'Which target?', choices: ['cup', 'bowl']}]}}});
  await until(client, s => !!s.requests.q);
  await chat.refresh();
  terminal.input('\x1b[B'); terminal.input('\r'); await new Promise(r => setTimeout(r, 10));
  // Answers are collected, then explicitly confirmed.
  assert.equal((await call({op: 'writes'})).writes.filter(w => w.reply).length, 0);
  terminal.input('\x1b[B'); terminal.input('\r');
  await until(client, s => s.requests.q?.status !== 'pending');
  assert.deepEqual((await call({op: 'writes'})).writes.find(w => w.reply), {reply: 'q', answers: {target: ['bowl']}});
  await chat.submit('/resume');
  assert.deepEqual(await running, {action: 'history'});
});

test('a typed line answers the question the agent is waiting on', {timeout: 15000}, async t => {
  // A person typed an answer while the agent waited on a question; it went
  // into the queue as a new message and the agent kept waiting.
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Move joint 7');
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: id, data: {}}});
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: id, data: {
    request_id: 'q', questions: [{id: '0', text: 'How should I proceed?', choices: ['Look first', 'Retry'],
      allow_other: true}]}}});
  await until(client, s => !!s.requests.q);
  await chat.refresh();
  await chat.submit('use position control, then try the other joints');
  await until(client, s => s.requests.q?.status !== 'pending');
  const {writes} = await call({op: 'writes'});
  assert.deepEqual(writes.find(w => w.reply),
    {reply: 'q', answers: {0: ['use position control, then try the other joints']}});
  assert.equal((await client.snapshot()).state.messages.length, 1);   // not queued as a message
  // Wait for the UI to close the answered question before sending a chat key.
  await chat.refresh();
  terminal.input('\x04');
  terminal.input('\x04');
  await running;
});

test('archive mode cannot enqueue or end a session', async () => {
  const {ArchiveClient} = await import('../src/screens.mjs');
  const client = new ArchiveClient({snapshot: {state: {messages: [], requests: {}, closed: true}}, events: [], reason: 'Ended'});
  await assert.rejects(client.command('enqueue', {text: 'Move'}), /cannot send messages/);
  await assert.rejects(client.end(), /cannot send messages/);
});

test('hierarchical setup separates the environment from agent settings and preserves history search', async () => {
  const {Setup, History} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const spec = {values: {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one', model: 'm1', name: 'id'},
    choices: {robot: ['panda', 'ur5'], agent: ['one', 'two']}, models: {two: 'm2'}, location: 'config.yaml', notice: ''};
  const setup = new Setup(spec, terminal);
  const running = setup.run();
  setup.environment();
  let page = setup.body.render(100).join('\n');
  assert.match(page, /Real robot/); assert.match(page, /Simulation/);
  assert.doesNotMatch(page, /Coding agent:|Benchmark \/ scene:/);
  setup.agentSettings();
  terminal.input('\r'); terminal.input('\x1b[B'); terminal.input('\r');
  assert.deepEqual(await running, {action: 'agent', agent: 'two', values: spec.values, view: 'agent', intent: 'start'});
  const nextTerminal = new Terminal();
  const nextValues = {...spec.values, agent: 'two', model: 'm2'};
  const next = new Setup({...spec, values: nextValues}, nextTerminal);
  const checking = next.run(); next.advanced();
  nextTerminal.input('\x1b[B'); nextTerminal.input('\r');
  assert.deepEqual(await checking, {action: 'check', values: nextValues, intent: 'start', view: 'review', agent_step: false});
  const historyTerminal = new Terminal();
  const history = new History({rows: [{id: 'a', title: 'Cup', status: 'Ended', time: ''},
    {id: 'b', title: 'Bowl', status: 'Service recorded', time: ''}]}, historyTerminal);
  const selected = history.run();
  historyTerminal.input('Bowl'); historyTerminal.input('\r');
  assert.deepEqual(await selected, {action: 'select', id: 'b'});
});

test('authentication uses explicit keyboard selection and clears the path on native login', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const spec = {values: {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one', model: '', name: 'id',
    auth_mode: 'native', api_key_file: ''}, choices: {}, models: {}, location: 'config.yaml', notice: '',
    authentication: {one: {api: true}, two: {api: true, auth_mode: 'api', api_key_file: '/keys/two.key'},
      third: {api: false}}};
  const setup = new Setup(spec, terminal);
  const running = setup.run();
  setup.edit('auth_mode', 'Authentication');
  terminal.input('\x1b[B'); terminal.input('\r');
  assert.equal(setup.values.auth_mode, 'api');
  setup.edit('api_key_file', 'API key file path');
  assert.match(setup.body.render(120).join('\n'), /Do not paste the key here/);
  terminal.input('/keys/one.key'); terminal.input('\r');
  assert.equal(setup.values.api_key_file, '/keys/one.key');
  setup.edit('auth_mode', 'Authentication');
  terminal.input('\x1b[A'); terminal.input('\r');
  assert.equal(setup.values.auth_mode, 'native');
  assert.equal(setup.values.api_key_file, '');
  terminal.input('\x04'); await running;
});

test('new robot connection remains a connection when setup is retried', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const spec = {values: {robot: '', sim: '', bench: '', agent: 'codex', model: '', name: 'id'},
    choices: {}, location: 'project settings'};
  const terminal = new Terminal();
  const setup = new Setup(spec, terminal);
  const running = setup.run();
  terminal.input('1'); terminal.input('2');
  assert.match(setup.body.render(80).join('\n'), /Choose your coding agent/);
  terminal.input('1'); terminal.input('1'); terminal.input('1');
  const result = await running;
  assert.equal(result.action, 'connect'); assert.equal(result.intent, 'connect');
  const retryTerminal = new Terminal();
  const retry = new Setup({...spec, ...result, notice: 'Sign-in failed; retry'}, retryTerminal);
  const retried = retry.run();
  assert.match(retry.body.render(80).join('\n'), /Connect robot/);
  retryTerminal.input('1');
  assert.equal((await retried).action, 'connect');
});

for (const [index, name] of ['claude-code', 'codex', 'kimi', 'zcode'].entries()) {
  test(`environment selection explicitly offers ${name} before review`, async t => {
    const {Setup} = await import('../src/screens.mjs');
    const names = ['claude-code', 'codex', 'kimi', 'zcode'];
    const authentication = Object.fromEntries(names.map(value => [value,
      {api: true, title: value, model: `${value}-model`, auth_mode: 'native', api_key_file: ''}]));
    const spec = {values: {robot: '', sim: '', bench: '', agent: 'claude-code',
      model: 'claude-code-model', name: 'id', auth_mode: 'native', api_key_file: ''},
      choices: {agent: names}, authentication,
      environments: [{selection: {robot: 'panda', sim: 'robosuite', bench: ''}}]};
    let terminal = new Terminal(), setup = new Setup(spec, terminal);
    t.after(() => setup.stop());
    let running = setup.run();
    terminal.input('2'); terminal.input('1'); terminal.input('1');
    const page = setup.body.render(100).join('\n');
    assert.match(page, /Choose your coding agent/);
    assert.doesNotMatch(page, /Save project and start/);
    for (const value of names) assert.ok(page.includes(value));
    terminal.input(String(index + 1));
    if (name !== 'claude-code') {
      const action = await running;
      assert.equal(action.action, 'agent'); assert.equal(action.view, 'agent-step');
      terminal = new Terminal();
      setup = new Setup({...spec, ...action, values: {...action.values, agent: name,
        model: `${name}-model`}}, terminal);
      running = setup.run();
    }
    assert.match(setup.body.render(100).join('\n'), /Continue to review/);
    terminal.input('\x1b');
    assert.match(setup.body.render(100).join('\n'), /Choose your coding agent/);
    assert.equal(setup.values.agent, name);
    terminal.input(String(index + 1));
    terminal.input('1');
    assert.match(setup.body.render(100).join('\n'), /Review your project/);
    assert.equal(setup.values.model, `${name}-model`);
    terminal.input('\x04');
    assert.equal((await running).action, 'quit');
  });
}

test('end requires confirmation and releases execution through the service', {timeout: 15000}, async t => {
  const {client} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('/end'); terminal.input('\r');
  await new Promise(r => setTimeout(r, 10));
  assert.equal((await client.snapshot()).state.closed, false);
  await chat.submit('/end'); terminal.input('\x1b[B'); terminal.input('\r');
  assert.deepEqual(await running, {action: 'quit'});
  assert.equal(terminal.stopped, true);
  assert.equal(chat.endConfirmed, true);
});

test('ending stays visible during owner disconnect and a failed end can be retried', {timeout: 5000}, async () => {
  let rejectEnd;
  let attempts = 0;
  const state = {messages: [], requests: {}, connected: true, closed: false};
  const client = {
    async snapshot() { return {state}; }, async events() { return []; }, close() {},
    async end() {
      attempts++;
      if (attempts === 1) await new Promise((resolve, reject) => { rejectEnd = reject; });
    },
  };
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal});
  const running = chat.run();
  while (!terminal.input) await new Promise(resolve => setTimeout(resolve, 1));
  try {
    await chat.submit('/end'); terminal.input('\x1b[B'); terminal.input('\r');
    while (!rejectEnd) await new Promise(resolve => setTimeout(resolve, 1));
    Object.assign(state, {connected: false, paused: true,
      pause_reason: 'agent disconnected: native connection closing by its owner'});
    await chat.refresh();
    assert.match(chat.status.render(100).join('\n'), /Stopping the agent/);
    assert.doesNotMatch(chat.status.render(100).join('\n'), /Paused|continue/);
    rejectEnd(new Error('driver did not stop'));
    while (chat.ending) await new Promise(resolve => setTimeout(resolve, 1));
    assert.equal(chat.endConfirmed, false);
    assert.equal(chat.done, false);
    await chat.submit('/end'); terminal.input('\x1b[B'); terminal.input('\r');
    await running;
    assert.equal(chat.endConfirmed, true);
    assert.equal(attempts, 2);
  } finally { chat.stop(); }
});

test('environment menus never offer untested pairs and selection repairs dependent fields', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const environments = [
    {selection: {robot: 'panda', sim: 'robosuite', bench: ''}},
    {selection: {robot: 'panda-omron', sim: 'robosuite', bench: 'robocasa365'}},
    {selection: {robot: 'widowx', sim: 'maniskill', bench: 'simpler'}},
  ];
  const spec = {values: {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one', model: '', name: 'id'},
    environments, choices: {}, models: {}, location: 'config.yaml', notice: ''};
  const setup = new Setup(spec, terminal);
  const running = setup.run();
  setup.simulation(); terminal.input('\x1b[B'); terminal.input('\r'); terminal.input('\r');
  assert.equal(setup.values.robot, 'panda-omron');
  assert.equal(setup.values.sim, 'robosuite');
  assert.equal(setup.values.bench, 'robocasa365');
  assert.deepEqual(setup.options('sim'), ['robosuite']);
  assert.deepEqual(setup.options('bench'), ['robocasa365']);
  setup.update('robot', 'widowx');
  assert.equal(setup.values.sim, 'maniskill');
  assert.equal(setup.values.bench, 'simpler');
  terminal.input('\x04');
  await running;
});

test('workspace reads and keyboard previews preserve the conversation and draft', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  const before = (await client.snapshot()).state;
  chat.editor.setText('Keep my draft');
  const entries = await client.workspaceList();
  assert.equal(entries.entries.find(e => e.name === 'camera.png').kind, 'file');
  assert.equal((await client.workspaceRead('notes #1.txt')).kind, 'text');
  await assert.rejects(client.workspaceRead('../endpoint.json'), /relative/);
  await assert.rejects(client.workspaceRead('blocked'), /symlinks/);
  await chat.submit('/files');
  // Refresh, blocked, camera, notes.
  terminal.input('\x1b[B'); terminal.input('\x1b[B'); terminal.input('\x1b[B'); terminal.input('\r');
  await new Promise(r => setTimeout(r, 80));
  assert.notEqual(chat.panel, null);
  assert.match(terminal.output, /measurement/);
  terminal.input('\x1b[6~'); // Page down through Pi's scroll view.
  terminal.columns = 50; terminal.rows = 18; terminal.resize();
  await new Promise(r => setTimeout(r, 40));
  assert.doesNotMatch(terminal.output, /\x1b\]52;/);
  terminal.input('\x1b'); await new Promise(r => setTimeout(r, 40));
  terminal.input('\x1b');
  assert.equal(chat.editor.getText(), 'Keep my draft');
  assert.deepEqual((await client.snapshot()).state, before);
  assert.equal((await call({op: 'writes'})).writes.filter(w => w.submit).length, 0);
  chat.stop(); await running;
});

test('saved image preview uses Pi image rendering and a terminal fallback', async () => {
  const {FilePreview} = await import('../src/workspace.mjs');
  const {setCapabilities} = await import('@earendil-works/pi-tui');
  setCapabilities({images: null, trueColor: false, hyperlinks: false});
  const preview = new FilePreview({path: 'camera.png', size: 1, kind: 'image', mime: 'image/png',
    data: 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aWZkAAAAASUVORK5CYII='}, () => {}, () => {}, () => {});
  assert.match(preview.render(60).join('\n'), /camera.png/);
  assert.match(preview.render(60).join('\n'), /saved image/);
});


test('a file preview names the file on this computer and how to open it', async () => {
  const {FilePreview} = await import('../src/workspace.mjs');
  const {setCapabilities} = await import('@earendil-works/pi-tui');
  setCapabilities({images: null, trueColor: false, hyperlinks: true});
  const preview = new FilePreview({path: 'snaps/front.png', size: 1, kind: 'image', mime: 'image/png',
    data: 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aWZkAAAAASUVORK5CYII='},
    () => {}, () => {}, () => {}, () => 24, '/home/me/.openrua/sandboxes/s/workspace/workspace/snaps/front.png');
  const shown = preview.render(100).join('\n');
  assert.match(shown, /On this computer:.*\/home\/me\/\.openrua\/sandboxes\/s\/workspace\/workspace\/snaps\/front\.png/);
  assert.match(shown.replace(/\x1b\[[0-9;]*m/g, '').replace(/\s+/g, ' '), /Ctrl\+click it in Cursor or VS Code/);
});

test('the branded welcome identifies the project without claiming a connection', async () => {
  const {Welcome} = await import('../src/view.mjs');
  const plainText = lines => lines.join('\n').replace(/\x1b\[[0-9;]*m/g, '');
  const welcome = new Welcome('s1', {robot: 'panda', robot_model: 'Franka Panda', simulator: 'robosuite',
    backend: 'sim', agent: 'claude-code', agent_title: 'Claude Code', model: 'native-model',
    project: '/work/my-project', version: '1.2.3'});
  for (const width of [80, 40]) {
    const lines = welcome.render(width), shown = plainText(lines);
    assert.match(shown, /╭ OpenRUA v1.2.3/);
    assert.match(shown, /Welcome to OpenRUA/);
    assert.match(shown, /Claude Code[\s\S]*native-model/);
    assert.match(shown, /Simulation[\s\S]*Franka Panda[\s\S]*robosuite/);
    assert.match(shown, /my-project/);
    assert.match(shown, /\/help Commands/);
    assert.doesNotMatch(shown, /connected|still up/);
    assert.ok(lines.every(line => line.replace(/\x1b\[[0-9;]*m/g, '').length <= width));
  }
  welcome.returning = true;
  assert.match(plainText(welcome.render(80)), /Welcome back to OpenRUA/);
  const real = plainText(new Welcome('s2', {robot: './arm.yaml', robot_model: 'Franka Panda',
    backend: 'real', agent: 'codex', agent_title: 'Codex'}).render(80));
  assert.match(real, /Real robot[\s\S]*Franka Panda/);
  assert.match(plainText(new Welcome('old', {}, true).render(80)), /Viewing saved messages/);
});

test('a workspace file the agent names shows with its path on this computer', async () => {
  const {mkdtempSync, mkdirSync, writeFileSync} = await import('node:fs');
  const {tmpdir} = await import('node:os');
  const {join} = await import('node:path');
  const workspace = mkdtempSync(join(tmpdir(), 'ws-'));
  mkdirSync(join(workspace, 'snaps')); writeFileSync(join(workspace, 'snaps', 'front.png'), 'x');
  const transcript = new Transcript({workspace});
  transcript.event({kind: 'agent_event', data: {turn_id: 't', kind: 'item', data: {item_id: 'm', kind: 'message',
    text: 'Here it is: [front](/workspace/snaps/front.png). No /workspace/missing.png though.'}}});
  const shown = transcript.render(120).join('\n').replace(/\x1b\[[0-9;]*m/g, '');
  assert.ok(shown.includes(`↳ ${join(workspace, 'snaps', 'front.png')}`));
  assert.ok(!shown.includes(join(workspace, 'missing.png')));
});

test('a native error emitted as both message and result is displayed once', () => {
  const view = new Transcript();
  const error = 'Failed to authenticate: OAuth session expired and could not be refreshed';
  view.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'failed',
    data: {kind: 'message', item_id: 'auth', text: error}}});
  view.event({kind: 'agent_event', data: {kind: 'turn_finished', turn_id: 'failed',
    data: {status: 'failed', error: {message: error}}}});
  assert.equal(view.render(120).join('\n').split(error).length - 1, 1);
});

test('archived conversations browse files without gaining execution commands', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const {ArchiveClient} = await import('../src/screens.mjs');
  const archive = new ArchiveClient({snapshot: await client.snapshot(), events: [], reason: 'Ended',
    workspace: {url: client.origin, token: client.token}});
  t.after(() => archive.close());
  const before = await call({op: 'writes'});
  assert.equal((await archive.workspaceRead('notes #1.txt')).kind, 'text');
  assert.equal((await archive.workspaceRead('camera.png')).kind, 'image');
  assert.ok((await archive.workspaceList()).entries.length > 0);
  await assert.rejects(archive.command('enqueue', {}), /cannot send messages/);
  await assert.rejects(archive.end(), /cannot send messages/);
  assert.deepEqual(await call({op: 'writes'}), before);
});

test('entering a plugin path requests backend resolution before changing authentication', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const values = {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one',
    model: 'saved-model', name: 'id', auth_mode: 'api', api_key_file: '/keys/one.key'};
  const setup = new Setup({values, choices: {agent: ['one']}, models: {},
    authentication: {one: {api: true}}, location: 'config', notice: ''}, terminal);
  const running = setup.run();
  setup.edit('agent', 'Coding agent', true);
  terminal.input('./external/agent.yaml'); terminal.input('\r');
  await running;
  assert.equal(setup.done, true);
  assert.deepEqual(setup.result, {action: 'agent', agent: './external/agent.yaml', values, view: 'agent', intent: 'start'});
  assert.equal(setup.values.agent, 'one');
});

test('keyboard questions preserve multiple choices and optional text until confirmed', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  void chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Inspect');
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: id, data: {
    request_id: 'multi', questions: [
      {id: 'locations', text: 'Which locations?', choices: ['Near', 'Far'], multiple: true, allow_other: true},
      {id: 'color', text: 'Which color?', choices: ['Red', 'Blue'], allow_other: true},
    ]}}});
  await until(client, s => !!s.requests.multi); await chat.refresh();
  const key = async input => { terminal.input(input); await new Promise(r => setTimeout(r, 20)); };
  const replies = async () => (await call({op: 'writes'})).writes.filter(w => w.reply);
  // Empty selection cannot continue; Space toggles without submitting.
  await key('\x1b[A'); await key('\r');
  assert.match(terminal.output, /Choose at least one answer/);
  await key('\x1b[B'); await key(' '); await key(' '); await key(' ');
  await key('\x1b[B'); await key('\r');
  // Escape discards this unsubmitted answer set.
  await key('\x1b');
  assert.deepEqual(await replies(), []);
  await chat.submit('/questions'); await key('\r');
  await key(' '); await key('\x1b[B'); await key('\r');
  await key('\x1b[B'); await key('\r'); // Write another answer
  await key('Shelf'); await key('\r');
  await key('\x1b[B'); await key('\r'); // Continue to the color question
  await key('\x1b[B'); await key('\x1b[B'); await key('\r');
  await key('Green'); await key('\r');
  assert.deepEqual(await replies(), []);
  await key('\x1b[B'); await key('\r'); // Final explicit confirmation
  await until(client, s => s.requests.multi?.status !== 'pending');
  assert.deepEqual(await replies(), [{reply: 'multi', answers: {locations: ['Near', 'Far', 'Shelf'], color: ['Green']}}]);
  assert.equal((await client.snapshot()).state.messages.length, 1);
});

test('pending questions open automatically, preserve drafts and never approve on a stray Enter', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  void chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Inspect');
  chat.editor.setText('accept');
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: id, data: {
    request_id: 'approval', questions: [{id: 'decision', text: 'Approve command: printf fixture?', choices: ['accept', 'decline']}]}}});
  await until(client, state => !!state.requests.approval);
  await chat.refresh();
  assert.equal(chat.panel.requestId, 'approval');
  assert.match(chat.panel.component.render(80).join('\n'), /Your response is needed/);
  assert.match(chat.panel.component.render(80).join('\n'), /printf fixture/);
  assert.match(chat.status.text, /Waiting for your response/);
  chat.lastEvent = Date.now() - 120000;
  await chat.refresh();
  assert.doesNotMatch(chat.status.text, /Working|no output/);
  const key = async input => { terminal.input(input); await new Promise(r => setTimeout(r, 20)); };
  await key('\r'); // Select an answer, but do not send it.
  assert.match(chat.panel.component.render(80).join('\n'), /Review your response/);
  assert.match(chat.panel.component.render(80).join('\n'), /Your answer: accept/);
  assert.equal((await call({op: 'writes'})).writes.filter(w => w.reply).length, 0);
  await key('\r'); // Confirmation initially selects Cancel.
  assert.equal(chat.panel, null);
  assert.equal(chat.editor.getText(), 'accept');
  await chat.refresh();
  assert.equal(chat.panel, null);
  assert.match(chat.status.text, /Waiting for your response/);
  await chat.submit('accept');
  assert.equal((await call({op: 'writes'})).writes.filter(w => w.reply).length, 0);
  await client.command('respond', {request_id: 'approval', answers: {decision: ['decline']}});
  await chat.refresh();
  assert.doesNotMatch(chat.status.text, /Waiting for your response/);
});

test('a waiting question opens on reconnect and closes when another client answers', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const message = await client.command('enqueue', {client_id: 'other', request_id: 'start', text: 'Inspect'});
  await until(client, state => state.active === message.id);
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: message.id, data: {
    request_id: 'waiting', questions: [{id: 'answer', text: 'Ready to continue?', choices: ['yes', 'no']}]}}});
  await until(client, state => !!state.requests.waiting);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  void chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  assert.equal(chat.panel.requestId, 'waiting');
  terminal.input('\r'); await new Promise(r => setTimeout(r, 20));
  assert.match(chat.panel.component.render(80).join('\n'), /Review your response/);
  await client.command('respond', {request_id: 'waiting', answers: {answer: ['no']}});
  await chat.refresh();
  assert.equal(chat.panel, null);
});

test('async questions allow native choices and free text while work continues', async () => {
  const {status} = await import('../src/session.mjs');
  const writes = [];
  const ids = ['["request_user_input_async","call_question",0]', '["request_user_input_async","call_question",1]'];
  const state = {connected: true, messages: [{id: 'turn', status: 'running', text: 'Inspect'}], active: 'turn', requests: {
    async: {request_id: 'async', status: 'pending', reply_as_message: true, questions: [
      {id: ids[0], text: 'Which object?', choices: ['Cup', 'Bowl'], allow_other: true},
      {id: ids[1], text: 'Where should it go?', choices: [], allow_other: true},
    ]},
  }};
  const client = {readOnly: false, snapshot: async () => ({state}), events: async () => [],
    command: async (...args) => { writes.push(args); state.requests = {}; }};
  const chat = new Chat(client, {terminal: new Terminal()});
  chat.controller.state = state;
  chat.editor.setText('Keep my existing draft');
  chat.showPendingQuestion();
  assert.equal(status(state).head.kind, 'working');
  const key = async data => { chat.panel.component.handleInput(data); await new Promise(resolve => setTimeout(resolve, 0)); };
  await key('\x1b[B'); await key('\r');
  assert.match(chat.panel.component.render(80).join('\n'), /Where should it go/);
  await key('On the tray'); await key('\r');
  assert.deepEqual(writes, []);
  assert.match(chat.panel.component.render(80).join('\n'), /Your answer: Bowl/);
  await key('\x1b[B'); await key('\r');
  assert.deepEqual(writes, [['respond', {request_id: 'async', answers: {[ids[0]]: ['Bowl'], [ids[1]]: ['On the tray']}}]]);
  assert.equal(chat.panel, null);
  assert.equal(chat.editor.getText(), 'Keep my existing draft');
});

test('an async question ending mid-answer restores its draft without submitting', async () => {
  const writes = [];
  const chat = new Chat({readOnly: false, command: async (...args) => writes.push(args)}, {terminal: new Terminal()});
  chat.controller.state = {requests: {async: {request_id: 'async', status: 'pending', reply_as_message: true,
    questions: [{id: 'target', text: 'Which target?', choices: ['Cup'], allow_other: true}]}}};
  chat.editor.setText('My existing draft');
  chat.showPendingQuestion();
  chat.panel.component.handleInput('\x1b[B'); chat.panel.component.handleInput('\r');
  chat.panel.component.handleInput('The blue mug, but');
  chat.controller.state.requests = {};
  chat.showPendingQuestion();
  assert.equal(chat.panel, null);
  assert.equal(chat.editor.getText(), 'My existing draft\n\nThe blue mug, but');
  assert.deepEqual(writes, []);
  chat.showPendingQuestion();
  assert.equal(chat.editor.getText(), 'My existing draft\n\nThe blue mug, but');
});

test('async answer history and queue show the answer without native protocol markup', async () => {
  const {PendingMessages} = await import('../src/view.mjs');
  const message = {id: 'reply', text: '<send_user_message_question_reply>internal JSON</send_user_message_question_reply>',
    display_text: 'Which target?\nAnswer: Cup', status: 'queued'};
  const pending = new PendingMessages(); pending.messages = [message];
  assert.match(pending.render(80).join('\n'), /Which target.*Answer: Cup/);
  assert.doesNotMatch(pending.render(80).join('\n'), /question_reply|JSON/);
  const view = new Transcript();
  view.snapshot({messages: [{...message, status: 'running'}]});
  assert.match(view.render(80).join('\n'), /Answer: Cup/);
  assert.doesNotMatch(view.render(80).join('\n'), /question_reply|JSON/);
});

test('new questions wait for an existing dialog and remain visible after dismissal', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  void chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Inspect');
  chat.picker('Another dialog', [{value: 'back', label: 'Back'}], () => {});
  const old = chat.panel;
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'input_required', turn_id: id, data: {
    request_id: 'later', questions: [{id: 'a', text: 'Answer this next.', choices: ['yes', 'no']}]}}});
  await until(client, state => !!state.requests.later); await chat.refresh();
  assert.equal(chat.panel, old);
  assert.match(chat.status.text, /Waiting for your response/);
  old.hide(); await chat.refresh();
  assert.equal(chat.panel.requestId, 'later');
});

test('follow-up messages leave the pending area and keep their place when history is replayed', async () => {
  const {PendingMessages} = await import('../src/view.mjs');
  const view = new Transcript();
  const pending = new PendingMessages();
  const active = {id: 'active', text: 'Inspect', status: 'running'};
  const text = 'left_wrist:\n  type: opencv\n  width: 960\nright_wrist:\n  type: opencv';
  const message = {id: 'extra', text, status: 'steering', joined: 'active'};
  view.snapshot({messages: [active, message]});
  view.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
    item_id: 'before', kind: 'message', text: 'Before the new camera configuration.', phase: 'completed'}}});
  pending.messages = [message];
  assert.equal(pending.render(80).length, 1);
  assert.match(pending.render(80).join(''), /Adding to the current response/);
  assert.doesNotMatch(view.render(80).join('\n'), /left_wrist/);
  const delivered = {...message, status: 'steered'};
  view.snapshot({messages: [active, delivered]});
  pending.messages = [delivered];
  assert.deepEqual(pending.render(80), []);
  view.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
    item_id: 'after', kind: 'message', text: 'After the new camera configuration.', phase: 'completed'}}});
  view.event({kind: 'message_accepted', data: {message: {...message, status: 'queued'}}});
  const rendered = view.render(80).join('\n');
  assert.ok(rendered.indexOf('Before the new') < rendered.indexOf('left_wrist'));
  assert.ok(rendered.indexOf('left_wrist') < rendered.indexOf('After the new'));
  assert.match(rendered, /The agent received this message/);
  assert.equal(view.children.length, 1);

  const restored = new Transcript();
  restored.snapshot({messages: [active, delivered]});
  restored.event({kind: 'message_accepted', data: {message: {...message, status: 'queued'}}});
  restored.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
    item_id: 'before', kind: 'message', text: 'Before the new camera configuration.', phase: 'completed'}}});
  restored.event({kind: 'agent_event', data: {kind: 'steer_delivered', turn_id: 'active', data: {message_id: 'extra'}}});
  restored.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'active', data: {
    item_id: 'after', kind: 'message', text: 'After the new camera configuration.', phase: 'completed'}}});
  assert.equal(restored.render(80).join('\n'), rendered);
});

test('long approval prompts stay visible and can be read without approving', async () => {
  const writes = [];
  const chat = new Chat({readOnly: false, command: async (...args) => writes.push(args)}, {terminal: new Terminal()});
  const text = 'Run this command?\n' + Array.from({length: 40}, (_, i) => `command line ${i}`).join('\n');
  chat.controller.state = {requests: {long: {request_id: 'long', status: 'pending',
    questions: [{id: 'decision', text, choices: ['accept', 'decline', 'cancel']}]}}};
  chat.showPendingQuestion();
  let lines = chat.panel.component.render(80);
  assert.ok(lines.length < chat.rows(), `Question uses ${lines.length} rows`);
  assert.match(lines.join('\n'), /Your response is needed/);
  for (let i = 0; i < 20; i++) {
    chat.panel.component.handleInput('\x1b[6~');
    lines = chat.panel.component.render(80);
  }
  assert.match(lines.join('\n'), /command line 39/);
  assert.deepEqual(writes, []);
  chat.panel.component.handleInput('\r');
  await new Promise(resolve => setTimeout(resolve, 0));
  assert.match(chat.panel.component.render(80).join('\n'), /Review your response/);
  assert.match(chat.panel.component.render(80).join('\n'), /Your answer: accept/);
  assert.ok(chat.panel.component.render(80).length < chat.rows());
  chat.panel.component.handleInput('\r');
  await new Promise(resolve => setTimeout(resolve, 0));
  assert.deepEqual(writes, []);
});

test('temporary transport loss shows disconnected status and recovers without losing drafts or queue', {timeout: 15000}, async t => {
  const {client: owner, call} = await fixture(t);
  t.after(() => owner.close());
  let offline = false;
  const proxy = http.createServer((request, response) => {
    if (offline) { request.destroy(); return; }
    const upstream = http.request(owner.origin + request.url, {
      method: request.method, headers: {...request.headers, host: new URL(owner.origin).host},
    }, result => {
      response.writeHead(result.statusCode, result.headers); result.pipe(response);
    });
    upstream.on('error', () => response.destroy());
    request.pipe(upstream);
  }).listen(0, '127.0.0.1');
  await once(proxy, 'listening');
  t.after(() => proxy.close());
  const client = new Client(`http://127.0.0.1:${proxy.address().port}`, owner.token);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  const waitFor = async condition => {
    for (let i = 0; i < 300; i++) {
      if (condition()) return;
      await new Promise(resolve => setTimeout(resolve, 10));
    }
    assert.ok(condition(), 'client state did not converge');
  };
  await waitFor(() => Boolean(terminal.input));
  await chat.submit('Inspect the robot');
  const first = (await owner.snapshot()).state.active;
  await waitFor(() => /Working/.test(chat.status.render(120).join('\n')));
  chat.editor.setText('My unsent follow-up');
  chat.say('Use /files to inspect saved observations.');
  offline = true;
  await waitFor(() => /Connection lost.*Reconnecting/.test(chat.status.render(120).join('\n')));
  assert.doesNotMatch(chat.status.render(120).join('\n'), /Working/);
  assert.match(chat.status.render(120).join('\n'), /Cannot connect to this session/);
  assert.match(chat.keys.render(120).join('\n'), /Waiting messages are kept/);
  await owner.command('enqueue', {client_id: 'other-ui', request_id: 'queued', text: 'Then wait'});
  await call({op: 'frame', frame: {kind: 'item', turn_id: first, data: {
    item_id: 'during-disconnect', kind: 'tool', phase: 'completed', text: 'Read', output: 'camera saved'}}});
  offline = false;
  await waitFor(() => /Working.*1 waiting/.test(chat.status.render(120).join('\n')) && chat.transcript.tools.size === 1);
  assert.equal(chat.editor.getText(), 'My unsent follow-up');
  assert.match(chat.notice.render(120).join('\n'), /Use \/files/);
  assert.doesNotMatch(chat.status.render(120).join('\n'), /Connection lost/);
  assert.equal(chat.controller.state.messages.length, 2);
  assert.equal((await call({op: 'writes'})).writes.filter(frame => frame.submit).length, 1);
  chat.stop(); await running;
});

test('tool completion retains invocation details alongside output and empty results', () => {
  const view = new Transcript();
  const event = data => view.event({kind: 'agent_event', data: {kind: 'item', turn_id: 'turn',
    data: {item_id: 'tool', kind: 'tool', text: 'Bash', ...data}}});
  event({phase: 'started', details: {command: 'ros2 topic list'}});
  view.toggleTool('turn:tool');
  event({phase: 'completed', output: '/camera'});
  let rendered = view.render(100).join('\n');
  assert.match(rendered, /ros2 topic list/);
  assert.match(rendered, /\/camera/);
  event({phase: 'completed'});
  assert.match(view.render(100).join('\n'), /\/camera/);
  event({phase: 'completed', output: ''});
  rendered = view.render(100).join('\n');
  assert.match(rendered, /ros2 topic list/);
  assert.doesNotMatch(rendered, /\/camera/);
  assert.equal(view.tools.size, 1);
  // A long line is cut to the width while folded and wrapped once opened.
  view.toggleTool('turn:tool');
  event({phase: 'completed', output: 'x'.repeat(150)});
  rendered = view.render(40).join('\n');
  assert.match(rendered, /x+.*…/);
  assert.doesNotMatch(rendered, /x{40}/);
  view.toggleTool('turn:tool');
  assert.match(view.render(40).join('\n'), /x{36}\n/);
});

test('dialogs open below the transcript in the editor slot and Escape closes them without interrupting', {timeout: 15000}, async t => {
  const {Text} = await import('@earendil-works/pi-tui');
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  const running = chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  await chat.submit('Inspect');
  const id = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: id, data: {}}});
  chat.transcript.addChild(new Text('TRANSCRIPT '.repeat(20), 0, 0));
  const slot = chat.ui.children.indexOf(chat.editor);
  chat.editor.setText('Keep my draft');
  terminal.output = '';
  await chat.submit('/files');
  await new Promise(r => setTimeout(r, 80));
  assert.notEqual(chat.panel, null);
  assert.equal(chat.ui.children[slot], chat.panel.component);
  assert.equal(chat.ui.children.includes(chat.editor), false);
  assert.equal(chat.ui.hasOverlay(), false);
  const screen = terminal.output.replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  assert.match(screen, /Workspace \//);
  assert.equal(chat.ui.mode, 'fullscreen');
  assert.ok(screen.indexOf('TRANSCRIPT') < screen.indexOf('Workspace /'));
  // Refresh, blocked, camera, notes: open the long text and page through it.
  terminal.input('\x1b[B'); terminal.input('\x1b[B'); terminal.input('\x1b[B'); terminal.input('\r');
  await new Promise(r => setTimeout(r, 80));
  const preview = chat.panel.component.preview;
  assert.equal(preview.offset, 0);
  assert.match(preview.render(80).join('\n'), /lines 1-12 of 82/);
  terminal.input('\x1b[6~');
  assert.equal(preview.offset, 11);
  terminal.input('\x1b[F');
  assert.equal(preview.offset, 82 - 12);
  terminal.input('\x1b'); await new Promise(r => setTimeout(r, 80));
  assert.match(chat.panel.component.render(80).join('\n'), /Workspace \//);
  terminal.input('\x1b'); await new Promise(r => setTimeout(r, 20));
  assert.equal(chat.panel, null);
  assert.equal(chat.ui.children[slot], chat.editor);
  assert.equal(chat.editor.getText(), 'Keep my draft');
  assert.equal((await call({op: 'writes'})).writes.filter(w => w.interrupt).length, 0);
  assert.equal((await client.snapshot()).state.messages[0].cancel_requested, false);
  chat.stop(); await running;
});

test('/permissions and /model change the agent; its own commands go to it', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const chat = new Chat(client, {terminal: new Terminal(), pollMs: 20});
  t.after(() => chat.stop());
  await chat.refresh();
  await call({op: 'frame', frame: {kind: 'commands', data: {commands: [
    {name: 'compact', description: 'summarize'}, {name: 'help', description: 'not shadowing ours'}]}}});
  await until(client, s => (s.agent_commands ?? []).length === 2);
  await chat.refresh();
  assert.deepEqual(chat.agentCommands().map(c => c.name), ['compact']);
  await call({op: 'frame', frame: {kind: 'setting', data: {setting: 'permissions', value: 'auto-review',
    choices: [{value: 'ask', label: 'Manual'}, {value: 'auto-review', label: 'Approve for me'}]}}});
  await until(client, s => s.setting_choices?.permissions?.length === 2);
  await chat.refresh();
  assert.match(chat.status.text, /Approve for me/);
  await chat.submit('/permissions');
  assert.match(chat.panel.component.render(80).join('\n'), /Approve for me/);
  assert.doesNotMatch(chat.panel.component.render(80).join('\n'), /Run commands without asking/);
  chat.panel.hide();
  await chat.submit('/permissions ask');
  assert.equal((await client.snapshot()).state.settings.permissions, 'ask');
  assert.match(chat.status.text, /Permissions: Manual/);
  await chat.submit('/model other-model');
  assert.equal((await client.snapshot()).state.settings.model, 'other-model');
  const writes = (await call({op: 'writes'})).writes;
  assert.deepEqual(writes.filter(w => w.configure).map(w => [w.configure, w.value]),
    [['permissions', 'ask'], ['model', 'other-model']]);
  // The agent's own command is a message to it; an unknown one is refused.
  await chat.submit('/compact');
  const state = await until(client, s => s.messages.length === 1);
  assert.equal(state.messages[0].text, '/compact');
  await chat.submit('/nosuch');
  assert.match(chat.notice.text, /Unknown command/);
});

test('/model stages model and native effort, Escape goes back, one confirmation applies both', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 20});
  t.after(() => chat.stop());
  void chat.run();
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(r => setTimeout(r, 10));
  const models = [
    {value: 'first-model', label: 'First model', efforts: [{value: 'high'}]},
    {value: 'next-model', label: 'Next model', default_effort: 'medium', efforts: [
      {value: 'low', description: 'Native low'}, {value: 'medium', description: 'Native medium'}]},
  ];
  await call({op: 'frame', frame: {kind: 'setting', data: {setting: 'model', value: 'first-model', choices: models,
    effective_from: 'next_turn'}}});
  await call({op: 'frame', frame: {kind: 'setting', data: {setting: 'effort', value: 'high'}}});
  await until(client, s => s.settings?.effort === 'high'); await chat.refresh();
  await chat.submit('Inspect');
  const active = (await client.snapshot()).state.active;
  await call({op: 'frame', frame: {kind: 'turn_started', turn_id: active, data: {}}});
  await chat.refresh();
  chat.editor.setText('Keep my draft');
  const key = async input => { terminal.input(input); await new Promise(r => setTimeout(r, 30)); };
  await chat.submit('/model');
  await key('\x1b[B'); await key('\r');
  assert.match(chat.panel.component.render(80).join('\n'), /Select Reasoning Level for Next model/);
  assert.match(chat.panel.component.render(80).join('\n'), /medium \(default\)/);
  assert.equal((await client.snapshot()).state.settings.model, 'first-model');
  await key('\x1b');
  assert.match(chat.panel.component.render(80).join('\n'), /Select Model/);
  assert.equal((await client.snapshot()).state.settings.model, 'first-model');
  // Back keeps the proposed model highlighted; its own default, not the old
  // model's unsupported high effort, is highlighted in the next step.
  await key('\r'); await key('\r');
  await until(client, s => s.settings?.model === 'next-model' && s.settings?.effort === 'medium');
  await chat.refresh();
  assert.equal(chat.panel, null);
  assert.match(chat.status.text, /model: next-model.*medium/);
  assert.match(chat.status.text, /This response uses first-model.*high/);
  assert.equal(chat.editor.getText(), 'Keep my draft');
  const writes = (await call({op: 'writes'})).writes;
  assert.deepEqual(writes.filter(w => w.select_model), [{select_model: 'next-model', effort: 'medium'}]);
  assert.equal(writes.filter(w => w.configure || w.interrupt).length, 0);
  // An agent without deferred-setting metadata only promises a starting
  // snapshot, so the terminal must not describe it as the current model.
  await call({op: 'frame', frame: {kind: 'setting', data: {setting: 'model', value: 'next-model'}}});
  await until(client, s => s.setting_effective_from?.model === null); await chat.refresh();
  assert.match(chat.status.text, /model: next-model/);
  assert.doesNotMatch(chat.status.text, /turn started with|This response uses|next turn:/);
});

test('the terminal offers every command the shared list gives it', async () => {
  // One list of commands for every client (openrua/web/session.mjs); a
  // command added there without a handler here fails this.
  const {commandsFor} = await import('../src/session.mjs');
  const chat = new Chat({readOnly: false}, {terminal: new Terminal()});
  assert.deepEqual(Object.keys(chat.handlers()).sort(), commandsFor('terminal').map(c => c.name).sort());
});

test('what the session means is read the same way by every client', async () => {
  const {notice, parseCommand, status} = await import('../src/session.mjs');
  const state = {messages: [{status: 'queued'}], requests: {r: {status: 'pending'}}, connected: false,
    pause_reason: 'agent disconnected: exit 1', paused: true, pause_id: 'p', active: null, closed: false,
    settings: {permissions: 'ask'}, robot: {status: 'stopped', reason: 'driver exited'},
    checks: {host: {status: 'passed'}}, agent_commands: [{name: 'compact'}, {name: 'help'}]};
  const {head, notes} = status(state);
  assert.equal(head.kind, 'paused');
  assert.deepEqual(notes.map(n => n.text), ['robot stopped · /robot', 'host ✓', 'Permissions: ask',
    '1 waiting', 'agent disconnected: exit 1', '1 question to answer. Type a reply or open /questions.']);
  assert.equal(status(state, {readOnly: true}).head.kind, 'readonly');
  assert.deepEqual(status({...state, robot: {status: 'ready'},
    requests: {question: {status: 'pending'}}}, {readOnly: true}).notes, []);
  assert.deepEqual(parseCommand('/model m2', state), {kind: 'ours', name: 'model', args: ['m2']});
  assert.equal(parseCommand('/compact', state).kind, 'agent');
  assert.equal(parseCommand('/nope', state).kind, 'unknown');
  assert.equal(parseCommand('lift the cube', state), null);
  assert.equal(notice({kind: 'motion_canceled', data: {canceled: ['/fjt'], failed: []}}), 'Cancellation acknowledged: /fjt');
  assert.match(notice({kind: 'agent_event', data: {kind: 'setting_rejected',
    data: {setting: 'model', value: 'x', reason: 'unknown model'}}}), /could not change model to x: unknown model/);
  assert.equal(notice({kind: 'agent_event', data: {kind: 'item'}}), null);
});

test('a typed line answers a question the same way in every client', async () => {
  const {typedAnswer, toolSummary} = await import('../src/session.mjs');
  const asking = questions => ({requests: {r: {request_id: 'r', status: 'pending', questions}}});
  assert.equal(typedAnswer({requests: {}}, 'hi'), null);
  assert.deepEqual(typedAnswer(asking([{id: 'q', text: 'How?'}]), ' position '),
    {kind: 'answer', request_id: 'r', answers: {q: ['position']}});
  assert.equal(typedAnswer(asking([{id: 'q', choices: ['Allow', 'Deny']}]), 'maybe').kind, 'choose');
  assert.deepEqual(typedAnswer(asking([{id: 'q', choices: ['allow', 'deny']}]), 'Allow').answers, {q: ['allow']});
  assert.equal(typedAnswer(asking([{id: 'q', secret: true}]), 'pw').kind, 'choose');
  assert.equal(toolSummary({command: 'ls\nmore'}), 'ls');
  assert.equal(toolSummary({file_path: '/workspace/a.md'}), '/workspace/a.md');
});

test('workspace consent can accept, choose another directory, or quit', async () => {
  const {Workspace} = await import('../src/screens.mjs');
  const firstTerminal = new Terminal();
  const first = new Workspace({path: '/project', notice: ''}, firstTerminal);
  const accepted = first.run(); firstTerminal.input('\r');
  assert.deepEqual(await accepted, {action: 'trust', path: '/project'});
  const otherTerminal = new Terminal();
  const other = new Workspace({path: '/project', notice: ''}, otherTerminal);
  const chosen = other.run(); otherTerminal.input('\x1b[B'); otherTerminal.input('\r');
  otherTerminal.input('/another'); otherTerminal.input('\r');
  assert.deepEqual(await chosen, {action: 'choose', path: '/another'});
  const quitTerminal = new Terminal();
  const quit = new Workspace({path: '/project', notice: ''}, quitTerminal);
  const canceled = quit.run(); quitTerminal.input('\x04');
  assert.deepEqual(await canceled, {action: 'quit'});
});

test('history scope switch is explicit and shows project identity', async () => {
  const {History} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const history = new History({rows: [{id: 'a', title: 'Cup', status: 'Ended', time: '', project: '/project'}],
    scope: '/project', can_all: true}, terminal);
  const result = history.run();
  assert.match(history.ui.children.map(c => c.render?.(100)?.join('\n') ?? '').join('\n'), /\/project/);
  terminal.input('\t');
  assert.deepEqual(await result, {action: 'scope'});
});

test('/resume --all opens all-project history without sending an agent instruction', async () => {
  const chat = new Chat({readOnly: true}, {terminal: new Terminal(), history: true});
  await chat.submit('/resume --all');
  assert.deepEqual(chat.result, {action: 'history_all'});
});

test('interactive project context uses short names and never claims the robot is connected', async () => {
  const {Welcome} = await import('../src/view.mjs');
  const welcome = new Welcome('session', {interactive: true, robot: '/work/project/configs/robots/panda.yaml',
    robot_model: 'Franka Emika Panda', simulator: '/work/project/configs/simulators/robosuite.yaml',
    benchmark: '/work/project/configs/benchmarks/libero_pro.yaml'});
  for (const width of [100, 40]) {
    const text = welcome.render(width).join('\n');
    assert.match(text, /Franka Emika Panda[\s\S]*robosuite[\s\S]*libero_pro/);
    assert.ok(welcome.render(width).every(line => line.replace(/\x1b\[[0-9;]*m/g, '').length <= width));
    assert.doesNotMatch(text, /\/work|connected|still up|session/);
  }
});

test('automatic startup shows one robot status and keeps independent updates', async () => {
  const {status} = await import('../src/session.mjs');
  for (const [robot, progress] of [['starting', 'running'], ['ready', 'completed']]) {
    const state = {connected: true, messages: [], requests: {}, robot: {status: robot},
      maintenance: {start: {operation: 'start', status: progress}}};
    assert.deepEqual(status(state).notes.map(note => note.text), [`robot ${robot} · /robot`]);
    state.maintenance.start.operation = 'restart';
    assert.equal(status(state).notes.length, 2);
  }
});

test('a failed startup is compact once while an independent build failure stays visible', async () => {
  const {status} = await import('../src/session.mjs');
  const details = 'build failed for image; inspect logs: ' + '/work/project/'.repeat(20);
  const state = {connected: true, messages: [], requests: {}, robot: {status: 'failed', reason: details},
    maintenance: {start: {operation: 'start', status: 'failed', summary: details}}};
  const {head, notes} = status(state);
  assert.equal(head.text, 'Ready to chat'); assert.notEqual(head.tone, 'good');
  assert.deepEqual(notes.map(note => note.text), ['robot failed · /robot logs']);
  state.robot = {status: 'ready'};
  state.maintenance.start.operation = 'build';
  assert.ok(status(state).notes.some(note => note.text === 'build: failed · /robot'));
});

test('connection checks do not imply the robot is ready', async () => {
  const {status} = await import('../src/session.mjs');
  const state = {connected: true, messages: [], requests: {}, checks: {host: {status: 'passed'}}};
  assert.equal(status(state).head.text, 'Ready to chat');
  assert.equal(status(state).head.tone, 'plain');
  assert.equal(status(state).notes.find(note => note.kind === 'setup').text, 'Robot setup is not finished');
  state.active = 'connect';
  assert.equal(status(state).head.kind, 'working');
  state.checks.drivers = {status: 'failed'};
  assert.equal(status(state).notes.find(note => note.kind === 'setup').text, 'Robot setup needs attention');
  assert.equal(status(state).notes.find(note => note.kind === 'setup').tone, 'warn');
  state.active = null;
  state.robot = {status: 'ready'};
  assert.equal(status(state).head.text, 'Ready');
  assert.equal(status(state).head.tone, 'good');
  assert.ok(!status(state).notes.some(note => note.kind === 'setup'));
});

test('an asynchronous question shows waiting only when the agent is idle', async () => {
  const {status} = await import('../src/session.mjs');
  const state = {connected: true, messages: [], active: 'connect', checks: {host: {status: 'passed'}},
    requests: {power: {status: 'pending', reply_as_message: true}}};
  assert.equal(status(state).head.kind, 'working');
  state.active = null;
  assert.equal(status(state).head.text, 'Waiting for your response');
  state.requests.power.status = 'answered';
  assert.equal(status(state).head.text, 'Ready to chat');
  state.paused = true;
  assert.equal(status(state).head.kind, 'paused');
  state.closed = true;
  assert.equal(status(state).head.kind, 'closed');
});

test('native setting synchronization does not create action confirmations', () => {
  const chat = new Chat({readOnly: false}, {terminal: new Terminal()});
  const notices = []; chat.say = text => notices.push(text);
  const frame = value => ({kind: 'agent_event', data: {kind: 'setting',
    data: {setting: 'permissions', value}}});
  chat.transcript.event(frame('auto'));
  assert.deepEqual(notices, []);
  chat.transcript.event(frame('ask'));
  assert.deepEqual(notices, []);
});

test('fixed-model agent settings never render a foreign native model catalog', async () => {
  const {Setup} = await import('../src/setup.mjs');
  const terminal = new Terminal();
  const setup = new Setup({view: 'models', values: {agent: 'fixed', model: 'configured-model'},
    authentication: {fixed: {model_selection: false}},
    model_choices: [{value: 'foreign-native-model', label: 'Foreign native model'}]}, terminal);
  const shown = setup.body.render(100).join('\n');
  assert.match(shown, /configured-model/);
  assert.match(shown, /model comes from its configuration file and cannot be changed here/);
  assert.doesNotMatch(shown, /Foreign native model|foreign-native-model|Enter a model ID|Refresh model list/);
});

test('/setup opens local setup without sending a message or ending the owner', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 10, canSetup: true});
  const running = chat.run();
  await until(client, state => state.connected);
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(resolve => setTimeout(resolve, 10));
  await chat.submit('/setup');
  assert.deepEqual(await running, {action: 'setup'});
  const state = (await client.snapshot()).state;
  assert.equal(state.closed, false);
  assert.equal(state.messages.length, 0);
  assert.equal((await call({op: 'writes'})).writes.some(row => row.submit), false);
});

test('welcome stays above restored history until a message is sent, and yields space to dialogs', {timeout: 15000}, async t => {
  const {client, call} = await fixture(t);
  const previous = await client.command('enqueue', {client_id: 'previous', request_id: 'one', text: 'Previous inspection'});
  await call({op: 'frame', frame: {kind: 'text_delta', turn_id: previous.id,
    data: {item_id: 'answer', text: Array.from({length: 80}, (_, i) => `Recorded observation ${i}`).join('\n')}}});
  await call({op: 'frame', frame: {kind: 'turn_finished', turn_id: previous.id, data: {status: 'completed'}}});
  await until(client, state => !state.active);
  const terminal = new Terminal();
  const chat = new Chat(client, {terminal, pollMs: 10, canSetup: true});
  const running = chat.run();
  await until(client, state => state.connected);
  for (let i = 0; i < 100 && !terminal.input; i++) await new Promise(resolve => setTimeout(resolve, 10));
  await chat.refresh();
  assert.equal(chat.headingWelcome, true);
  assert.equal(chat.welcome.returning, true);
  assert.match(chat.transcript.render(80).join('\n'), /Recorded observation 79/);
  const panel = chat.dialog(new Transcript());
  assert.equal(chat.headingWelcome, false);
  panel.hide();
  assert.equal(chat.headingWelcome, true);
  await chat.submit('Inspect the project');
  assert.equal(chat.headingWelcome, false);
  assert.equal((await client.snapshot()).state.messages.length, 2);
  await chat.submit('/setup');
  assert.deepEqual(await running, {action: 'setup'});
});

test('init reviews files only and Esc can leave before saving', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const selection = {robot: 'panda', sim: 'robosuite', bench: ''};
  for (const action of ['init', 'quit']) {
    const terminal = new Terminal();
    const setup = new Setup({init_only: true, project: '/project', values: {}, environments: [{selection}]}, terminal);
    const running = setup.run();
    const page = () => setup.body.render(80).join('\n');
    assert.match(page(), /Empty project/);
    assert.doesNotMatch(page(), /Resume/);
    terminal.input('\x1b[B'); terminal.input('\r'); terminal.input('\r'); terminal.input('\r');
    assert.match(page(), /panda \/ robosuite/);
    assert.match(page(), /Save project files/);
    assert.doesNotMatch(page(), /Agent|start new session/);
    if (action === 'init') terminal.input('\r');
    else { terminal.input('\x1b'); terminal.input('\x1b'); }
    const result = await running;
    assert.equal(result.action, action);
    if (action === 'init') assert.deepEqual(result.values, selection);
  }
});

test('setup keeps the selected explanation readable and returns to the review without applying a draft', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const {stripVTControlCharacters} = await import('node:util');
  const terminal = new Terminal();
  const values = {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one', model: 'm'};
  const setup = new Setup({values, choices: {agent: ['one']}}, terminal);
  const running = setup.run();
  const page = width => stripVTControlCharacters(setup.body.render(width).join('\n'));
  terminal.input('2');
  assert.match(page(58), /Use a project configuration or connect a robot/);
  assert.match(page(100), /Simulation +Explore a scene/);
  terminal.input('\x1b[B');
  assert.match(page(40).replace(/\s+/g, ' '), /Explore a scene or work on a benchmark task/);
  terminal.input('1'); terminal.input('2');
  assert.match(page(40), /Choose your coding agent/);
  terminal.input('\x1b'); terminal.input('\x1b'); terminal.input('\x1b');
  assert.match(page(40), /panda \/ robosuite/);
  assert.deepEqual(setup.values, values);
  assert.equal(setup.intent, 'start');
  terminal.input('\x1b');
  assert.equal((await running).action, 'quit');
});

test('first setup can back out after selecting a scene without falling into review', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const setup = new Setup({values: {}, choices: {agent: ['one']},
    environments: [{selection: {robot: 'panda', sim: 'robosuite', bench: ''}}]}, terminal);
  const running = setup.run();
  for (const input of ['2', '1', '1', '\x1b', '\x1b', '\x1b', '\x1b']) terminal.input(input);
  assert.equal(setup.done, true);
  assert.equal((await running).action, 'quit');
});

test('history and agent requests cannot promote a canceled change to a new connection', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const values = {robot: 'panda', sim: 'robosuite', bench: '', agent: 'one', model: 'm'};
  const choices = {agent: ['one', 'two']};
  const terminal = new Terminal();
  const setup = new Setup({values, choices}, terminal);
  const running = setup.run();
  for (const input of ['2', '1', '2', '2']) terminal.input(input);
  const request = await running;
  assert.equal(request.action, 'agent');
  const next = new Terminal();
  const changed = new Setup({...request, values: {...request.values, agent: 'two'}, choices}, next);
  const history = changed.run();
  for (const input of ['\x1b', '\x1b', '\x1b', '3']) next.input(input);
  const result = await history;
  assert.equal(result.action, 'history');
  assert.equal(result.intent, 'start');
  assert.equal(result.view, 'review');
  assert.deepEqual(result.values, values);
});

test('compact menus show the full focused label, even for models with the same prefix', async () => {
  const {selection} = await import('../src/selection.mjs');
  const {stripVTControlCharacters} = await import('node:util');
  const items = ['fast', 'balanced'].map(value => ({value, label: 'An example model with a long name ' + value,
    description: 'A shared description'}));
  const menu = selection(items, 4, {showDetail: true});
  for (const item of items) {
    const page = stripVTControlCharacters(menu.render(32).join(' ')).replace(/\s+/g, ' ');
    assert.ok(page.includes(item.label));
    assert.equal(menu.getSelectedItem().description, item.description);
    menu.handleInput('\x1b[B');
  }
});

test('a saved task plugin opens the chat agent picker and can be left unchanged', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const values = {agent: './plugin/observe.yaml', robot: 'panda', sim: 'robosuite'};
  for (const key of ['\x1b', '\r']) {
    const terminal = new Terminal();
    const setup = new Setup({values, choices: {agent: ['chat']},
      authentication: {[values.agent]: {conversation: false, title: 'Table camera'}}}, terminal);
    const running = setup.run();
    const page = setup.body.render(80).join('\n');
    assert.match(page, /Table camera does not support chat/);
    assert.doesNotMatch(page, /observe.yaml/);
    terminal.input(key);
    const result = await running;
    if (key === '\x1b') assert.equal(result.action, 'quit');
    else {
      assert.equal(result.agent, 'chat');
      assert.deepEqual(result.values, values);
    }
  }
});

test('review abbreviates only files inside the project and leaves launch paths intact', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const values = {robot: '/home/arm/panda.yaml', sim: '/home/arm-two/custom.yaml', agent: 'chat'};
  const terminal = new Terminal();
  const setup = new Setup({project: '/home/arm', values, choices: {agent: ['chat']}}, terminal);
  const running = setup.run();
  const page = setup.body.render(48).join('\n');
  assert.match(page, /\.\/panda.yaml/);
  assert.match(page, /\/home\/arm-two\/custom.yaml/);
  terminal.input('\r');
  assert.deepEqual((await running).values, values);
});

test('manually entering the saved task plugin still requests chat capability validation', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const values = {agent: 'task', robot: 'panda'};
  const setup = new Setup({values, choices: {agent: ['chat']},
    authentication: {task: {conversation: false, title: 'Task'}}}, terminal);
  const running = setup.run();
  setup.update('agent', 'task');
  assert.equal((await running).action, 'agent');
});

test('setup clears an unavailable pin without saving the default label', async () => {
  const {Setup} = await import('../src/setup.mjs');
  const terminal = new Terminal();
  const setup = new Setup({view: 'models', values: {agent: 'codex', model: 'old-id'},
    authentication: {codex: {default_model: 'Codex default'}}}, terminal);
  const running = setup.run();
  assert.match(setup.body.render(100).join('\n'), /Use configured default/);
  terminal.input('1');
  assert.equal(setup.values.model, '');
  assert.match(setup.body.render(100).join('\n'), /Model: Codex default/);
  terminal.input('\x04');
  await running;
});

test('native first launch reviews the robot and skips shared chat settings', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const selection = {robot: 'panda', sim: 'robosuite', bench: ''};
  const terminal = new Terminal();
  const setup = new Setup({native_agent: 'Codex', project: '/project',
    values: {}, environments: [{selection}]}, terminal);
  const running = setup.run();
  const page = () => setup.body.render(80).join('\n');
  assert.doesNotMatch(page(), /Empty project|Resume/);
  terminal.input('\x1b[B'); terminal.input('\r'); terminal.input('\r'); terminal.input('\r');
  assert.match(page(), /Open Codex in this project/);
  assert.match(page(), /start the simulation/);
  assert.match(page(), /Save environment and start/);
  terminal.input('\r');
  const result = await running;
  assert.equal(result.action, 'start');
  assert.equal(result.environment, 'simulation');
  assert.deepEqual(result.values, selection);
});

test('a new native project chooses a terminal after the simulation and can go back', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const setup = new Setup({native_agent: 'First', project: '/project', values: {},
    native_choices: [{value: 'first', label: 'First'}, {value: 'second', label: 'Second'}],
    environments: [{selection: {robot: 'panda', sim: 'robosuite', bench: ''}}]}, terminal);
  const running = setup.run();
  const page = () => setup.body.render(72).join('\n');
  const enter = () => terminal.input('\r');
  const down = () => terminal.input('\x1b[B');
  down(); enter(); enter(); enter();
  assert.match(page(), /Choose your coding agent/);
  assert.doesNotMatch(page(), /Agent settings|Authentication/);
  terminal.input('\x1b');
  assert.match(page(), /Choose an environment/);
  enter(); down(); enter();
  assert.match(page(), /Open Second in this project/);
  terminal.input('\x1b');
  assert.match(page(), /Choose your coding agent/);
  enter(); enter();
  const result = await running;
  assert.equal(result.environment, 'simulation');
  assert.equal(result.values.agent, 'second');
});

test('native agent review retains the real configuration and shows a driver warning', async () => {
  const {Setup} = await import('../src/screens.mjs');
  const terminal = new Terminal();
  const setup = new Setup({native_agent: 'First', values: {},
    native_choices: [{value: 'first', label: 'First'}]}, terminal);
  const running = setup.run();
  const enter = () => terminal.input('\r');
  enter();
  for (const c of 'robot.yaml') terminal.input(c);
  enter();
  assert.match(setup.body.render(80).join('\n'), /Choose your coding agent/);
  enter();
  assert.match(setup.body.render(80).join('\n'), /may start the drivers/);
  terminal.input('\x1b');
  terminal.input('\x1b');
  assert.equal(setup.values.robot, 'robot.yaml');
  enter(); enter();
  enter();
  const result = await running;
  assert.equal(result.environment, 'real');
  assert.deepEqual(result.values, {agent: 'first', robot: 'robot.yaml'});
});

test('long agent lists accept two digits and wait for Enter before opening a terminal', async () => {
  const {selection} = await import('../src/selection.mjs');
  const items = Array.from({length: 11}, (_, i) => ({value: i + 1, label: 'Agent ' + (i + 1)}));
  const menu = selection(items, 8);
  const picked = [];
  menu.onSelect = item => picked.push(item.value);
  for (const key of ['1', '2']) menu.handleInput(key);
  assert.equal(menu.getSelectedItem().value, 1);
  for (const key of ['1', '0']) menu.handleInput(key);
  assert.deepEqual(picked, []);
  assert.equal(menu.getSelectedItem().value, 10);
  for (const key of ['\r', '11', '\r', '1', '\x1b[B', '\r', '9', '\r']) menu.handleInput(key);
  assert.deepEqual(picked, [10, 11, 2, 9]);
});

// What a shared session means to the person in front of it, for every
// client: the commands a person can type, what the session's state says,
// and the notices its events carry. Pure: no terminal, no page. The browser
// loads this file as served; the terminal ships a copy of it (its source
// tree links here), so both read one text and only draw it their own way.

// `clients` says where a command means something: the terminal's own
// screens (tool folding, history, leaving) have no page counterpart, and
// the page retries an unconfirmed send with its Send button.
export const COMMANDS = [
  {name: 'help', description: 'Keyboard shortcuts and commands', clients: ['terminal', 'browser']},
  {name: 'setup', description: 'Configure a new session and keep this conversation in history', clients: ['terminal']},
  {name: 'tools', description: 'Expand or collapse a tool result', clients: ['terminal']},
  {name: 'files', description: 'Browse saved workspace files and images', clients: ['terminal', 'browser']},
  {name: 'addons', description: 'Browse optional tools, skills and guides for this project', clients: ['terminal']},
  {name: 'project', description: 'Manage skills, review finished work and choose how the agent saves useful methods', clients: ['terminal']},
  {name: 'robot', description: 'Robot connection status, logs, build and restart', clients: ['terminal', 'browser']},
  {name: 'watch', description: "See the robot's cameras live, in a browser", clients: ['terminal', 'browser']},
  {name: 'queue', description: 'Inspect, edit or withdraw queued messages', clients: ['terminal', 'browser']},
  {name: 'questions', description: 'Answer pending agent questions', clients: ['terminal', 'browser']},
  {name: 'resume', description: 'Open a saved conversation from this project; --all includes other projects', clients: ['terminal']},
  {name: 'end', description: 'Stop this session and free its resources; keep files and chat history', clients: ['terminal', 'browser']},
  {name: 'interrupt', description: 'Stop the current response and ask the robot to cancel its actions; waiting messages run next', clients: ['terminal', 'browser']},
  {name: 'continue', description: 'Continue paused messages', clients: ['terminal', 'browser']},
  {name: 'permissions', description: "Choose the agent's permission mode", clients: ['terminal', 'browser']},
  {name: 'model', description: 'Show the model, or change it: /model <name>', clients: ['terminal', 'browser']},
  {name: 'retry', description: 'Retry an unconfirmed message with the same request ID to avoid submitting it twice', clients: ['terminal']},
  {name: 'quit', description: 'Leave; you choose whether the session keeps running', clients: ['terminal']},
];

export const commandsFor = client => COMMANDS.filter(c => c.clients.includes(client));

export const messageText = message => message.display_text ?? message.text;

export function displayStatus(value) {
  return {accepted: 'Requested', running: 'Running', starting: 'Starting', completed: 'Finished',
    cancelled: 'Cancelled', canceled: 'Cancelled', interrupted: 'Interrupted', failed: 'Failed',
    unknown: 'Result unknown', queued: 'Waiting', dispatching: 'Sending',
    steering: 'Adding to the current response', steered: 'Added to the current response',
    withdrawn: 'Removed', reconciled: 'Outcome recorded', busy: 'Busy', skipped: 'Skipped',
    timed_out: 'Time limit reached', quota_limited: 'Usage limit reached',
    authentication_required: 'Sign-in needed', turn_limit: 'Turn limit reached',
    invalid_output: 'Could not read the result', cancel_requested: 'Stopping',
    stopped: 'Stopped', enabled: 'Enabled', paused: 'Paused'}[value] || value;
}

export function robotPrompt(operation) {
  const message = {
    start: 'Connect to the robot?\n\nOpenRUA will start the configured simulator or drivers, or check the existing service. Chat stays open.',
    restart: 'Restart the robot connection?\n\nOpenRUA will apply your project settings and restart the simulator or drivers it started. External drivers keep running while OpenRUA checks the connection. Chat stays open. Check the scene before sending more robot instructions.',
    stop: 'Stop this connection?\n\nOpenRUA stops the simulator or drivers it started. External drivers keep running and remain accessible over ROS. Chat stays open. This is not an emergency stop.',
    build: 'Prepare the robot software?\n\nOpenRUA will build the software configured in this project. Running drivers keep running.',
  }[operation];
  return message && message + '\nInstructions waiting for your review will not run automatically.';
}

export function permissionChoices(state) {
  return state?.setting_choices?.permissions ?? [];
}

// The agent's own commands (its /compact, its skills...), as it reported
// them; typed, they go to the agent as a message, as in its own terminal.
export function agentCommands(state) {
  const ours = new Set(COMMANDS.map(c => c.name));
  return (state?.agent_commands ?? [])
    .filter(c => !ours.has(c.name))
    .map(c => ({name: c.name, description: c.description || "the agent's own command"}));
}

// Split a typed line into a command: ours, the agent's, or none (a message).
export function parseCommand(text, state) {
  const trimmed = String(text).trim();
  if (!trimmed.startsWith('/')) return null;
  const [word, ...rest] = trimmed.split(/\s+/);
  const name = word.slice(1);
  if (COMMANDS.some(c => c.name === name)) return {kind: 'ours', name, args: rest};
  if (agentCommands(state).some(c => c.name === name)) return {kind: 'agent', name, args: rest};
  return {kind: 'unknown', name, args: rest};
}

// The session's state as one headline and its notes. A tone is a hint for
// colour: plain, muted, good, warn, bad, busy. `readOnly` for a retained
// conversation shown as history.
export function status(state, {readOnly = false} = {}) {
  if (readOnly) return {head: {kind: 'readonly', tone: 'muted', text: 'Viewing saved conversation. You cannot send messages here.'}, notes: []};
  if (!state) return {head: {kind: 'connecting', tone: 'muted', text: 'Connecting…'}, notes: []};
  const notes = [];
  if (state.robot) notes.push({tone: state.robot.status === 'ready' ? 'good' : 'warn', kind: 'robot',
    text: `robot ${state.robot.status} · /robot${state.robot.status === 'failed' ? ' logs' : ''}`});
  const maintenance = Object.values(state.maintenance ?? {}).at(-1);
  const startup = {running: 'starting', completed: 'ready', failed: 'failed'};
  const sameStatus = maintenance?.operation === 'start'
    ? Boolean(state.robot) && state.robot.status === startup[maintenance.status]
    : maintenance?.operation === 'restart' && maintenance.status === 'failed' && state.robot?.status === 'failed';
  if (maintenance && !sameStatus) notes.push({tone: maintenance.status === 'failed' || maintenance.status === 'unknown' ? 'warn' : 'plain',
    text: `${maintenance.operation}: ${maintenance.status} · /robot`});
  const checks = Object.entries(state.checks ?? {});
  const settingUp = !state.robot && checks.length > 0;
  if (settingUp) {
    const failed = checks.some(([, check]) => check.status === 'failed');
    notes.push({tone: failed ? 'warn' : 'plain', kind: 'setup',
      text: failed ? 'Robot setup needs attention' : 'Robot setup is not finished'});
  }
  if (checks.length) notes.push({tone: 'plain', kind: 'checks', checks,
    text: checks.map(([step, check]) => `${step} ${{passed: '✓', failed: '✗', running: '…'}[check.status] ?? ''}`).join(' ')});
  if (state.settings?.permissions && (!state.setting_controls || state.setting_controls.includes('permissions'))) {
    const current = permissionChoices(state).find(choice => choice.value === state.settings.permissions);
    notes.push({tone: 'muted', text: `Permissions: ${current?.label ?? state.settings.permissions}`});
  }
  const held = state.messages.filter(m => m.status === 'queued' && m.held_reason).length;
  if (held) notes.push({tone: 'warn', text: `${held} instruction${held === 1 ? ' needs' : 's need'} review. Open /queue.`});
  const queued = state.messages.filter(m => m.status === 'queued' && !m.held_reason).length;
  if (queued) notes.push({tone: 'plain', text: `${queued} waiting`});
  if (!(state.connected || state.closed)) notes.push({tone: 'warn',
    text: state.pause_reason?.startsWith('agent disconnected') ? state.pause_reason : 'agent disconnected'});
  const questions = Object.values(state.requests ?? {}).filter(r => r.status === 'pending');
  const asking = questions.length;
  if (asking) notes.push({tone: 'warn', kind: 'questions', text: `${asking} question${asking === 1 ? '' : 's'} to answer. Type a reply or open /questions.`});
  let head;
  if (state.closed) head = {kind: 'closed', tone: 'muted', text: 'Session stopped'};
  else if (state.paused) {
    if (state.pause_reason && (state.connected || !state.pause_reason.startsWith('agent disconnected')))
      notes.push({tone: 'warn', text: `Reason: ${state.pause_reason}`});
    head = {kind: 'paused', tone: 'warn', text: 'Messages are paused. Open /queue to review them.' +
      (state.connected ? ' Use /continue when ready.' : ' The agent is disconnected. Use /resume in the terminal to reconnect it.')};
  }
  else if (questions.some(request => !request.reply_as_message) || (asking && !state.active))
    head = {kind: 'waiting', tone: 'warn', text: 'Waiting for your response'};
  else if (state.active && state.messages.find(message => message.id === state.active)?.cancel_requested)
    head = {kind: 'interrupting', tone: 'busy', text: 'Interrupting…'};
  else if (state.active) head = {kind: 'working', tone: 'busy', text: 'Working…'};
  else {
    const chatOnly = settingUp || (state.robot && state.robot.status !== 'ready');
    head = {kind: 'ready', tone: chatOnly ? 'plain' : 'good', text: chatOnly ? 'Ready to chat' : 'Ready'};
  }
  return {head, notes};
}

// A notice an event carries for the person, or null.
export function notice(record) {
  const data = record?.data ?? {};
  if (record?.kind === 'session_reopened') return data.note ?? 'The robot connection has restarted. Check the scene before continuing. Earlier instructions will not run again automatically.';
  if (record?.kind === 'motion_canceled') {
    const {canceled = [], failed = []} = data;
    return [canceled.length ? `Cancellation acknowledged: ${canceled.join(', ')}` : '',
      failed.length ? `Cancellation unconfirmed for ${failed.join(', ')}: use the emergency stop if it still moves` : '']
      .filter(Boolean).join('\n') || null;
  }
  if (record?.kind === 'handed_over') return 'Updating the environment used by this session. This conversation stays open.'
    + (data.reason ? `\nReason: ${data.reason}` : '');
  if (record?.kind === 'agent_event' && data.kind === 'setting_rejected') {
    const {setting, value, reason} = data.data ?? {};
    return `The agent could not change ${setting} to ${value}${reason ? `: ${reason}` : '.'}`;
  }
  return null;
}

// Settings are state. Only a locally requested change needs a confirmation.
export class SettingChanges {
  constructor(notify) { this.notify = notify; this.pending = new Set(); }
  begin(values) {
    for (const change of this.pending)
      if (Object.keys(values).some(key => key in change.values)) this.pending.delete(change);
    const change = {values, sending: true, rejected: null};
    this.pending.add(change);
    return change;
  }
  cancel(change) { this.pending.delete(change); }
  clear() { this.pending.clear(); }
  receive(record, state) {
    if (record.kind !== 'agent_event' || !['setting', 'setting_rejected'].includes(record.data?.kind)) return false;
    const data = record.data.data;
    let handled = false;
    for (const change of [...this.pending]) {
      if (!(data.setting in change.values) || change.values[data.setting] !== data.value) continue;
      handled = true;
      if (record.data.kind === 'setting_rejected') change.rejected = notice(record);
      if (!change.sending) {
        try { this.complete(change, state); }
        catch (error) { this.notify(error.message); }
      }
    }
    return handled;
  }
  complete(change, state) {
    if (!this.pending.has(change)) return false;
    if (change.rejected) {
      this.cancel(change);
      throw new Error(change.rejected);
    }
    if (Object.entries(change.values).every(([key, value]) => state?.settings?.[key] === value)) {
      this.cancel(change);
      const values = change.values;
      this.notify(values.model !== undefined
        ? `Model changed to ${values.model}${values.effort === undefined ? '' : ` · ${values.effort}`}.`
        : values.permissions !== undefined
          ? `Permissions: ${permissionChoices(state).find(choice => choice.value === values.permissions)?.label || values.permissions}.`
          : `Reasoning effort: ${values.effort}.`);
      return true;
    }
    if (change.sending) this.notify(`Updating ${Object.keys(change.values).join(' and ')}…`);
    change.sending = false;
    return false;
  }
}

// What a typed line does while the agent waits on a question: answers it
// when it can (one question, no secret, free text or one of its choices),
// or needs the question's own view ("choose"); null when none is pending.
export function typedAnswer(state, text) {
  const pending = Object.values(state?.requests ?? {}).filter(r => r.status === 'pending');
  if (!pending.length) return null;
  const request = pending[0];
  const [question] = request.questions;
  const answer = String(text).trim();
  // A choice typed in any case is that choice, as the agent wrote it.
  const chosen = question.choices?.find(c => c.toLowerCase() === answer.toLowerCase());
  if (request.questions.length !== 1 || question.secret
      || (question.choices?.length && !question.allow_other && chosen === undefined))
    return {kind: 'choose', request_id: request.request_id};
  return {kind: 'answer', request_id: request.request_id, answers: {[question.id]: [chosen ?? answer]}};
}

// A tool call's one-line summary of what it was given: the command, the
// file, the pattern, or its arguments.
export function toolSummary(details) {
  if (details === undefined || details === null) return '';
  if (typeof details === 'object') {
    const value = details.command ?? details.file_path ?? details.path ?? details.pattern ?? details.url;
    if (typeof value === 'string') return value.split('\n')[0];
    const keys = Object.keys(details);
    if (!keys.length) return '';
    return keys.map(key => `${key}: ${typeof details[key] === 'string' ? details[key].split('\n')[0] : JSON.stringify(details[key])}`).join(', ');
  }
  return String(details);
}

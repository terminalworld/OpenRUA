import {Container, Input, Text} from '@earendil-works/pi-tui';
import {Screen} from './surface.mjs';
import {bold, muted, plain} from './view.mjs';
import {selection} from './selection.mjs';

export class Setup extends Screen {
  constructor(spec, terminal, host) {
    super(terminal, host);
    this.spec = spec; this.values = {...spec.values};
    this.authentication = {...spec.authentication}; this.positions = new Map();
    this.nativeAgent = spec.native_agent;
    this.nativeChoices = spec.native_choices || [];
    this.environmentOnly = spec.init_only || Boolean(this.nativeAgent);
    this.previousEnvironment = spec.previous_environment;
    this.intent = spec.intent || 'start';
    this.agentStep = spec.agent_step ?? spec.view === 'agent-step';
    this.ui.setHeading('OpenRUA · Setup', spec.project || spec.location);
    this.body = new Container(); this.ui.addChild(this.body);
    this.notice = new Text(plain(spec.notice), 0, 0);
    if (spec.notice) this.ui.addChild(this.notice);
    this.hints = new Text('', 0, 0); this.ui.setFooter(this.hints);
    const view = spec.view || ((this.values.robot || this.values.bench) ? 'review' : 'environment');
    if (this.authentication[this.values.agent]?.conversation === false && view !== 'environment') {
      this.chooseAgent(true, !this.previousEnvironment && Boolean(this.values.robot || this.values.bench));
    } else this.show(view);
  }
  show(view) {
    if (view === 'models') this.models();
    else if (view === 'agent' || view === 'agent-step') this.agentSettings();
    else if (view === 'choose-agent') this.chooseAgent();
    else if (view === 'environment') this.environment();
    else this.menu();
  }
  finish(result) {
    if (this.previousEnvironment && ['agent', 'models'].includes(result?.action)) {
      result.previous_environment = this.previousEnvironment;
    }
    super.finish(result);
  }
  submit(action) {
    const view = this.view === 'Environment' && !this.previousEnvironment ? 'environment' : 'review';
    this.finish({action, ...(this.nativeAgent ? {environment: this.environmentKind} : {}), values: {...this.values}, intent: this.intent, view, agent_step: this.agentStep});
  }
  list(path, title, items, select, back, {selected, summary = [], close = false} = {}) {
    this.body.clear(); this.view = path;
    this.body.addChild(new Text(muted(path), 0, 0));
    this.body.addChild(new Text(bold(title), 0, 0));
    for (const line of summary) this.body.addChild(new Text(line, 0, 0));
    this.body.addChild(new Text('', 0, 0));
    const menu = selection(items, Math.max(3, Math.min(8, (this.ui.terminal.rows || 24) - 10)), {showDetail: true});
    const at = items.findIndex(item => item.value === (selected ?? this.positions.get(path)));
    if (at >= 0) menu.setSelectedIndex(at);
    menu.onCancel = () => { this.positions.set(path, menu.getSelectedItem()?.value); back(); };
    menu.onSelect = item => { this.positions.set(path, item.value); select(item.value); };
    this.body.addChild(menu);
    this.hints.setText(muted(`↑/↓ Select · Enter Confirm · Esc ${close ? 'Close' : 'Back'} · Ctrl+D Quit`));
    this.ui.setFocus(menu); this.ui.requestRender();
  }
  environment() {
    if (this.previousEnvironment) {
      this.values = {...this.previousEnvironment.values};
      this.intent = this.previousEnvironment.intent;
    } else {
      this.intent = 'start';
    }
    this.list('Environment', 'Choose your environment', [
      {value: 'real', label: 'Real robot', description: this.nativeAgent ? 'Use a project configuration. For a new robot, run openrua connect.' : this.environmentOnly ? 'Use a configuration in this project' : 'Use a project configuration or connect a robot'},
      {value: 'simulation', label: 'Simulation', description: 'Explore a scene or work on a benchmark task'},
      ...(this.nativeAgent ? [] : [this.environmentOnly
        ? {value: 'empty', label: 'Empty project', description: 'Choose an environment later'}
        : {value: 'history', label: 'Resume a conversation…'}]),
    ], value => {
      this.environmentKind = value;
      if (value === 'real') this.real();
      else if (value === 'simulation') this.simulation();
      else if (value === 'empty') { this.values = {}; this.menu(); }
      else this.submit('history');
    }, () => this.previousEnvironment ? this.menu() : this.finish(), {close: !this.previousEnvironment});
  }
  real(revisit = false) {
    if (this.environmentOnly) {
      if (!revisit) this.values = {};
      return this.edit('robot', 'Robot configuration path in this project', true, () => this.environment(), () => this.chooseAgent());
    }
    this.list('Environment › Real robot', 'Choose a connection', [
      {value: 'project', label: 'Use a project configuration…'},
      {value: 'new', label: 'Connect a new robot…'},
    ], value => {
      this.values.sim = ''; this.values.bench = '';
      if (value === 'new') { this.intent = 'connect'; this.values.robot = ''; this.chooseAgent(); }
      else this.edit('robot', 'Robot configuration path', true, () => this.real(), () => this.chooseAgent());
    }, () => this.environment());
  }
  simulation() {
    this.list('Environment › Simulation', 'Choose a simulation', [
      {value: 'scene', label: 'Simulation scene', description: 'Explore a simulated environment'},
      {value: 'benchmark', label: 'Benchmark environment', description: 'Explore a task without running a batch'},
    ], value => this.environments(value === 'benchmark'), () => this.environment());
  }
  environments(benchmark) {
    const rows = (this.spec.environments || []).filter(row => row.selection.sim && Boolean(row.selection.bench) === benchmark);
    const items = rows.map((row, index) => ({value: String(index),
      label: plain(benchmark ? row.selection.bench : `${row.selection.robot} / ${row.selection.sim}`),
      description: plain(row.label || '')}));
    items.push({value: 'custom', label: benchmark ? 'Use a benchmark configuration…' : 'Use a simulator configuration…'});
    this.list(`Environment › Simulation › ${benchmark ? 'Benchmark' : 'Scene'}`, 'Choose an environment', items, value => {
      this.intent = 'start';
      if (value === 'custom') {
        this.values.bench = ''; this.values.sim = ''; this.values.robot = '';
        this.edit(benchmark ? 'bench' : 'sim', benchmark ? 'Benchmark configuration path' : 'Simulator configuration path', true,
          () => this.environments(benchmark), !benchmark
            ? () => this.edit('robot', 'Robot type or configuration', true, () => this.environments(false), () => this.chooseAgent())
            : () => this.chooseAgent());
      } else { Object.assign(this.values, rows[Number(value)].selection); this.chooseAgent(); }
    }, () => this.simulation());
  }
  menu() {
    this.previousEnvironment = null;
    this.agentStep = false;
    const empty = this.environmentOnly ? 'Empty project' : 'Not selected';
    const prefix = this.spec.project && this.spec.project + '/';
    const paths = (this.values.bench ? [this.values.bench] : [this.values.robot, this.values.sim])
      .filter(Boolean).map(value => prefix && value.startsWith(prefix) ? './' + value.slice(prefix.length) : value);
    const environment = this.intent === 'connect' ? 'Real robot / New connection'
      : paths.join(paths.some(value => value.includes('/')) ? '\n  ' : ' / ') || empty;
    if (this.nativeAgent) {
      const chosen = this.nativeChoices.find(item => item.value === this.values.agent);
      const back = () => chosen ? this.chooseAgent() : this.environment();
      return this.list('Review', 'Start this robot session?', [
        {value: 'start', label: chosen && !chosen.temporary ? 'Save project and start' : 'Save environment and start'},
        ...(chosen ? [{value: 'agent', label: 'Change agent…'}] : []),
        {value: 'environment', label: 'Change environment…'},
      ], value => value === 'start' ? this.submit('start') : value === 'agent' ? this.chooseAgent() : this.environment(), back,
      {summary: [plain(environment), muted(`Open ${plain(chosen?.label || this.nativeAgent)} in this project.`),
        ...(chosen?.temporary ? [muted('This personal plugin applies to this launch only.')] : []),
        muted(this.environmentKind === 'simulation' ? 'OpenRUA will start the simulation.'
          : 'OpenRUA may start the drivers in your robot configuration.')]});
    }
    if (this.environmentOnly) {
      return this.list('Review', 'Prepare project files?', [
        {value: 'init', label: 'Save project files'},
        {value: 'environment', label: 'Change environment…'},
      ], value => value === 'init' ? this.submit('init') : this.environment(), () => this.environment(),
      {summary: [plain(environment),
        muted('No session or drivers will start.')]});
    }
    this.list('Review', 'Review your project', [
      {value: 'start', label: this.intent === 'connect' ? 'Connect robot'
        : this.spec.previous_session ? 'Save project and start new session' : 'Save project and start'},
      {value: 'environment', label: 'Change environment…'},
      {value: 'agent', label: 'Agent settings…'},
      {value: 'advanced', label: 'Advanced options…'},
      {value: 'history', label: 'Resume a conversation…'},
    ], value => {
      if (value === 'environment') {
        this.previousEnvironment = {values: {...this.values}, intent: this.intent};
        this.environment();
      }
      else if (value === 'agent') this.agentSettings();
      else if (value === 'advanced') this.advanced();
      else if (value === 'history') this.submit('history');
      else this.submit(this.intent === 'connect' ? 'connect' : 'start');
    }, () => this.finish(), {close: true, summary: [
      ...(this.spec.previous_session ? [muted('This opens a new conversation. You can find this one in /resume.'), ''] : []),
      bold('Environment'), `  ${plain(environment)}`, bold('Agent'),
      `  ${plain(this.authentication[this.values.agent]?.title || this.values.agent || 'Configured default agent')} · ${plain(this.modelLabel())}`]});
  }
  chooseAgent(step = true, close = false) {
    if (this.nativeChoices.length) {
      return this.list('Agent', 'Choose your coding agent', this.nativeChoices, value => {
        this.values.agent = value;
        this.menu();
      }, () => this.environmentKind === 'real' ? this.real(true) : this.environments(Boolean(this.values.bench)),
      {selected: this.values.agent, summary: [muted('OpenRUA will launch the agent’s own terminal.')]});
    }
    if (this.environmentOnly) return this.menu();
    this.agentStep = step;
    const names = [...(this.spec.choices.agent || [])];
    const current = this.authentication[this.values.agent];
    const unavailable = current?.conversation === false;
    if (this.values.agent && !unavailable && !names.includes(this.values.agent)) names.unshift(this.values.agent);
    const items = names.map(value => {
      const facts = this.authentication[value] || {};
      return {value, label: `${this.values.agent === value ? '✓ ' : ''}${plain(facts.title || value)}`,
        description: [facts.version, facts.default_model || facts.model || this.spec.models?.[value]].filter(Boolean).map(plain).join(' · ')};
    });
    items.push({value: '\0custom', label: 'Other agent or configuration file…'});
    const back = () => !step ? this.agentSettings() : this.intent === 'connect' || !(this.values.sim || this.values.bench)
      ? this.real() : this.environments(Boolean(this.values.bench));
    this.list('Agent', 'Choose your coding agent', items, value => {
      this.returnTo = () => this.agentSettings();
      if (value === '\0custom') this.edit('agent', 'Agent name or configuration file', true, () => this.chooseAgent(step, close));
      else this.update('agent', value);
    }, close ? () => this.finish() : back, {selected: this.values.agent, close,
      summary: unavailable ? [plain(current.title) + ' does not support chat. Choose an agent to continue.'] : []});
  }
  modelLabel() {
    return this.values.model || (this.values.bench ? 'Use configured default'
      : this.authentication[this.values.agent]?.default_model || 'Agent default');
  }
  agentSettings() {
    const rows = [...(this.agentStep ? [{value: 'continue', label: 'Continue to review'}] : []),
      {value: 'agent', label: `Coding agent: ${plain(this.authentication[this.values.agent]?.title || this.values.agent || 'Configured default agent')}`},
      {value: 'model', label: `Model: ${plain(this.modelLabel())}`}];
    if (Object.hasOwn(this.values, 'auth_mode')) rows.push({value: 'auth_mode', label: `Authentication: ${this.authLabel(this.values.auth_mode)}`});
    if (this.values.auth_mode === 'api') rows.push({value: 'api_key_file', label: `API key file: ${plain(this.values.api_key_file || 'Not selected')}`});
    rows.push({value: 'back', label: 'Back'});
    this.list('Agent', 'Agent settings', rows, value => value === 'continue' ? this.menu()
      : value === 'back' ? this.agentStep ? this.chooseAgent() : this.menu()
      : value === 'agent' ? this.chooseAgent(this.agentStep)
      : value === 'model' ? this.authentication[this.values.agent]?.model_selection === false
        ? this.models() : this.submit('models') : this.edit(value,
      {agent: 'Coding agent', model: 'Model ID', auth_mode: 'Authentication', api_key_file: 'API key file path'}[value], false,
      () => this.agentSettings()), () => this.agentStep ? this.chooseAgent() : this.menu());
  }
  models() {
    const selectionAllowed = this.authentication[this.values.agent]?.model_selection !== false;
    const rows = (selectionAllowed ? this.spec.model_choices || [] : []).map(row => ({value: row.value,
      label: plain(row.label || row.value), description: plain(row.description || '')}));
    this.list('Agent › Model', 'Select Model', [
      ...(selectionAllowed ? [
        {value: '', label: 'Use configured default', description: 'Let the benchmark or agent choose the model'},
        ...rows,
        {value: '\0reload', label: 'Refresh model list'},
        {value: '\0custom', label: 'Enter a model ID…'}] : []),
      {value: '\0back', label: 'Back'},
    ], value => {
      if (value === '\0back') this.agentSettings();
      else if (value === '\0reload') this.submit('models');
      else if (value === '\0custom') this.edit('model', 'Model ID', true, () => this.models(), () => this.agentSettings());
      else { this.values.model = value; this.agentSettings(); }
    }, () => this.agentSettings(), {selected: this.values.model,
      summary: [muted(`Current model: ${plain(this.modelLabel())}`),
        ...(!selectionAllowed ? [muted('This agent is in preview. Its model comes from its configuration file and cannot be changed here.')] : [])]});
  }
  advanced() {
    this.list('Advanced', 'Advanced options', [
      {value: 'name', label: `Session name: ${plain(this.values.name || 'Automatic')}`},
      ...(this.intent !== 'connect' ? [{value: 'check', label: 'Save project settings and check setup'}] : []),
      {value: 'back', label: 'Back'},
    ], value => value === 'back' ? this.menu() : value === 'check' ? this.submit('check')
      : this.edit('name', 'Session name', false, () => this.advanced()), () => this.menu());
  }
  update(key, value) {
    if (key === 'agent' && (value.trim() !== this.values.agent || this.authentication[value.trim()]?.conversation === false)) {
      this.finish({action: 'agent', agent: value.trim(), values: {...this.values},
        view: this.agentStep ? 'agent-step' : 'agent', intent: this.intent}); return;
    }
    this.values[key] = value.trim();
    if (key === 'auth_mode' && value === 'native') this.values.api_key_file = '';
    const fields = ['robot', 'sim', 'bench'];
    if (this.spec.environments != null && fields.includes(key) && !this.customEdit) {
      for (const child of fields.slice(fields.indexOf(key) + 1)) {
        const choices = this.options(child);
        if (!choices.includes(this.values[child])) this.values[child] = choices.length === 1 ? choices[0] : '';
      }
    }
    if (fields.includes(key)) this.intent = 'start';
    this.returnTo ? this.returnTo() : this.menu();
  }
  options(key) {
    if (key === 'auth_mode') return this.authentication[this.values.agent]?.api ? ['native', 'api'] : ['native'];
    const fields = ['robot', 'sim', 'bench'];
    if (this.spec.environments == null || !fields.includes(key)) return this.spec.choices[key] || [];
    const before = fields.slice(0, fields.indexOf(key));
    return [...new Set(this.spec.environments.filter(row => before.every(k => !this.values[k] || this.values[k] === row.selection[k]))
      .map(row => row.selection[key]))].sort();
  }
  authLabel(mode) {
    return mode === 'api' ? 'API key (billed separately)'
      : `${plain(this.authentication[this.values.agent]?.title || 'Agent')} account`;
  }
  edit(key, label, custom = false, back = () => this.menu(), after) {
    this.returnTo = after || (['agent', 'model', 'auth_mode', 'api_key_file'].includes(key) ? () => this.agentSettings() : () => this.menu());
    this.customEdit = custom;
    const choices = custom ? [] : this.options(key);
    if (choices.length) {
      this.list(label, label, [
        ...choices.map(value => ({value, label: key === 'auth_mode' ? this.authLabel(value) : plain(value) || 'Simulation scene'})),
        ...(!['auth_mode', 'robot', 'sim', 'bench'].includes(key) ? [{value: '\0custom', label: 'Enter a name or configuration file…'}] : []),
      ], value => value === '\0custom' ? this.edit(key, label, true, back) : this.update(key, value), back,
      {selected: this.values[key], summary: key === 'auth_mode' && this.authentication[this.values.agent]?.native_hint
        ? [muted(plain(this.authentication[this.values.agent].native_hint))] : []});
      return;
    }
    this.body.clear(); this.body.addChild(new Text(bold(label), 0, 1));
    if (key === 'api_key_file') this.body.addChild(new Text('Enter the path to the key file. Do not paste the key here.', 0, 1));
    const input = new Input({prompt: '› '});
    if (!custom || (this.nativeAgent && this.environmentKind === 'real' && key === 'robot')) {
      input.setValue(this.values[key] || '');
    }
    input.onEscape = back; input.onSubmit = value => this.update(key, value);
    this.body.addChild(input); this.hints.setText(muted('Enter Confirm · Esc Back'));
    this.ui.setFocus(input); this.ui.requestRender();
  }
}

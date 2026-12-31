import {Text} from '@earendil-works/pi-tui';
import {Screen} from './surface.mjs';
import {selection} from './selection.mjs';
import {muted, plain} from './view.mjs';

export class Repair extends Screen {
  constructor(spec, terminal, host) {
    super(terminal, host);
    this.ui.setHeading(spec.personal ? 'OpenRUA · Personal settings' : 'OpenRUA · Project settings', spec.personal ? '' : spec.project);
    if (spec.passed) {
      this.ui.addChild(new Text(plain(spec.passed) + '\nNo robot was started. Repeat your original command when you are ready.', 0, 1));
    } else {
      this.ui.addChild(new Text(plain(spec.message), 0, 1));
      if (spec.hint) this.ui.addChild(new Text(plain(spec.hint), 0, 0));
      this.ui.addChild(new Text('Edit in another window. Checking will not start the robot.', 0, 1));
    }
    const rows = spec.passed ? [{value: 'quit', label: 'Close'}] : [
      {value: 'check', label: 'Check again'},
      ...(!spec.personal ? [{value: 'agent', label: 'Get a prompt for my coding agent'}] : []),
      {value: 'quit', label: 'Exit'},
    ];
    const menu = selection(rows, 3);
    menu.onSelect = item => this.finish({action: item.value});
    menu.onCancel = () => this.finish();
    this.ui.setFooter(new Text(muted(spec.passed ? 'Enter Close' : '↑/↓ Select · Enter Confirm · Esc Exit\nPgUp/PgDn Scroll'), 0, 0));
    this.ui.addChild(menu); this.ui.setFocus(menu);
  }
}

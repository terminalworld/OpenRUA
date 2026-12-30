"""Run a camera check through the headless agent interface without a model."""

from openrua.agents import Agent


class Observe(Agent):
    def launch_argv(self, sandbox, prompt, model, max_turns, proxy, **kwargs):
        camera = 'robot0_eye_in_hand' if 'wrist view' in prompt else 'agentview'
        # The shared manifest path also works with OpenRUA 0.37.0.
        return [*self.exec_argv(sandbox), 'python3', 'scripts/observe_table.py',
                '--machine', '/robot/machine.yaml', '--camera', camera]


HOOKS = Observe

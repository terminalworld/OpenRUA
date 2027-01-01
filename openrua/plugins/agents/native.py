"""Native terminals that handle sign-in inside their own sandbox."""
from openrua.agents.base import Agent


_PROMPT_FLAGS = {
    "copilot": "--interactive",
    "grok": None,
    "opencode": "--prompt",
    "pi": None,
    "qwen": "--prompt-interactive",
}


class NativeTerminal(Agent):
    model_selection = False
    sandbox_login = True

    def login_hint(self, creds_home):
        return f"Run openrua agent {self.name} and sign in when the agent opens."

    def interactive_argv(self, sandbox, model, proxy, options=None, prompt=None, limits=None, **kwargs):
        limits = limits or {}
        if proxy or limits.get("internet") == "model-only":
            raise ValueError("This preview cannot restrict network access to the model service.")
        if any(limits.get(key) is False for key in ("web_search", "account_connectors")):
            raise ValueError("This preview cannot disable web search or account connectors through OpenRUA.")
        if options:
            raise ValueError("Choose settings in the native terminal.")
        env = ["-e", "HOME=/home/robot"]
        if self.binary == "dsh":
            if prompt or (model and model != self.default_model):
                raise ValueError("Run openrua agent deepseek without --model or an opening message. "
                                 "Choose a model with /model in DeepSeek Harness.")
            # Workspace-write permits /tmp but blocks ~/.ros and Fast DDS shared memory.
            env.extend(["-e", "ROS_HOME=/tmp/ros", "-e", "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"])
            return [*self.exec_argv(sandbox, env, interactive=True), self.binary, "--profile", "pi-tui"]
        argv = [*self.exec_argv(sandbox, env, interactive=True), self.binary]
        if model and model != self.default_model:
            if self.binary == "pi":
                if model.startswith("-"):
                    raise ValueError("Choose a Pi model name or provider/model.")
                argv.extend(["--model", model])
            else:
                argv.append("--model=" + model)
        if prompt:
            # MCode can dispatch a subcommand even after --. Pi expands @files.
            if self.binary == "mcode":
                raise ValueError("Open MiniMax Code with openrua agent mcode and type your message there.")
            if self.binary == "pi" and prompt.startswith("@"):
                raise ValueError("Pi treats @ as a file reference. Type this message directly in Pi.")
            if flag := _PROMPT_FLAGS[self.binary]:
                argv.append(flag + "=" + prompt)
            else:
                argv.extend(["--", prompt])
        return argv


HOOKS = NativeTerminal

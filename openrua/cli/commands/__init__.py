"""One module per verb, each with ``add_parser(sub)`` and ``run(args)``.

Registration order is the ``--help`` order.
"""

from openrua.cli.commands import (addons, agent, bench, build, clean, config, connect, demo, doctor, down,
                                  execute, history, init, list, login, probe, ps, up, serve, session, skills, update)

COMMANDS = (list, init, addons, build, update, execute, up, connect, serve, session, agent, history, down, bench, ps, demo, probe, config, skills, login, clean, doctor)

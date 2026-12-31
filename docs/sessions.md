---
summary: Shared terminal and browser chat, queue operations, retained files, and session API contracts
read_when:
  - You want to manage a shared robot conversation or inspect saved observations
  - You are implementing a client or checking session lifecycle and validation limits
---

# Shared robot sessions

For a first run, follow [Your first shared robot session](../examples/shared-session.md).
It covers preparation, TUI, browser and CLI input, expected results, SSH forwarding,
and shutdown. The commands below are the operation reference; implementation
boundaries and validation evidence follow the user-facing instructions.

The `openrua.sessions` package coordinates user messages and native agent
connections. It does not plan robot actions or replace the coding agent's own
workflow. The local service connects the existing robot startup path to
this coordinator. Terminal, browser and session commands use the same HTTP API.

For a chat-first terminal with streamed replies, collapsible tools and an
editable queue, see [Terminal chat](terminal.md). It uses this same service.

## View a saved conversation

Run [`openrua history`](projects.md#read-a-previous-shared-conversation)
to read a previous chat without restarting the agent or robot. Use
`openrua --resume` when you want to continue a shared conversation.
Resuming a stopped project can start its simulator or drivers again.
If a native session may still own the robot in this project, you can read
the messages in the terminal. Run `openrua ps --sessions` in the project
to find the native session before deciding whether to stop it.

## Start and connect

Run `openrua --shared` to create a shared chat with an automatic ID.
Plain `openrua` opens [your agent's terminal](projects.md#start-directly-in-your-coding-agents-terminal).
For a new shared chat,
the current directory is its persistent project, confirmed with a workspace
trust question on first use. `--workspace DIR` chooses another directory.
See [robot projects](projects.md) for file organization and continuing work.
`openrua --resume` finds a previous conversation in this project and `--name NAME` explicitly
starts or reconnects to a named session;
`openrua --gui` selects the browser.
Choose **Save project and start** in keyboard setup to set up Docker and the agent's
sign-in when they are missing, prepare the agent environment and check it;
**Advanced options → Save project settings and check setup** saves project
settings and reports what still needs preparation. It does not download,
build or start resources. Explicit API configuration remains a choice of your own; OpenRUA never changes billing mode
for you. The service runs in the background,
with startup output in `~/.openrua/launches/<name>/service.log`.
The conversation becomes available before the robot is ready. Missing robot
images are prepared in the background; driver or build failure leaves the
agent available to inspect logs and work on the project.

To come back, `openrua --resume` lists this project's conversations, running ones first;
`openrua --resume --all` includes other projects and older unassigned sessions.
`openrua --name NAME` reconnects in the terminal; add `--gui` for the browser.
`/setup` opens project configuration inside terminal chat. Starting from that
screen creates and switches to a new conversation. Before leaving, choose whether
to keep execution resources running: **No** is selected by default and stops the
previous session's owned resources; **Yes** keeps them running in the background.
A robot that is still starting is stopped without waiting for it to become ready.
Project files and conversation history are retained either way. The same choice
appears on terminal exit and when switching through `/resume`. Cancelling setup
or history selection before confirming departure leaves the current session
unchanged. Model and permission menus still adjust the current conversation's
supported next-turn settings.

Stopping an agent can take time while it finishes cleanup. If stopping is slow,
check `~/.openrua/launches/<name>/service.log`. It shows separate times for
pending robot work, agent shutdown and resource cleanup.

The leave page includes Back, and Escape also returns without stopping anything.
Ctrl+C or Ctrl+D requires a second press before opening that page; `/quit`
opens it directly. While the agent is working, Ctrl+C interrupts its response
instead of leaving.

Startup options cannot change a running conversation. The agent's original terminal (`openrua up`,
then `openrua agent`) is a separate session that cannot take over a shared
conversation, and `openrua exec` holds no conversation at all
([first task](../examples/first-task.md)).

Selecting a confirmed ended project conversation reconnects its native agent
conversation to fresh robot resources. It withdraws the old queue and sends
no historical actions. The next user instruction includes a reminder to
inspect the current machine and scene. Older records and sessions whose execution owner is unavailable
remain read-only; [project history](projects.md#resume-a-conversation) explains
the distinction.

The following foreground form is useful for development and debugging:

Use the same robot, simulator, benchmark and agent selections as `up`. The
sandbox images and native agent login must already be configured; see
[install.md](install.md). For example, in the execution terminal:

```sh
openrua serve panda --sim robosuite --name shared --agent claude-code
```

`serve` stays in the foreground and owns the robot, sandbox and native agent
process. Keep it running when leaving a client. In another terminal:

```sh
openrua --name shared
openrua session --name shared send "Describe what you observed."
openrua session --name shared status
```

The terminal and browser submit to the same queue. `session send` submits a
message and returns after acceptance. A message sent while a turn runs joins
that turn when the agent can take one (Claude Code, Codex); otherwise it waits
in the queue. Leaving the terminal asks whether to stop its execution resources
or keep them running. To inspect retained events without submitting a message:

```sh
openrua session --name shared events
openrua session --name shared events --after 42
```

The cursor is an event sequence number. Raw and normalized events are both
retained; reconnecting never reruns old commands. `send` prints its client and
request IDs before sending. After a lost acknowledgement, inspect status or
retry the same text using both `--client-id` and `--request-id`.

`status` and `events` also work after the service stops. If the endpoint is
missing, invalid or unreachable, these commands read the retained database and
warn on stderr that the recorded execution status may be stale. JSON on stdout
keeps the same format, including event cursors and limits. Inspection does not
restart resources, change the queue or confirm that robot motion has stopped.
Commands such as `send`, `resume` and `end` still require the live service.
Robot resource metadata is replaced as a complete snapshot, so concurrent
readers do not see a partially written record. A failed write preserves the
previous record and reports an error; that record is not proof of current
physical robot state.

## Browser client

`openrua --gui` starts a session in the browser, and `openrua --gui --name NAME`
opens a running one there. With `serve` running, the explicit form from another
terminal is:

```sh
openrua session --name shared web
# Print the address and access token without launching a browser:
openrua session --name shared web --no-open
```

Paste the displayed token into the page. This command explicitly prints a
credential; keep it private. The browser keeps the token only in memory, never
in the URL or browser storage. Reloading requires pasting it again. The client
and any unacknowledged outgoing message IDs are kept in tab session storage,
so a retry after a lost response uses the original request identity.

The page shows messages from all clients, streamed agent text, tool activity,
and queued instructions. You can edit or withdraw queued messages, interrupt
the current turn, confirm queue continuation, and answer native agent questions.
The **Cameras** panel shows the robot's cameras live, one at a time, a few
frames a second: press **Watch** (or type `/watch`). Nothing is read from the
cameras until someone watches, and reading stops when the tab is hidden or
**Stop** is pressed (the service stops its grabber a little after the last
request). A simulated camera renders only while it is read and the world moves
only while a command runs, so between commands the picture holds still and a
motion arrives as its end state.
The **Agent** panel uses the selected agent's native permission modes and model
choices, and lists its own commands. The message box takes the same `/` commands as the terminal where
they mean something on a page (`/help` lists them; `/permissions default`,
`/model <name>`, `/interrupt`, ...); the agent's own commands go to the agent.
Under the execution state, the page shows the notes the terminal's status line
shows: a stopped robot, the checks while connecting a robot, permissions,
queued messages, a disconnected agent, pending questions, a quiet minute. Both
read them from one shared file, `openrua/web/session.mjs`.
If the execution result is unknown, record what you checked before continuing.
Ending waits for the resource owner and displays the resulting retained state;
a failed shutdown is not displayed as a successful end.
If either native-process cleanup or robot-resource shutdown fails, the session
remains open for inspection and an explicit end retry. Its queue stays paused;
an unfinished turn is marked unknown. The owner retains its execution lock
until native cleanup succeeds, and retries skip resources already stopped.

Closing the page or selecting **Disconnect** leaves the execution host running.
Reconnecting reloads the retained conversation without submitting old messages.
The layout supports narrow screens, but the service is still local-only; this
is not a remotely hosted app or a native mobile app. Agent text is rendered as
plain text, not executable HTML.

### Workspace files

In terminal history, `/files` also reads the workspace of an ended or
unavailable conversation. The viewer uses its recorded workspace location,
including an explicitly configured external directory. It starts no execution
resources and rejects commands and shutdown requests at the server boundary.
The temporary local file viewer closes when you leave that history screen;
missing workspace files do not prevent reading the retained transcript.

The terminal browses these same files through `/files`, using keyboard
selection and read-only previews. Browsing does not send an agent instruction. See
[terminal controls](terminal.md#current-scope) for preview support and keyboard
navigation. The browser panel below also supports image viewing and downloads.

The **Workspace files** panel lists the agent's actual workspace, including an
explicitly selected workspace directory. Select a directory or enter its relative
path, then use **Refresh** to see new artifacts. Images saved by the agent can
be previewed with their file modification time; these are saved observations,
not a live camera feed. UTF-8 files such as Python programs and notes appear as
plain text. Other files, including numerical arrays, can be downloaded for local
inspection. Browsing never sends a message to the agent or requests robot data.

The reader is restricted to the recorded workspace root, not the surrounding
native profile, session database or credentials. It does not follow symlinks or
open special files. The initial local reader limits each file to 16 MiB and each
directory listing to 1,000 entries; a truncated listing is marked. For larger
files, use the terminal. If a file changes while being read, refresh and try
again. A preview reflects the bytes read at that time, not subsequent changes.
File browsing is available while the service is running; after ending, retained
files remain accessible on disk.

## Select a model and reasoning level

In the terminal, `/model` opens the native agent's model list with the
current model selected. Choose a model, then its reasoning level when it
offers several. The current model keeps its current level highlighted;
another model starts at its native default. A model with one supported
level applies directly. Escape from the reasoning picker returns to the
model list without changing either setting. Confirmation applies the model
and level together. `/model effort` changes only the current model's level;
`/model <id>` remains available for custom models.

Codex changes apply to the next turn. Messages sent while Codex works can join
the existing turn and keep its model. The terminal shows the dispatched
turn's settings separately from the next-turn selection. The snapshot records
the settings used when OpenRUA dispatched that turn.
Older turns without a snapshot show that the running model was not reported.
For an agent that does not declare next-turn application, the snapshot is
labeled **turn started with**, alongside its latest model setting.

## Maintain the robot in the same conversation

The project conversation, native agent connection, and robot runtime have
separate lifetimes. The robot status is shown alongside chat readiness.
Startup or driver failure does not require leaving chat or restarting OpenRUA.

Ask the agent to inspect or apply your driver changes, or use `/robot` in the
terminal. The menu provides status, driver/build logs, build, start, stop and
restart. The browser accepts `/robot status`, `/robot logs`,
`/robot build`, `/robot start`, `/robot stop` and `/robot restart`.
The equivalent command-line operations use the same owner:

```sh
openrua session --name shared robot status
openrua session --name shared robot logs
openrua session --name shared robot restart --request-id MY_UNIQUE_REQUEST
```

The agent's terminal has a session-scoped command:

```sh
python3 /openrua-runtime/robot.py --help
python3 /openrua-runtime/robot.py restart --wait
```

This command reaches only the current session's declared resources through a
private Unix socket. Ordinary robot sessions receive no general Docker socket.
For an external robot configuration, `/adapter/` exposes its maintained source
folder; `robot.py status` names its configuration. `/workspace/.openrua/runtime/machine.yaml` remains
connection material generated from configuration, not a live observation.

The status field `service_owner` identifies who runs the simulator or drivers.

* With `external`, Stop ends connection monitoring. Restart checks the existing
  ROS graph again. The drivers keep running and the sandbox still has ROS access.
* With `openrua`, Stop shuts down the managed simulator or drivers. Restart
  starts a fresh instance.

To change who manages the drivers, end the old session, verify the running
services and start a new session. A restart keeps the original ownership.

Build leaves the current connection running. A managed restart rereads maintained files,
checks prerequisites and referenced files before stopping a working driver, and
creates a new driver instance from current configuration and image tags. A
failed stop retains ownership and prevents a competing start. Startup failure
retains logs and the agent environment for further repair. Restarting a simulated
robot recreates its scene from the configured initial state.

Driver-only updates retain the agent process. A change to the ROS tool image,
distro or network needs an internal environment handover: tools are prepared
first, the active turn finishes, and the native conversation resumes in the
replacement environment through the same frontend and service. An agent request
returns acceptance immediately; `--wait` returns on a pending handover so the
agent can finish its own turn. Failed replacement attempts to restore the prior
maintenance environment without starting a robot. If Docker itself cannot run
either environment, the service still exposes status, logs and retry operations.

Resource operations have durable request IDs. A lost acknowledgement can be
retried with the same ID and operation; it returns the retained result rather
than executing again. Work interrupted by a lost owner is reported as unknown
and is not replayed. Inspect operation status before choosing a new request.

Instructions already queued at a connection fault or update remain **held for
review** after reconnection. `/queue` lets you inspect, edit, withdraw, or
explicitly send one held instruction; the browser offers the same action.
New repair messages can be processed without releasing those earlier tasks.
Native disconnection and uncertain execution retain their separate pause and
reconciliation rules. A restart is not proof of a physical stop or controller
state; reacquire current observations before robot work.

## Pause, input and end

`status` includes message IDs, queued message revisions, `pause_id`, and pending
questions. Use those identities explicitly:

```sh
openrua session --name shared interrupt MESSAGE_ID
openrua session --name shared edit MESSAGE_ID "Revised instruction" --revision 0
openrua session --name shared withdraw MESSAGE_ID
openrua session --name shared resume PAUSE_ID
openrua session --name shared respond REQUEST_ID '{"question-id":["answer"]}'
openrua session --name shared configure permissions auto   # Claude Code native mode; model <name>
```

The selected plugin supplies its native permission default: Claude Code Auto
or Codex automatic review. `/permissions` lists that agent's supported choices.
A native request for manual approval arrives as a question.

In an interactive simulation the bridge can send cancellation requests
from its running ROS node. This avoids starting a command and discovering
the graph while a short move is already in progress. A busy control line,
an older bridge or a real robot uses one ROS client in the sandbox.
A reply tells you the action server answered. Check the action result
to see whether the goal was canceled or had already finished.

An interrupt stops the agent's turn through its own CLI and asks the robot's
motion actions (each arm's trajectory and gripper ports, the planner's move
action) to cancel every goal. Acknowledgment alone cannot confirm physical
motion has stopped. If the robot still moves, use the emergency stop.
After an interrupt the queue continues. After a failure it stays paused
until explicitly resumed. If execution is unknown, inspect the robot and files
before recording a reconciliation note:

```sh
openrua session --name shared resolve_unknown MESSAGE_ID "What was checked and observed"
```

A lost native process is not automatically restarted. If the session service is
still running, select that conversation in `/resume` or run
`openrua --resume SESSION_ID`. This reconnects the same native conversation in
its existing sandbox and leaves the robot resources running. Repeated selection
does not start another native process. A connection operation already in progress
must finish before a disconnected agent can reconnect.

Unconfirmed work remains unknown, and the queue remains paused. Inspect the
robot and retained files, record a reconciliation note with `resolve_unknown`,
then use `/continue` to release the queue. Reconnection does not replay an
action or restore a past physical scene. Pending questions from the old native
connection are removed; any new question must come from the reconnected agent.
If reconnection fails, the history, project and robot resources remain available
for inspection and another attempt. Recovery of a crashed execution host is not
implemented.

To end the session and retain its workspace, native profile and event journal:

```sh
openrua session --name shared end
# Equivalent for a managed session:
openrua down --name shared
# Read retained records even after the service exits:
openrua session --name shared status
openrua session --name shared events
# Explicit deletion, after ending:
openrua clean --name shared
```

Ctrl-C in **serve** also requests resource shutdown. A shutdown failure leaves
the service available for inspection and retry. `clean` refuses a directory
with a service endpoint, including an endpoint left by a crashed host. Inspect
remaining resources before removing such a stale endpoint manually.
If the service exits while resource shutdown fails, it also retains that endpoint
and the session files. An unreachable service does not confirm that its resources
stopped, and `clean --all` does not override this guard.

To recreate a confirmed ended project's resources while retaining its conversation,
run `openrua --resume SESSION_ID` from the original project. Reconnecting a client
to a session that is still open keeps its existing resources and reconnects its
native agent if needed. Use `/robot` within the current terminal to inspect or maintain its connection.
Ending and resuming is not required for ordinary driver updates.

Ending stops the agent and the resources owned by OpenRUA. For a real robot,
motor enable state and physical power depend on its driver and shutdown command.
The interface cannot infer these states from a closed session. Likewise, software
stop latches and controller activation need verification after restarting a driver.

`up` and `agent` retain their original native-terminal mode. Opening a
second raw agent inside a managed session is refused because it would bypass
the shared queue. A native terminal attached to the *same managed conversation*
is not yet supported; the structured chat is the shared-input path today.

## Local API and access

The service binds only to `127.0.0.1`, on a chosen free port by default. Its
address and random bearer token are stored in the session's `endpoint.json`
with mode `0600`. The complete file becomes visible atomically and cannot
overwrite another session owner. The client reads that file; tokens are not placed in URLs or
printed in startup messages. Native records and the SQLite journal are private
session data. Do not publish them as application assets.

All API requests require `Authorization: Bearer TOKEN`. The bundled
browser assets (`/`, `/app.js`, `/session.mjs`, `/workspace.js`, `/cameras.js`,
`/style.css`) are public on the
local origin. Workspace reads require the same token as other API requests;
journal and profile files are not exposed through the file reader. The server checks the Host
and browser Origin, sends no CORS allowance, and rejects oversized bodies.
There is no remote/public hosting option or built-in TLS in this initial local
transport. The API is independent of agent vendors:

| Request | Result |
|---|---|
| `GET /api/session` | State snapshot and matching event cursor |
| `GET /api/events?after=N&limit=1000` | Ordered retained events after N |
| `GET /api/workspace/list?path=snaps` | Bounded directory entries with kind, size and modification time |
| `GET /api/workspace/read?path=snaps/image.png` | File metadata, preview kind, MIME type and base64 bytes; UTF-8 text when available |
| `GET /api/cameras` | The robot's camera names |
| `GET /api/cameras/frame?name=wrist` | That camera's latest frame (base64, with its age); the session reads a camera only while someone asks |
| `POST /api/commands` | `{ "operation": "enqueue", "params": { ... } }` and other session operations |
| `POST /api/end` with `{}` | Stop owned resources and return the final state snapshot in `result` |
| `POST /api/actions/<name>` | An operation the session's owner adds, its body passed as is (`openrua connect` adds `check`) |

A response timeout does not cancel an accepted command. Clients inspect the
journal or use the original request identity to resolve uncertain acceptance.
Browser assets are passed explicitly to the HTTP adapter by the CLI. The browser
consumes the same API as other clients and contains no vendor protocol or robot
control implementation. Storage, native transport and the HTTP front end each consume narrow contracts;
none adds a task-specific robot action API.

## Boundaries

- `Session` defines accepted messages, dispatch intent, interruption, input
  requests, pause/resume and retained outcomes. It depends on a storage
  contract and normalized agent events.
- `Store` provides atomic state/event updates, snapshots and cursor-based
  event reads. `SQLiteStore` is the local implementation. A store is passed
  to the session explicitly; clients never need to know its SQL.
- `Execution` owns one native connection, serializes protocol calls and
  consumes the existing agent plugin's optional `Conversation` capability.
  Its transport is supplied through a factory. `StdioTransport` starts the
  plugin's command using pipes and saves native stderr to the specified file.
- `ArtifactReader` exposes only relative directory listing and file reading.
  The local `WorkspaceFiles` implementation receives an explicit root and limits;
  the resource owner supplies it to the HTTP adapter. Readers have no session,
  agent, robot or browser dependencies.
- Robot creation and shutdown remain outside this package. A resource owner
  reuses OpenRUA's existing bring-up path, supplies the conversation, and stops
  its resources before recording session closure. Closing a native connection
  is not proof that a robot stopped moving.

Import contracts enforce that coordination does not import vendor plugins,
robot backends, CLI code or benchmark execution. Agent plugins cannot import
session coordination. Storage and transport implementations can be replaced
through the supplied contracts without adding a second agent registry.

## User-visible semantics

Every submitted message has a client ID and request ID. Retrying the same
request returns the same accepted message; changing its content under the same
ID is rejected. Different clients share acceptance order. Editing a queued
message requires its current revision, and an old send retry cannot overwrite
that edit. A message already dispatched cannot be edited or withdrawn.

The owner records `dispatch_started` before writing to the native process.
One turn is outstanding at a time. Normal completion releases the next message.
While a turn runs, a queued message joins it when the agent can take one
(`steer_started`, then `steer_delivered`; a refused steer returns it to the
queue). An interrupt stops the turn and the queue goes on. Agent failure,
uncertain delivery or an unanswerable request pauses the queue, with the reason
in `pause_reason`. A stopped robot instead holds instructions already queued
and interrupts the active turn; newly submitted repair dialogue remains usable. Cancellation waits for the native
turn identity, and its acknowledgement alone does not complete a turn. A turn
the agent starts by itself is recorded as a message with `origin: agent`.

Resuming requires the current `pause_id`, so a delayed resume request cannot
release a newer pause. Unknown execution must first be reconciled with an
explicit note. Reconciliation retains the uncertainty and the note; it does
not silently turn the old operation into a success or replay it.

Tool questions and approval replies are associated with a pending request.
Blocking requests receive the agent's native reply. For asynchronous questions,
the agent plugin formats a user message; accepting that message into the queue
and dismissing its question happen in one transaction. Delivery follows the same
steering, queueing and uncertainty rules as other messages, without pausing the
agent. Clients show readable questions and answers instead of protocol markup.
No automatic permission response is invented. Unsupported native requests remain
visible for diagnosis and pause scheduling.

## Persistence and reconnecting

A snapshot contains state and a matching event cursor. Clients reconnect by
reading events after that cursor. This automatic event reconnection does not
submit a message or restart the agent. Explicitly reopening a conversation
through `/resume` can also reconnect a lost native process, as described above.

A new execution owner takes an exclusive local lock and calls `recover`.
Any old dispatch without a terminal record becomes `unknown`; it stays paused
until checked. The lock prevents a second owner from starting another native
process for the same session. This is local process coordination, not a promise
of distributed failover or recovery of an already-running robot program.

State and events commit in one SQLite transaction. Native frames and normalized
events are retained for diagnosis; treat the journal and native logs as private
session data. Closing a session retains its messages, pending queue and unknown
outcomes. Explicit deletion remains separate from stopping resources.

Native JSON messages can exceed the pipe buffer size. Incomplete large frames
spill to a temporary file, then decode as a complete object and enter the
journal without truncation. The complete decoded frame still occupies memory;
terminal previews are a separate presentation choice. Malformed output is
retained in a private diagnostic log and disconnects the native process.

## Validation scope

Tests exercise the real SQLite implementation, concurrent client acceptance,
separate store connections, retries after edits, cancellation ordering, crash
recovery after dispatch intent, cursor replay, stale events and exclusive
ownership. Execution tests use a fake native transport to inject failures, and
real fixture subprocesses exercise fragmented frames larger than 4 MiB, EOF,
cancelled reads, concurrent stderr output and shutdown. A live service test
reconnects a failed native process in the same sandbox with the same native
identity, retains the full output, and checks that uncertain actions are not
replayed and robot resources stay owned.
Local HTTP tests cover concurrent clients, a connection dropped before its
response, request timeouts, cursor replay, request validation and explicit end.
A CLI integration test exercises serve/chat/down through actual local HTTP with
a controlled native transport. Separate live Codex checks verified consecutive
turns, a file task, native-thread resume and active interruption followed by
explicit queue resume.

A Docker integration check used the existing RoboCasa365 NavigateKitchen scene,
Codex CLI 0.153.4 and `gpt-5.6-sol` at medium reasoning effort. A CLI instruction
read ROS topics and saved a camera image; a browser instruction opened the
simulated gripper and read joint-state feedback; a second CLI instruction waited
in the same queue and completed while the browser was disconnected. Reconnection
showed all three turns with the same native thread identity. Browser-initiated
end stopped the service and removed both session containers while retaining the
workspace and journal. The observation turn also reported a missing `file`
utility during an extra artifact check; the saved image and text record were
independently verified. This was a bounded integration check, not a benchmark
score, physical-robot test or guarantee for other image/agent versions.

The file browser was also checked against the retained camera image (640 × 480)
and gripper record from that run. This read-only replay used no new model call
or robot process; it verifies artifact display, not live camera streaming.

A subsequent CaP-Bench Lift check completed three consecutive turns with each
of Claude Code (`claude-opus-5`) and Codex (`gpt-5.6-sol`): inspect and save a
camera image, open the gripper and save joint feedback, then close it and save
new feedback and an image. The final instruction queued behind the preceding
turn; fresh HTTP clients observed the same native conversation throughout.
Recorded finger positions independently confirmed the open/close change.
Both checks stopped their resources and retained readable workspace files.
Separate Claude cube-grasp checks reached their five- and ten-minute limits
before completing the task; their queued follow-up instructions stayed paused.

With the 0.10.3 workspace, Codex (`gpt-5.6-sol`) completed an additional
three-turn task: observe the scene, grasp and lift the cube, then place and
release it on the table. The placement instruction queued behind the lift in
the same native conversation. Saved before/lifted/placed images were inspected,
and native depth-based measurements showed a rise of about 5 cm. Shutdown
removed the session containers and retained the workspace. Each turn had a
15-minute validation limit; no control program or grasp strategy was supplied
with the natural-language requests. This single task is not a reliability
estimate, a matched model comparison, or a benchmark score. See
[agents.md](agents.md#structured-conversations) for protocol checks.

With the 0.10.11 workspace, Claude Code (`claude-opus-5`, native login)
also completed observation, cube lift, and placement in one native session.
The three turns took about 252, 225, and 87 seconds, each within the same
15-minute limit. Inspected images, finger feedback, and recorded depth-based
measurements supported an approximately 8 cm lift followed by release on the
table. The placement message queued during the lift; shutdown removed the
containers and retained the workspace and conversation. The requests and
workspace guidance were unchanged from the preceding 0.10.10 check, which
had reached the lift time limit. Earlier failed checks remain part of the
validation record. This single post-fix success does not establish a success
rate or isolate the effect of the IK fix from variation in agent behavior.

From 0.10.12, new Claude Code conversations expose native tool results as
completed or failed items with expandable text output in the TUI and browser.
A tool result is not a robot-task success judgment; the agent turn may still
be running. Image payloads remain in native records, and saved workspace
images can be opened through `/files`. Existing recorded events are not
rewritten, so older transcripts may retain their original tool labels.

From 0.10.14, expanded tool calls in both clients retain their invocation
details alongside output as results arrive. Empty output does not erase the
call details, and replaying stored events restores both sections.

### Browser regression checks

```sh
pip install -e '.[browser-test]'
python -m playwright install chromium
pytest -q tests/web
```

These optional tests use Chromium, the actual local HTTP server and SQLite,
with a controlled native transport. They exercise shared CLI/browser messages,
streamed output, edits, withdrawals, interrupted turns, explicit resumption,
questions, lost acknowledgements, page reloads, disconnection, uncertain
execution and failed shutdown. Workspace checks exercise image decoding,
text escaping, byte-exact downloads, refresh and reconnection without submitting
agent tasks, including a narrow viewport. File-reader tests cover traversal,
symlink replacement, special files, read limits and files changing during reads. They do not run models or robots and do not replace the native and
robot integration checks described above.

## Native terminal resource owners

`up` publishes a separate, authenticated resource-control endpoint so
`down` can reach the process holding the robot handle, including a host-side
driver process. This endpoint supports status and end only. It does not create a
managed agent conversation or change native terminal input. `agent` remains
available for these sessions; the shared conversation queue still requires
`serve` and its supported clients.

`clean` preserves sessions with an owner endpoint until they are ended. A real
session without a confirmed shutdown is also retained even if no container is
running, because its driver may be a host process. Inspect a crashed owner's
resources before removing stale records. See [your-own-robot.md](your-own-robot.md).

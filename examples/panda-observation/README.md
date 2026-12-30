# Give the next agent a camera check it can run

Start with a simulated Panda. Save a color image and measure depth near
the middle of the table view. Then open the same folder in a new session
and use the program again for the wrist camera. The camera checks and
depth measurements need no agent login.

## Add a depth measurement to your project

**Already tried [both cameras](../first-view.md)?** Open your
`panda/` folder. Save [observe_table.py](observe_table.py) as
`scripts/observe_table.py`, creating `scripts/` if needed. Leave any existing
programs in place. From `panda/`, run the two commands below, then
[check the measurement](#check-the-measurement).

```sh
python3 sim.py up
python3 sim.py run python3 scripts/observe_table.py --camera agentview
```

**Starting from a checkout?** Open `examples/panda-observation/` in a
copy of the [OpenRUA repository](../../README.md). These commands create
a new `panda/` directory.

On Linux with Python 3, Docker Compose v2 and OpenRUA 0.36.0 or later,
run these commands from this example directory. The first build downloads
ROS 2 and the simulator. Allow at least 15 GB for the images.

```sh
openrua init panda --robot panda --sim robosuite --include-simulator
mkdir panda/scripts
cp observe_table.py panda/scripts/
cd panda
python3 sim.py build
python3 sim.py up
python3 sim.py run python3 scripts/observe_table.py --camera agentview
```

## Check the measurement

Open the new timestamped directory in `observations/`. Compare `color.png` and
`depth.png`. The program records the pixel and its depth in metres in
`measurement.txt`. It reads the original floating point values from
`depth.npy`, using the closest valid pixel within five pixels of the
image center. The color and depth frames are captured separately.
The depth describes the visible surface at that pixel. If the cube is off
center, the pixel may fall on the table. Check the coordinates before
calling the value the depth of the cube.

## Hand over the folder

Leave the simulation running. Open the generated `panda/` folder in a
fresh terminal or with your coding agent. Try this request.

> Use scripts/observe_table.py to check both cameras and capture a fresh
> wrist view. Show me the image, the depth near its center and where you
> saved the result.

You can also run the check yourself.

```sh
python3 sim.py status
python3 sim.py run python3 scripts/observe_table.py --camera robot0_eye_in_hand
python3 sim.py down
```

Each run checks both cameras and writes a separate observation. The two
cameras see different surfaces. Compare each measurement with its own
view. Run `python3 sim.py down` even if a check failed. Your program and
observations remain in the folder. Starting the simulator again creates
a fresh scene.

## Run the same program through OpenRUA

With OpenRUA 0.37.0 or later, you can also keep a small agent plugin in
the project and run the check with `openrua exec`. The [example plugin](plugin/adapter.py)
runs a fixed program without a model or login. The words `wrist view`
select the wrist camera. Every other prompt selects the table camera.

Start in `examples/panda-observation/` in a repository checkout and use
a fresh project. Read the plugin
before trusting it. OpenRUA loads the adapter on the host and runs the
camera program in the sandbox.

```sh
openrua init managed --trust-workspace --robot panda --sim robosuite
mkdir -p managed/scripts
cp observe_table.py managed/scripts/
cp -R plugin managed/
cd managed
openrua config set --trust-workspace --agent ./plugin/observe.yaml
openrua config check --trust-workspace
```

Build the simulator from the project's configuration. On a new installation
you also need the Humble sandbox and proxy. The plugin uses Python already
in the sandbox, so you can keep an existing Humble image.

```sh
openrua build --sim ./.openrua/configs/simulators/robosuite.yaml
docker image inspect openrua-sandbox-humble >/dev/null 2>&1 || openrua build sandbox --distro humble
docker image inspect openrua-proxy >/dev/null 2>&1 || openrua build proxy
```

```sh
openrua exec --trust-workspace "Capture the table view." --no-record
openrua exec --trust-workspace "Capture the wrist view." --no-record
```

Each command starts a fresh scene and releases it when the program ends.
Look for two new folders under `observations/`. Each should hold a color
image, a depth preview, the raw array and a measurement. The scene reports
`success=False` because its goal is to lift the cube. This example only
takes pictures. If the program fails, `exec` returns a nonzero exit status
and tells you where to find the logs.

## Continue with a chat agent

In `managed`, run `openrua --setup` and choose a chat agent. Review your
selection before saving. You can ask it to compare the two images and
explain why the depth changed. To keep the camera plugin for future
`exec` runs, press Esc before saving and use `openrua --agent codex` for a
single conversation. Chat requires an account or an API key.

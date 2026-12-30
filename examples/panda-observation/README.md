# Give the next agent a camera check it can run

Start with a simulated Panda. Save a color image and measure depth near
the middle of the table view. Then open the same folder in a new session
and use the program again for the wrist camera. You can follow the whole
example without an agent login.

## Make the first observation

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

Open the new directory in `observations/`. Compare `color.png` and
`depth.png`. The program records the pixel and its depth in metres in
`measurement.txt`. It reads the original floating point values from
`depth.npy`, using the closest valid pixel within five pixels of the
image center. The color and depth frames are captured separately.
The depth describes the visible surface at that pixel.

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

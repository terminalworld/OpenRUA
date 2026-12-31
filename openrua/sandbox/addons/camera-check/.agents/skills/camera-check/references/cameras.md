# Camera checks in a connected ROS 2 shell

## A camera is missing

The check waits for one message per configured topic. All streams share
one timeout. A result of `received in 0.42s` is the time until a message
arrived. It tells you neither the frame rate nor the age of that image.

* **All streams timed out.** Run `ros2 topic list --no-daemon` in this
  shell. Check the ROS domain and discovery settings against the project
  notes before investigating individual devices.
* **One topic timed out.** Check the exact name and its publishers with
  `ros2 topic info -v /camera/color/image_raw`, substituting the missing
  topic. Compare the type and QoS with the subscriber in the local script.
* **Only a camera name pattern is available.** Find the actual image topic
  on the live graph. For a requested picture, pass its absolute topic
  in place of a camera name.

## Save one requested view

For the Panda table camera in a managed session, use a new output folder
so earlier observations stay intact.

```sh
mkdir -p observations &&
out=$(mktemp -d observations/view.XXXXXXXX) &&
python3 tools/perception/cam_snap.py agentview "$out/color.png" --machine .openrua/runtime/machine.yaml
```

Substitute the camera and manifest for this project. Inspect the saved
image and report its path. For depth, use a separate filename and add
`--depth`. The PNG visualizes contrast. Use the raw `.npy` array and the
camera's depth encoding and units for measurements.

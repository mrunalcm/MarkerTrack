# MarkerTrack

An iPhone app that tracks coloured balls on a robot in real time, in the style of OptiTrack. It gives every ball an ID,
follows the robot's centroid as a rigid body through occlusion, shows distance against time, and records CSV and video.
It can also stream everything live to a ROS 2 node on your PC.
It needs a LiDAR iPhone (such as the 16 Pro) and no paid software.

**Status:** the tracking code is tested on simulated camera frames, and the ROS 2 node in ROS 2 Jazzy with simulated phone data. The app layer has not yet been compiled in Xcode or run
on a phone, so expect to fix a small thing or two on the first build.

## How it measures distance

| Source | Used for | Limit |
|---|---|---|
| Position of each ball in the picture | Direction | Very precise |
| Apparent size of each ball (known diameter) | Distance of a single ball | Error grows quickly beyond 1.5 m |
| LiDAR | Distance of near or large balls only | 576 dots, about 2.5° apart. Published tests found it misses objects under about 5 cm |
| Known spacing of 4–6 balls on the robot | Distance and orientation of the robot | Best source. Needs one ruler measurement |

So the rigid body matters more than the depth camera.

### Simulated accuracy

Rendered 1920×1440 frames with noise, blur, coloured clutter, an obstacle in front, a 0.2 % lens error, balls 0.5 % off size and a
1 mm ruler error. A real room will be worse; check yours against a tape measure.

| What | Error |
|---|---|
| Single 40 mm ball at 1.0 / 1.5 / 2.0 / 3.0 m | 2 / 5 / 12 / 53 mm (rms, distance) |
| Robot centroid, 5 balls, 1.4–2.0 m | 10 mm rms, nearly all of it a constant 0.6 % scale error |
| Robot centroid, 5 balls, 1.9–2.6 m | 14 mm rms |
| Position of balls hidden behind something, 1.4–2.0 m | 10 mm rms |
| Wrong IDs | Under 1 % of readings, all while the robot itself was reported lost, and all flagged with `?` |

OptiTrack is typically well under 1 mm. This is not a replacement where you need that.

## Markers

- **Balls:** 40 mm table-tennis balls, painted **matte**. Balls look round from every side; flat stickers do not.
- **Number:** 4 to 6 on the robot, on short sticks, 15 cm or more apart, and **not all in one plane**.
- **Colours:** all different if you can: red, yellow, green, blue, magenta. Avoid orange; it sits between red and yellow.
  With only red, yellow and green you must repeat colours. That works, but place the balls asymmetrically. The app warns you if the layout is ambiguous.
- **Surroundings:** remove objects of the same colours from view, and use bright, even light.

## Install

You need a free Apple ID. Apps signed with one stop opening after 7 days; install again to renew. Your recordings stay on the phone.

**With a Mac**
1. Install Xcode (free, App Store) and open `MarkerTrack.xcodeproj`.
2. Select the MarkerTrack target › Signing & Capabilities. Choose your Personal Team and change the bundle identifier to something unique.
3. Connect the iPhone, turn on Settings › Privacy & Security › Developer Mode, and press Run.

**Without a Mac**
1. Put this folder in a GitHub repository. The included workflow builds the app on GitHub's own Macs.
2. Open the finished run under Actions and download `MarkerTrack-unsigned`. Unzip it to get `MarkerTrack.ipa`.
3. Install the `.ipa` with Sideloadly (Windows) or [Sideloader](https://github.com/Dadoum/Sideloader) (Linux). These are third-party tools that ask for your
   Apple ID, so a spare Apple ID is wise.

## Use

1. Put the phone on a tripod in landscape, 1–2 m from the robot. Start the app and hold still for a moment.
2. **Lock cam** freezes white balance, focus and exposure, and shortens the exposure to 1/240 s so moving balls stay round.
3. **Setup:** list your balls with colour and diameter. Then use *Learn … from a ball* and tap each colour once.
4. **Learn rigid body:** at about 0.8 m, turn the robot slowly with all balls in view until 60 views are collected.
5. Measure the two balls that are furthest apart, centre to centre, and enter it in Setup. This sets the scale: 1 % wrong here is 1 % wrong in distance.
6. **Set zero** makes the robot's current position the origin. The red button records.

A solid ring is a ball the camera sees, a dashed ring is a calculated position, and `?` means same-colour IDs may have swapped.

## ROS 2

The phone does the tracking; a small node on your PC receives the results over Wi-Fi and publishes them. Tested on Jazzy; written to work on Humble too.

```bash
cp -r ros2/markertrack_ros ~/ros2_ws/src/
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select markertrack_ros
source install/setup.bash
ros2 run markertrack_ros bridge
```

The node prints the address to enter in the app under Setup › ROS 2. Phone and PC must be on the same network; the phone's own hotspot also works.
Allow local network access when iOS asks, and open UDP port 5005 if the PC has a firewall (`sudo ufw allow 5005/udp`).

**No phone yet?** Run `ros2 run markertrack_ros replay` in a second terminal. It sends a simulated recording in a loop.

| Topic | Type | Content |
|---|---|---|
| `/markertrack/pose` | `geometry_msgs/PoseStamped` | Robot centroid and orientation in `world` |
| `/markertrack/odom` | `nav_msgs/Odometry` | The same with velocity and covariance, for example for `robot_localization` |
| `/markertrack/distance` | `std_msgs/Float64` | Camera to robot centroid, metres |
| `/markertrack/marker_<id>/point` | `geometry_msgs/PointStamped` | One topic per ball |
| `/markertrack/markers` | `visualization_msgs/MarkerArray` | Balls for RViz (set Fixed Frame to `world`) |
| `/tf` | | `world` → `iphone_camera` and `world` → `markertrack_robot` |

- **Axes:** `world` is x forward (the way the phone pointed when the app started), y left, z up. Its origin is the **Set zero** point.
- **Robot heading:** the learned body has arbitrary axes. Point the robot along world x, standing level, and run
  `ros2 service call /markertrack/align std_srvs/srv/Trigger`. The reply shows the parameter that keeps this for next time.
- **Only measurements are published.** When the robot is lost, or a ball's ID is uncertain, the topic goes quiet. Your controller should stop if poses stop.
  `-p publish_predicted:=true` also publishes short extrapolations.
- **Time:** stamps are the capture time on your PC's clock, late by the shortest network delay, usually a few milliseconds.
- **Other parameters:** `port`, `world_frame`, `camera_frame`, `robot_frame`, `publish_tf`, `min_position_sigma`, `min_angle_sigma`.

## Recordings

Files app › On My iPhone › MarkerTrack › Recordings, or the Files button in the app. Units are metres and seconds.

- `body.csv`: robot centroid (distance, camera and world position), orientation quaternion, velocity, and number of balls seen, for every frame
- `markers.csv`: the same per ball, with `status`: `visible`, `fromBody` (hidden, calculated from the other balls), `predicted` (extrapolated, use with care), `lost`
- `video.mov`: time zero is the first CSV row

Camera axes: x right, y down, z forward. World axes: y up, from gravity.

## Limits

- With 3 or more balls visible the robot can be tracked indefinitely. At the Normal speed setting, 2 balls carry it for about 0.8 s and none for 0.5 s. Then it is reported as lost until 3 are visible again.
- Same-colour balls that are not part of a rigid body can swap IDs when they cross. They are then marked `?`.

## Do you need more cameras?

Start with the iPhone alone. Add a second view only if the robot itself keeps hiding the balls so that fewer than 3 stay visible.

An Arduino cannot run a camera for this: an Uno has 2 KB of memory and one VGA picture needs 300 KB or more. An ESP32-CAM can stream video, but at low quality and with
no common clock. A USB webcam on a laptop or an old phone at about 90° to the iPhone is the better second camera. An Arduino is useful for one job: flashing an LED that both
cameras see, to line up their clocks. This version does not combine cameras.

## Code

- `MarkerCore/`: all tracking, plain Swift, runs on Linux and Mac. `swift test` runs the tests.
  `swift run -c release SimBench body` repeats the simulation (also `distance`, `body2m`, `bodyfast`, `free`, `swap`, `stream`).
- `ros2/markertrack_ros/`: the ROS 2 package.
- `App/`: camera, screens, recording and streaming. `project.yml` regenerates the Xcode project with XcodeGen.

# Open issues — where things stand (newest first; last updated 2027-01-01)

## 2027-01-01 — KINO knows the family; waste cut with the same quality (branch `kino_0.11.0`)

- **Faces** (`./rover face`, `perception/nodes/face_id_node.py` + `face_gallery.py`): OpenCV YuNet + SFace on the
  colour stream, CPU, 2 threads. Family by name, else "guest"; the Pi brain asks it by voice (Pi docs/FACES.md).
  Watches once a second (`FACE_WATCH_HZ`) and sends `/vision/face_event` "arrived" -> the Pi says hi by nickname.
  7.5 % of a core watching. Owner enrolled (Rakesh); named to ~1-1.3 m (fx 225 at 448x252: keep that profile).
- **Less waste, nothing lost** (each checked identical): depth_gate lookup-table disparity + raw gyro read
  (35.7 -> 29.4 %, 60/60 frames and 2000/2000 gyro readings bit-identical); blocker/wall views and follow idle
  without a listener; sonar bridge only with `SONAR_USE=on`; LangGraph Studio only on demand (`./rover studio`,
  `STUDIO=1 ./rover up`); host boots to multi-user (no desktop; undo `sudo systemctl set-default graphical.target`).
  Jetson 63 -> ~57 % busy, 5075 -> ~4590 MB. Checked and left: nvblox mesh rate (no cost), cuVSLAM viz (fusion uses it).
- **Boot:** ESP32 unseen by the Jetson after a cold start once -> restart the Pi micro-ROS agent.
- **Camera:** the D555 USB stalled once after a nav2 restart (CLEAR_HALT); a replug + restart in order fixed it.
- Open: real walk-up greeting test; 25 W mode and zero-copy camera are owner decisions.

## 2026-12-27 — LiDAR moved for the phone face; camera USB stalled again

The owner put the C1 5 cm further back and on a 5.5 cm acrylic riser, to fit a phone (KINO's face) in front of it.
- **Done:** `description/params.yaml` (`lidar.front_gap` 0.07, `lidar.riser` 0.055): laser at x 0.084, z 0.305, rover
  top 0.316. Yaw re-measured by driving, `./rover lidar --calibrate`: **87.94 deg** (was 88.60), 6 legs, spread 1.2.
  nav2's scan limits 0.30 -> 0.40 (at 0.30 the raised scan would have been DROPPED, silently); overhang limits
  0.31 -> 0.36 (nvblox slice, `depth_obstacles.py`, `camera_low`); `cam_lidar_calib.py` band 25.5-35.5 cm.
  `description/build` now checks these limits. Checked standing: every layer passes, the costmap's lidar cells match
  `/scan` within ~2 cm front / left / back, nothing of the robot or the phone in the scan (nearest 44 cm).
- **OPEN: owner to tape-measure** floor -> LiDAR top (expect 31.6 cm) and nose -> LiDAR front (expect 7.0 cm); both
  are `described`. The phone and its holder must stay below the laser plane: under ~8 cm above the frame top.
- **OPEN: camera vs LiDAR yaw.** `./rover camera --lidar` at one spot: -1.7 to -3.6 deg (before the move about +-1).
  One spot spread 2 deg, so nothing was changed. Capture 4-6 hand-placed poses, then `--solve`. Those 5 one-spot readings (3 at the old
  yaw) are set aside in `logs/calib/cam_lidar_20261227_one_spot.jsonl`, out of `--solve`'s way.
- **OPEN: the twin** (`kino_sim/description/rover`) still has the old LiDAR position, and `rl2/world.py` trains with
  `LIDAR_Z` 0.25.
- **Camera USB stalled again** at 09:13 (`control_transfer` / `USBDEVFS_CLEAR_HALT`, IR 0.4 Hz): unplugging and
  replugging the USB fixed it, as on 2026-12-22. After `./rover camera` the LiDAR driver is down too: restart in
  order camera -> `SLAM=false ./rover pose` -> lidar -> fused -> slam -> map -> nav -> vlm -> detect.
- **slam said "ambiguous" (0.83 vs 0.76) and started an empty room** although the best fit was 2.6 cm from the
  saved pose. Recovered: the room from `maps/archive/home_20261227-1000/` copied back to `maps/last.*`, then
  `SLAM_START_POSE=0.656,0.454,3.115 ./rover slam` (locked at 0.654, 0.427, 177.7 deg; room id kept, the brain
  serves 3 saved places). Before the move: `~/rover_backups/maps_20261227_before_lidar_move`.


## 2026-12-22 — camera depth dies on USB; sonars ignored; addresses moved

- **OPEN: D555 depth stops while the infrared and colour streams go on.** Twice in one evening: 21:25:40 (likely set off
  by `./rover camera --floor` on the running stack) and 22:14:43 (cause unknown; ~1 frame/s before that).
  Signs: `./rover health` says camera + map down, camera.log fills with `control_transfer returned error`, the kernel
  logs `USBDEVFS_CLEAR_HALT` every second. The first time, `./rover up` twice and a USB de/re-authorize did not help;
  unplugging the camera's USB cable and plugging it in did. Suspects: cable or port.
  **Until depth is back do not drive:** nav still accepts goals on the LiDAR alone and cannot see low things.
- **OPEN: nav takes goals with no camera depth.** Decide: refuse, or warn (brain and teleop page).
- **OPEN: a goal at 22:27 failed after 3 tries** ("no 10 cm nearer in 30 s"), and one at 22:36 needed 5 tries and
  150 s. Both without depth; cause not found.
- **OPEN: `/health` said `moving: true` for a parked rover** (22:39; odometry still for 6 s).
- **Sonars ignored** (b2906e5, branch `kino_0.6.0_agents`): the right one reads ~0.17 m everywhere. Off in
  `nav/nodes/sonar_feed.py` (`SONAR_USE`, default off) and `nav/config/nav2.yaml` (sonar_left / sonar_right
  `enabled: false`): change BOTH to bring them back. Owner: check the right sonar's plug and wiring.
- **Addresses moved** (DHCP): Jetson 192.168.1.2, Pi 5 192.168.1.5. The scripts now reach the Pi 5 on the cable,
  10.0.0.2 (9e3bd60), which does not move.
- **Doors:** 41-50 cm gaps are at the limit: the rover needs 42 cm, nav2 alone about 51-56 cm.

## 2026-11-21 — frame memory live; left-back motor fault; what the parked tests showed

- **Left-back motor** (owner): `./rover wheels --nudge` gave L 1.3 / R 2.6 cm/s for 5.0 commanded; drives
  stalled ("turn stuck", "wheels not turning ... encoders read 0"). On open floor -> hardware. No driving
  tests until fixed. After the Jetson restart `./rover up` reported "wheels silent" (board off for repair).
- **Frame memory** (Pi `docs/plans/FRAME_MEMORY.md`): every keyframe kept with depth + pose; "where is X"
  checked against the LiDAR: orange bottle 0-1 cm, blue bottle 2-3 cm, dustbin ~10 cm; moves followed
  within seconds; a removed thing -> "last seen".
- **pixel_to_goal takes the nearest solid slab in a box**: a chair with a bottle in front of it got the
  bottle's distance. Big furniture needs the main body (or the LiDAR).
- **Flat things on the floor** (a keyboard ~1.5 m away) are seen edge-on from the 17.5 cm camera: not found.
- **Retention**: the Jetson prunes frames at 5 GB without telling the Mac's memory -> an old frame can be
  "found but not placed" (remembered_without_depth). Planned: one rule + /forget.
- **Lifted robot**: frames saved while it is off the floor carry wrong poses.


## 2026-11-17 — Jetson <-> Pi 5 on a direct Ethernet cable; D555 on USB checked again

- **D555 on USB 3** (since e6b12a9): enumerates at 5000M (now hub port 2-1.4), `./rover camera`
  picks USB by itself: IR 29.9 Hz, depth 30.1, `/camera/camera0/imu` 201.8, colour 14.9 (its
  profile is 448x252x15). The camera's Ethernet cable is no longer needed.
- **Jetson <-> Pi 5 cable live.** `enP8p1s0` = NM profile `kino-link` (was "Wired connection 1"):
  `10.0.0.1/24` + `192.168.11.70/24` kept for the D555 Ethernet fallback (`CAM_LINK=eth`), MTU
  **1500** (was 9000 for the camera), never-default. Pi 5 `eth0` = `10.0.0.2/24`. Cable 935 Mbit/s
  vs WiFi 135, ping 0.3 ms. MTU 9000 not used: the Pi 5's macb driver refuses an MTU change while
  the port is up (NetworkManager), and the Pi 5 gets results, not raw streams.
- Fast DDS sends to every address the other side announces, so the cable alone did not keep
  traffic off WiFi (Pi 5 -> Jetson test topic: cable + 2x on WiFi). Fixed on the **Pi 5 only**
  (its `scripts/fastdds_cable.xml` via `kino_dds`, plus a "from 10.0.0.2 -> cable only" routing
  rule). Measured with 4 MB/s each way on domain 77: 100 % cable, WiFi ~1 kB/s. On domain 0 this
  container sees all 7 Pi 5 nodes, `/sonar/left` 15.2 Hz. Nothing in this repo changed; the
  Jetson's own `ops/fastdds.xml` keeps all interfaces (the RViz laptop is on WiFi).
  Full write-up: Pi 5 `~/ros2_ws/docs/NETWORKING.md`.
- Still on WiFi: ssh / `PI5_HOST` (192.168.1.16), the RViz laptop, the Mac Mini, internet.
  The RViz laptop no longer sees the Pi 5's own topics (sonar, brain).
- Not tested: WiFi off (owner will say when), full `./rover up` + driving with the cable.

## 2026-11-15 — Jetson + Pi 5 check (code, links, wasted CPU)

Checked with the stack down (the camera cable `enP8p1s0` had no carrier: PoE off): pyflakes 0 warnings,
`./rover test` 31/31 files, Pi 5 tests 895 passed; from this Jetson every Pi 5 node is seen,
`/wheel_state` 20.0 Hz, `/sonar/*` 15.3 Hz, clocks 8-10 ms apart.

**Fixed**

| what | before | now |
|---|---|---|
| Watchdog probe (9bfe357) | a new process + DDS participant every 30 s, 6 s of two raw camera streams each: 30-40 % of a core | one long-lived `health_probe.py --watch`, camera counted by `camera_info` |
| Clock agreement (5f2e8b2) | never checked; nav2 drops the Pi 5's sonar stamps if the clocks are > 0.2 s apart (this Jetson boots in 1970) | `./rover clock`, and a gate in `./rover up` |
| Pi 5 `sonar_node` (Pi 307bd53) | 100 Hz serial poll, 7.6 % of a core | reader thread, 1.5 % |
| Pi 5 DDS setup (Pi df254f4) | copied into nine scripts, not all alike | `kino_dds` in `scripts/ros_env.sh` |

**Full stack up, 16:45-17:20 (after the owner's power cycle of the Pi 5 and the D555)**

`./rover up`: every gate OK (IR 30, depth 30.8, scan 10, VO 30, gyro 200, /odom 20, /map 0.5, grid 4.8,
costmaps 0.8 / 1.7, JPEG at the Pi 5 4.2, /wheel_state 19.7, clocks +37 ms). **But nav2 never became
active: 10 restarts in 25 min**, and the gates do not show it (they read costmap rates only).
Load 25-40 the whole time. Measured with the capture scripts kept in `tools/net/`:

- **B1 is discovery traffic, not camera data.** To the Pi 5 at good signal: 1,700 small packets/s, 0.3 MB/s,
  none from the camera process. On the Jetson's loopback: 26,000 packets/s, of which ~20,000 are
  discovery -- TypeLookup HEARTBEAT/ACKNACK 14,200/s (every pair of the 36 participants, 3 a second,
  for ever) and endpoint-discovery HEARTBEAT/ACKNACK 5,600/s. Real data is 3,600 packets/s (84 MB/s:
  the images, over UDP because shared memory is off, see `rover` ENVSET). 14 plain nodes on a test
  domain (77) show NO TypeLookup traffic at rest, so this is not normal Fast DDS behaviour.
- **New nodes do not reliably find running ones.** A fresh node found `/tf`, `/scan`, `/map` in 1 s but
  never the camera's `camera_info` (75 s); a watchdog probe born during a nav2 restart read camera,
  lidar and maps as 0 for minutes; nav2's own `bt_navigator` did not find `compute_path_to_pose` of the
  same launch in 5 s (6 of 7 starts) nor in 60 s (1 of 3); twice a costmap got no `odom` in 60 s.
- **The D555 is a DDS participant on domain 0, the ROS domain** (`~/.realsense-config.json` domain 0).
  On the camera cable every one of the Jetson's participants (72 source ports) runs endpoint discovery
  with the camera: 64 HEARTBEATs/s to it, 8 ACKNACKs/s back -- it never catches up. Only the camera
  driver needs to talk to it.
- No packets are lost in the kernel (UDP RcvbufErrors, softnet drops, reassembly: 0 while measured).

Changed on this evidence: the watchdog probe listens to the fast topics 4 s of every 30 (kept subscribed
it cost 36 % of a core; now 10 %), and a topic that has a publisher but reads 0 gets ONE fresh probe
before it is believed; nav2 `wait_for_service_timeout` 5 s -> 60 s (removes the most frequent start
failure, not the cause).

**Proposed, owner's decision (B7):** give the D555 its own DDS domain (`rs-dds-config` on the camera +
the same number in `~/.realsense-config.json`), so the 36 ROS participants and the camera never meet.
It is a setting stored in the camera and needs a camera restart. Then measure the same three numbers
again (loopback discovery packets/s, fresh-node discovery time, nav2 starts). If TypeLookup traffic
remains: `fastdds.type_propagation` in a Fast DDS profile (documented, values enabled /
minimal_bandwidth / registration_only / disabled), twin first.

**Still open** (not changed: each needs the full stack up, or the owner)

| # | what | next step |
|---|---|---|
| B1 | **Network flood with the full stack** (2026-11-15 afternoon): the `realsense2_camera` process sends ~15,000 small packets/s to ~60 ports on the Pi 5 (4.9 MB/s of WiFi, load 39). Not there with the camera alone; a realdds whitelist did not change it (dc409f7, reverted). | with the stack up, find the topic: an AF_PACKET capture on `wlP1p1s0` (no tcpdump here), group by destination port and RTPS writer id |
| B2 | Disk 96 % full (9 GB free): `logs/bags` 69 GB, `logs/rl_demos` 23 GB. | owner: which to keep (2026-11-14/15 sessions are already on the laptop) |
| B3 | A1-A10 below are unchanged (A1 one `/cmd_vel` path, A2 restart of dead nodes, A7 old `vo_node.py`, A8 the launcher's size). | A7/A8 need a camera-up run to verify; not done blind |
| B4 | Both machines run a full desktop (gdm, gnome-shell ~300 MB each); this Jetson also `iperf3`, `gnome-remote-desktop`, `fwupd`, `ModemManager`, `kerneloops`. | owner's call (system settings). The Pi 5's voice needs its user session: do not drop the desktop there without `loginctl enable-linger` |
| B5 | `~/netwatch/watch.sh` (crontab @reboot) names its log before the clock is set: every file is `19700101-0530xx.log`. | wait for `timedatectl` sync before naming, or stop it if the drop-outs are solved |
| B6 | The branch is ahead of GitHub (last pushed 2026-11-15 morning). | push when the owner says |


## 2026-11-10 — Repo audit and restructure (branch `kino_0.1.0_fable-5.2`, from `kino_0.1.0` @ 0f6fcf1)

**Done** (no behaviour change, only places): folders by function (`pose/ mapping/ nav/ perception/`,
were `phase1-4`; container `/opt/rover/<folder>`), tests in `<folder>/tests/`, hand probes in `tools/`,
documents in `docs/` ([index](README.md)), `./rover test`. Checked: pyflakes 0 warnings on 125 files;
`./rover test` 23/23 files; a real `./rover up` with the motors unpowered: every gate OK (IR 29.9, depth 30.0, scan 10.0, VO 30.0, gyro 200, /odom 20.0, /map 0.5, nvblox grid 4.9, costmaps 0.8 / 1.7, JPEG at the Pi 5 4.2, /wheel_state 19.9 Hz), relocalized in the saved house (fit 0.89), 0 nav2 restarts, no traceback in any of the 24 node logs.
Roll back: `git checkout kino_0.1.0 && nav/plugins/build.sh` is NOT enough -- on the old branch the
plugin lives in `phase3/plugins`: run `phase3/plugins/build.sh` there.

**Found, not yet changed** (each needs a measured change, twin first -- IMPROVEMENT_LOOP):

| # | what was found | why it matters | proposed |
|---|---|---|---|
| A1 | **`/cmd_vel` has many writers and no referee.** nav2's command passes the collision monitor (`cmd_vel_smoothed -> cmd_vel_turn -> turn_shaper -> /cmd_vel`); `goal_exec_node`, `follow_node`, `gap_pass`, `pivot_goto`, the Pi 5's teleop and the brain publish `/cmd_vel` directly, each with its own checks. | two sources at once interleave (already seen: Studio + agent_node; teleop MANUAL streaming zeros); a new driver (RL) must re-implement the stop rules | one `twist_mux` (priorities: teleop > safety stop > exact moves > nav2, each with a timeout) and ONE last gate before the wheels |
| A2 | Only nav2 is restarted when it dies (`nav2_supervise.sh`). Every other node is a `docker exec -d python3 ...`: a crash of `fusion2_node`, `reach_node` or `goal_exec_node` stays down until a person notices; the watchdog only observes unless started with `act`. | a dead `fusion2` = no `/odom`; the robot stops being a robot silently | a small supervisor per layer (restart + count + reason in `./rover status`), or `ros2 launch` with `respawn` |
| A3 | `orin-nav:2.0` has no PyTorch/ultralytics: the `.pt` fallback that `./rover detect` promises cannot run (`test_yolo_backend` now says so and skips). | after a JetPack/TensorRT update the engine will not load and detect has no fallback | make `./rover detect` say it plainly and refuse; rebuild the engine in `./rover up` when the TensorRT tag changed |
| A4 | Disk 85 % full (34 GB free): `logs/bags` 69 GB. | a full disk stops slam autosave and bag recording mid-run | owner: which bags to keep; then a size cap in `./rover record` |
| A5 | `kino_0.1.0` is 67 commits ahead of GitHub `main` and was never pushed; 8 local branches. | the only copy of 3 weeks of work is this Jetson's NVMe | push; delete merged branches (owner decides) |
| A6 | `/etc/systemd/system/langrobo-perception.service` (disabled) points at `~/workspaces/isaac_ros-dev/...`, which no longer exists. | confusing leftover | owner: `sudo rm` it + `systemctl daemon-reload` |
| A7 | `pose/nodes/vo_node.py` (775 lines, the old pyCuVSLAM node) is kept alive by 4 constants `vo_isaac.py` imports and `./rover selftest`. | dead code that reads as live | move the 4 constants + the frame self-test into `vo_isaac.py`, delete the rest |
| A8 | `rover` is one 1,830-line bash file; layer logic, gates and help text in one place. | hard to change one layer safely; no test covers a layer's start | split per layer (`rover.d/<layer>.sh`) behind the same commands |
| A9 | nav2 plans in `odom` (8 m rolling window), not `map`; far goals are handed over by `reach`/`house_route`. | works, but global re-planning across rooms is ours, not nav2's | keep; revisit when the map frame is trusted for a whole house |
| A10 | Jetson runs at 15 W with load 17-30 under the full stack (measured 2026-11-07). | late TF and DDS discovery are behind most real failures | owner's call: MAXN_SUPER with the 19 V supply |

## 2026-11-07 — Voice/navigation audit and current RL state

See [VOICE_NAV_AUDIT_2026-11-07.md](reports/VOICE_NAV_AUDIT_2026-11-07.md): RL R1-R4 are built and enabled, the live recovery is recorded, 24 offline follow tests passed, and the Pi5 integration fixes are tracked. The November 6 RL planning entry below is historical.

How the rover plans and moves, why it is limited, and the fix order F1-F5: [NAV_GUIDE.md](NAV_GUIDE.md) (2026-10-11).

## 2026-11-06 — RL for tight-space driving: PLANNED, waiting on the owner

[RL_PLAN.md](plans/RL_PLAN.md): a learned policy for the hard last metres (doors, 42-60 cm gaps,
corners), trained in Isaac Lab on the laptop with the measured motion model, behind a shield,
imitation from the owner's teleop drives first, retrained nightly from real failures.
**Next:** the owner answers RL_PLAN §14 (Q1-Q6), then R1 (the training env in `~/kino_sim/rl/`)
and, in parallel, R0.5 (record ~1 h of the owner's tight-spot teleop drives).

Seen during today's bring-up (`./rover up --voice`, everything else green):

| what | status |
|---|---|
| Mac mini LLM/VLM: on the network (now **192.168.1.20**) but :8080 closed after power-on — FileVault: nothing starts until someone logs in at the Mac and runs `e12b4` | owner, at the Mac |
| boAt Stone speaker: `br-connection-page-timeout` (off / out of range) | owner |
| `follow` failed its first gate (fused odom read 13 Hz for one sample), passed on retry | watch |
| Studio not started by `up` (no `/tmp/langgraph_dev.log`): `up`'s Pi 5 ssh timed out first; started by hand, OK | watch |
| Jetson load **17 on 6 cores** with the full stack; PyCharm's remote-dev server on the Jetson took 1.7 GB and bursts to 200 % CPU | close it during drive tests |
| laptop `kino` moved **.9 -> .8** (DHCP); `kino.local` resolves; same host key | docs updated |

## 2026-11-01 — RViz laptop: no camera, no global costmap — FIXED (laptop on Lyrical)

**Measured:** RViz subscribed to everything, yet on the laptop the camera JPEG and the global
costmap arrived at 0 Hz while the Pi 5 got them (5.3 / 0.9 Hz). Three causes, in the order found:
1. The laptop was **Jazzy** (Fast DDS 2.14) against the Lyrical robot (3.6): big messages did not
   cross, as on the Pi 5 on 2026-10-25. -> Lyrical installed beside Jazzy
   (`mapping/rviz/setup_lyrical_laptop.sh`, pushed by `./rover view`); `rover_live.sh` picks it.
2. Lyrical had no **compressed-image plugin**, so RViz took `/camera/color/image_raw/compressed`
   for a raw `sensor_msgs/Image` topic and subscribed with the wrong type (Jazzy had the plugin).
   -> `ros-lyrical-compressed-image-transport` (in the script). A wrong-typed subscriber also
   makes `ros2 topic echo` refuse the topic, and `health_probe` could copy the wrong type:
   it now fixes that topic's type (`TYPES`).
3. A stale **Jazzy `ros2` daemon** on the laptop broke every Lyrical CLI call
   (`unknown tag 'rclpy.topic_endpoint_info.TopicEndpointInfo'`) -> killed; Lyrical starts its own.

**Gate:** `./rover view` now waits for one camera frame and one global costmap ON THE LAPTOP
(a subscription count proved nothing), and says when the laptop is not on Lyrical.
**A trap found on the way:** `ros2 topic hz` needs seconds to start here, so on a 5 Hz topic a
10 s window gave false "no data" -- 0/8 fresh readers while a plain subscriber got its first
frame in 0.6 s, every time (7/7). Probe with a subscriber, not `hz`, for slow topics.

| what | status |
|---|---|
| `health_probe.py` segfaults at exit about 1 run in 4 (rclpy shutdown beside its spin thread); its JSON is printed first, so readings are fine | open, pre-existing (original code: 1/4) |

## 2026-11-01 — follow gets out of tight spots (escape moves) — BUILT, floor test pending

**What happened (2026-10-31, Telegram "follow me"):** follow found the owner 1.4 m away, 31 deg left,
and never moved: a wall corner 4 cm off the front-right corner was in the corridor ahead AND inside
the turning circle (`nearest in the corridor at (0.22, -0.14) base_link, from fused map`), so it could
neither drive nor turn to face them. Follow never reversed, so it held there until it gave up.

**Fix:** `nav/nodes/follow.py` ESCAPE. Stuck (something within 12 cm of the outline, and the turn
or the drive it wants is refused) for 1.5 s -> one short move picked by reach's own
`escape_moves.best_move()` (5-10 cm forward, at most 5 cm back, a 10-30 deg turn, or forward then
turn), driven slowly and stopped the moment the gap closes. At most 3 per follow; then the old rules.
Also when FIND has no room to turn. Far obstacles (a box a metre ahead) never trigger it.
`/follow/status` carries `escaping` + `escapes`; the follow log has a line per move.
Offline: `python3 nav/tests/test_follow.py` 24/24 (the floor case is `test_escape_wall_corner`).

| what | status |
|---|---|
| Floor test: park it against a wall corner, "follow me" from beside it, owner watching | **next** |
| The 1.5 s / 12 cm / 3-move numbers are first guesses | tune from the follow log after the floor test |
| reach_node has its own copy of the pivot-file loader (`escape_moves.load_pivots` is the shared one) | tidy when reach is next touched |

## 2026-10-25 — the brain was blind: camera frames stopped reaching the Pi 5 — FIXED (Pi 5 on Lyrical)

**Cause and fix (2026-10-25 21:00-21:50, measured):** a Jazzy (Fast DDS 2.14) Pi 5 against the
Lyrical (Fast DDS 3.6) Jetson. With the real graph up, `image_bridge`'s writer matched only the
Jetson's own readers: a raw-socket count on the Jetson showed **0 frame packets sent to the Pi**
(nor to the laptop), while discovery traffic flowed both ways; a restart matched one fresh reader,
then the next fresh reader got 0 again a minute later. On an isolated test domain (77) the same
writer matched 8/8 and 6/6 fresh Jazzy readers, also under a 20 MB/s local load, so it is not
size, WiFi or load alone -- a cross-version matching fault in the live graph. **The Pi 5 moved to
Lyrical** (`~/ros2_ws` lyrical-move, `scripts/ros_env.sh`): 5/5 fresh Pi readers 38-42 frames/10 s,
`agent_node` 42 frames/10 s, "Kino, what do you see?" answered from the camera in 11 s.
**Gate gap closed:** `./rover vlm` now also counts the frames ON the Pi 5 ("received on the Pi 5").


| what | evidence | status |
|---|---|---|
| Telegram 19:56-19:58 IST: "go near the door" -> "My camera feed isn't giving me a fresh image"; "send me the pic" -> "no current camera frame". Movement (L:180, F:100) worked | Pi 5 `~/.ros/log/python3_1824_*.log` | fixed by `./rover vlm` |
| `image_bridge` published 4 Hz **on the Jetson** (the vlm gate passed, `ros2 topic bw` 16 KB/msg) and the Pi 5 **discovered** it, but a fresh Pi 5 subscriber got **0 frames in 12 s** (reliable and best-effort alike). `/scan` reached the Pi fine | `ros2 topic info -v`: QoS and type hash match on both ends | — |
| Not the network: a probe publishing 1/4/8/16/32 KB Strings over the same Wi-Fi (MTU 1500) delivered 82/82 of every size | probe from the container -> Pi 5 subscriber | — |
| Restarting the vlm layer alone (`./rover vlm`) brought it back: 47 frames / 12 s on the Pi | | **cause open** — `image_bridge` had started at the moment nav2's bringup hung and was restarted (`/tmp/nav_restarts.log`, 14:16 UTC) |
| **The gap: the vlm gate only measures the rate on the Jetson**, so a bridge that the Pi cannot hear passes green | | next: have `./rover up` / `./rover vlm` check delivery from the Pi 5 side (frame_age of agent_node, or a Pi-side count) |

## 2026-10-25 — collision_monitor drops a LiDAR cycle when odom TF is late (twin, measured)

nav2 1.5's collision_monitor (`base_shift_correction: true`) looks up odom -> base_link AT the scan's
stamp. 150 x "Lookup would require extrapolation into the future" in ~40 min on the twin = ~0.6 % of
cycles: that cycle runs without the LiDAR (sonars still in). Measured 60 s: fusion2's odom TF arrives
19.1 Hz but already **53 ms old** (median; max 410 ms); scans arrive 107 ms after their stamp and **16 %**
carry a stamp newer than the newest TF. So the cause is fusion2 stamping its pose late, not the
monitor; very likely older than Isaac ROS 5 (fusion2 is unchanged), only reported now. Options, not
yet chosen: fusion2 publishes TF propagated to "now" (gyro + velocity); or base_shift_correction off
(no lookup, but a 0.1-0.2 s old scan at 0.9 rad/s is up to ~10 deg off). Measure on the real robot first.

## 2026-10-21 — YOLO on TensorRT + lock-and-track (CLOSED_LOOP_PLAN.md stages 1-4, branch `detector-trt`)

First step of the closed-loop "go near X" plan ([CLOSED_LOOP_PLAN.md](plans/CLOSED_LOOP_PLAN.md)).
Measured on the Jetson with no camera: 300 frames of the 2026-10-18 house survey, and
the REAL node fed those frames (target hunt; no depth/TF needed). Numbers and the
choice: `perception/nodes/yolo_backend.py` docstring.

| item | status |
|---|---|
| detections_3d already ran YOLO on the GPU (PyTorch), not the CPU; its cost is PyTorch's per-layer overhead: 35 ms + 33 ms CPU a frame, 1.4 GB | measured |
| ~~orin-nav:1.2's TensorRT 10.13 refuses this Orin ("Target GPU SM 87 is not supported"); JetPack 7.2's host 10.16 works. So `isaac_ros_tensor_rt` / `isaac_ros_yolov8` in the image cannot run on this board either | found; worked around (below) |  **CLOSED 2026-10-24: orin-nav:2.0 ships TensorRT 10.16; YOLO uses it directly, no /hosttrt.**
| choice of four: PyTorch fp16/448 (no gain), Ultralytics+engine (12 ms, still 1.4 GB), **own TensorRT runner (12 ms, 0.6 GB)** = default, .pt as automatic fallback. 448x256 input rejected: 5 of 18 of the .pt's objects | decided |
| same detections: 287/291 of the .pt's boxes, every difference at the 0.25 floor (FP16) | `perception/tests/test_yolo_backend.py`: ALL PASS |
| real node, target hunt: CPU 36.4 -> 16.1 % of a core at 5 Hz, 69 -> 34 % at 15 Hz; RSS 1389 -> 608 MB; same answers | measured |
| `./rover engine` (build, ~8 min, GPU) and `./rover detect` (picks the engine; host TensorRT mounted at /hosttrt for this process only; falls back to the .pt and says why) | done, launcher path tested in a side container |
| on the live robot (D555 + pose): CPU / nav rates before vs after with the whole stack | **next**, at the next bring-up |
| **stage 2: lock-and-track** (`target_lock.py`, `target_track_node.py`, `./rover track`; pixel_to_goal's reply + `object.z`, `camera`) | built; 13 synthetic cases + the node over ROS: ALL PASS (CLOSED_LOOP_PLAN.md "Stage 2 as built"); real camera next (stage 3/4) |
| **stage 3: the tracker on real recorded drives** | done: pose prediction 2.4-4.5 px, no colour time offset; tracker 100 % on all 5 reliable objects, 0 jumps among identical chairs; a frame-edge fix came out of it (CLOSED_LOOP_PLAN.md "Stage 3 results") |
| **stage 4: closed loop on the twin** | done: a 25 cm wrong first point -> one-shot misses by 21-24 cm, closed loop 1-1.4 cm; three tracker bugs fixed on the way (CLOSED_LOOP_PLAN.md "Stage 4 results"); `./rover approach <label>` for the real robot |
| Mac mini LLM unreachable (2026-10-21) | `singireddys-mac-mini.local` does not resolve, :8080 dead at .3/.7 -> every brain turn "my brain server is offline". **Owner: wake the Mac, check llama.cpp**; then rerun `./sim agents apt_s1` (also checks Pi 5 dev-1.6.12) |
| the .pt path's hidden 0.25 floor: `person_low_conf` 0.2 never took effect (weak people 0.20-0.25 never reached the tracker); kept as is on both paths | open question for follow-me tuning |

## 2026-10-20 — tight places: camera check, honest "too tight", no wandering (twin, branch)

The real robot's tight-place failures of the afternoon (T1-T9, kino_sim `docs/NAV_NEXT.md`)
worked on in the twin. Details and numbers: [NAV_PLAN.md](plans/NAV_PLAN.md) "Session 2026-10-20".

| item | status |
|---|---|
| LiDAR-only plans driven into camera obstacles, refused plans repeated (T1, T2) | fixed (86e5682 + 47a44dd + f70c47e); unit-tested; the last correction unmeasured in the twin |
| way_back wandering (T3) | fixed (50218cd); twin dead_end back-out 49 -> 40 s |
| a gap too narrow: minutes before giving up | fixed (eb3cf72): "too tight: N cm" in 3.3 s in the twin (was 269 s) |
| nav2 tries gaps it cannot plan (T5) | fixed (tight route leads at 42-52 cm), **unmeasured** |
| fixed tight-search size (730ba75) | **reverted** (e432bf7): twin timeouts |
| chairs44 (1 cm a side): results swing run to run for every version | open: camera flicker; D555 temporal filter to try |
| dithering at gap mouths before the tight route (29 s) | open: nav2 rotation shim to try |
| Jetson WiFi went silent ~1 min after a twin bring-up (3x; RTL8822CE, no crash, no power dip) | open: gone after leftover twin processes on the laptop were cleared (kino_sim 9ca4e58), not proven; read-only logger `~/netwatch/wifilog.sh` |
| merge into `rover-v1.1.16-review` | **merged** (owner, 2026-10-20 ~22:15), fix 5 and f70c47e unmeasured in the twin; what to undo if one misbehaves: NAV_PLAN.md "Merged into rover-v1.1.16-review" |

## 2026-10-19 — cross-room goals and a 49 cm door: fixed in the twin, then on the real robot

Seven fixes (reach crash, tight-route ping-pong, LiDAR blind 2 cm beside the body,
driving under low furniture, house route vs nav2, pinned beside furniture, plan
flip-flop) took the twin's 5-leg cross-room loop from "bedroom -> living room fails,
4 of 5 legs touch furniture" to **all 5 reached, nothing touched**. What, why and the
numbers: [NAV_PLAN.md](plans/NAV_PLAN.md) "Session 2026-10-19"; how it works now:
[NAV_GUIDE.md](NAV_GUIDE.md) §2.2, §2.3, §5.

| item | status |
|---|---|
| real-robot run (owner at RViz, evening) | **done**: same room 3/3; through the 49 cm bedroom door and back out after 3 more fixes (NAV_PLAN.md "The same evening on the REAL robot") |
| house route (legs along a route through the doors) | **ON by default** since 19b2026 (`REACH_HOUSE_ROUTE=0` turns it off) |
| `detections_3d.py` (follow layer): 58% CPU + 1.1 GB RAM while publishing nothing; the Orin was at load 24, 157 MB free | **fixed** 00ab7aa (twin): it SLEEPS while nothing subscribes -- 1 % CPU (was 29 % on the twin); wakes in 0.2-0.4 s for follow / a target hunt (follow_node 386ddf9 waits for it). Nothing subscribed: the brain dropped its consumer. Real-robot check at the next bring-up |
| camera map: something ~32 cm ahead in the bedroom doorway (2 refusals, ~45 s) | open: look at bag `20261019-183641_rviz_real3` |
| nav2-driven goals end up to ~10 cm off (turn-only finish, by design) | open: straight nudge along the heading, twin first |
| front sonars (owner's HC-SR04s on their own ESP32 -> Pi 5 -> `/sonar/*`) in the collision monitor, as a witness and to vouch camera specks away | **built, live**, not drive-tested (NAV_PLAN.md "Later the same evening"); twin chairs / door + a hidden low object, then the robot |
| sonar node at boot | **owner**: `sudo cp ~/ros2_ws/src/langrobo_ros/systemd/langrobo-sonar.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable langrobo-sonar` (Pi 5) |
| sonar mounting: S1 (TRIG GPIO5) = left, faces flush, straight, level | `assumed` in params.yaml until the owner confirms |
| tight route follows its plan (b7191fe) | live, tests pass; no real goal with a plan has exercised it yet |
| **Pi 5 off the network** (no ping) the night of 2026-10-19 | open: power first (it feeds two ESP32s over USB) -- `vcgencmd get_throttled`, `dmesg` after it is back |
| grazes in turns near walls (nav2 assumes no skid-steer slide) | open |
| 7 cm toy block driven through; 3 cm slipper unseen | open (perception) |
| legs 1.5-3 min | open (speed) |

## 2026-10-18 — Isaac ROS 4.6 upgrade: `orin-nav:1.2` built, twin run (step E) passed; real-robot run (F) next

Done and superseded by Isaac ROS 5.0 (`orin-nav:2.0`); the plan is in git history
(`git log -- ISAAC_ROS_4_6_UPGRADE.md`).

## 2026-10-18 — the twin moves to Isaac Sim (new laptop)

The twin runs THIS code on simulated hardware again (kino_sim, Isaac Sim 6.2 since 2026-10-18;
SYSTEM_OVERVIEW.md §3). Found on it, for the real robot:

| item | finding | status |
|---|---|---|
| door clearance | home_real goal 2 passed the 80 cm door frame at **0.7 cm** (2.8 cm in the morning run, 3.5 cm on the 10-11 twin): no touch, but no margin | open: look at nav2's inflation / the 1 cm hard margin in doors |
| the 1 cm tablet | driven over on goals 1 and 4, as on the 10-11 twin (below the lidar plane and nvblox's slice) | known (#3) |
| leaving a corner | home_real, from (0.3, -0.45, 180 deg) by the shoe rack / fridge (where the tour ends) to (3.05, 0.1): nav2 "no path: planner found none", `tight` "no fit found in the time" (3 s, 2837 expanded), `way_back` timed out twice ("stuck: the controller made no progress"), then `pass_far` got out after ~250 s; attempt 2 was on its way when cancelled at 298 s. | open: why no plan from there (the corner's costmap, the 3 s tight budget); the twin reproduces it: `./sim scenario home_real`, then `TWIN=1 ./rover reach 3.05 0.1 0` |
| twin vs slam resume | `./rover stop` saves the room and `./rover slam` resumed it, but the twin always resets the rover to its world's start | fixed: `SLAM_FRESH` defaults to 1 under `TWIN=1` |
| twin vs laptop ssh | camera/lidar/reset ssh-ed into the laptop (`rakhi24`, `/workspace`): a new laptop broke it | fixed: the twin announces itself on `/sim/hardware`; `/sim/reset` |

## 2026-10-11 — a clicked goal with room to spare took 551 s and failed

Goal 2.47 m away through a ~60-70 cm corridor (the body needs ~44 cm).
`reach`: nav2 "no valid path" x4 with back-up + wait (~60 s), tight route (one
turn timed out at 30 s), then gap pass: **2 x 240 s in a turn**, 47 deg off.

| item | finding | status |
|---|---|---|
| **pass turn deadlock** (goal_exec_node) | in pass mode it stopped whenever the depth view was > 1.0 s old; depth_gate passes nothing while the rover rotates (blur), so every turn went stop / refresh / creep / stop. Each wait pushed the stall clock on, so it never fired; only gap_pass's 240 s cap ended it | **fixed:** turns no longer wait for a fresh view (LiDAR + nvblox memory; cancel only if > 15 s old); all depth waits of a goal capped at 20 s. goal_exec restarted 04:26 UTC. **Re-click the same goal to verify** |
| **camera-only lethal cells** | global costmap: 8206 lethal cells, **7695 nvblox-only**, 511 shared with the LiDAR; diagonal streaks and marks behind LiDAR walls; 14 % of cells free, 40 % inscribed. Same start poses plan fine minutes later (0.1-1.9 s), so the corridor was blocked when clicked | open -- tape tests with `nav/tools/measure.py`, then depth filtering / camera-mark clearing |
| costmap publish rates | global 0.73 Hz (set 1.0), local 1.67 Hz (set 2.0), Jetson load 13-17 | open |
| nav2 recovery | 4 x (back-up + 5 s wait) before reach's own fallbacks: ~1 min per attempt | open, optional |

## 2026-10-09 — bring-up after the rebuild (ESP32 on USB), and a weak-WiFi evening

`./rover up` from cold: every layer gate passed (camera -> vlm), wheels 20 Hz over the
ESP32's new USB cable to the Pi 5. Then the Jetson's WiFi decided the evening.

| item | finding | status |
|---|---|---|
| **Jetson WiFi** | `Airtel_Singireddy's` 5 GHz, **-72 dBm (47 %), tx 6 Mbit/s**, sending ~2.3 Mbit/s of ROS data. ssh logins 15-30 s, ping up to 1.3 s, then ~1 min with no route at all. From the Pi 5 `/scan`, `/odom`, colour all 0 Hz while the Jetson's own rates were fine. Recovered by itself (~40 ms ping): every `fleet.sh check` line OK | the cure is signal (robot / AP placement) or the Pi 5 <-> Jetson cable (2026-10-07: jumbo-clean) |
| depth while the link was bad | **4.9 Hz** at the Jetson (IR 21.8, load 20); **18 Hz** once the WiFi recovered (load 16). Writers blocked on an unreachable reader is the likely cost -- not proven | re-measure on a healthy link; issue 1 stands |
| `rakhi-jetson.local` lost after the power cycle | avahi; `sudo systemctl restart avahi-daemon` on the Jetson (passwordless) fixed it; one later miss from the Pi 5 was the dead link | known (Pi 5 robot-start skill) |
| `./rover view`: laptop at a new address (.5) never found | host key checked per IP -> unknown host -> BatchMode refused. **Fixed:** keyed by the alias `rover-laptop` (OPERATIONS.md §5 "The laptop key") | fixed, tested from scratch |
| `./rover view`: exits silently after "config synced" | two `$(ssh ...)` under `set -eo pipefail` with a failing last command (`pgrep` / `ls` finding nothing) -- the on-demand-Xwayland path (TODO 35) could never run. Same trap as #9 | fixed (`|| true`) |
| `./rover view`: "nobody is logged in" on a timed-out ssh; `[pi5]`: "agent_node not found" on a timed-out ssh | an empty answer read as a fact. Both now say SSH_OK first, so a timeout says "did not answer", and timeouts are 15 s | fixed |
| `./rover view --restart` restarted nothing | `pkill` + `sleep 2`; rviz2 takes longer to exit, so "already running". Now waits until gone (SIGKILL at 10 s) | fixed, tested |
| wheel encoders, parked | `/wheel_ticks` + `/wheel_state` 20 Hz at the Jetson, four steady counts, fusion2 silent. Directions only show on a nudge | owner: `./rover wheels --nudge` with the rover watched |

## 2026-10-07 — bench mode: rover taken apart for cleaning (same build returns)

| item | finding | status |
|---|---|---|
| D555, direct cable to the Jetson | no switch: `enP8p1s0` MTU 9000, IR 29.9 Hz, depth 29.9 Hz, emitter off. Confirms the Waveshare switch was the jumbo-frame fault | works |
| LiDAR, ESP32, BT speaker | not connected (taken apart) | `./rover up` stops at `lidar` by design until the rebuild |
| camera to brain without a pose | the `vlm` layer refuses without `/odom`, so `image_bridge.py` was started by hand: colour 4.6 Hz received on the Pi 5. `look()` works; nothing can drive | bench only |
| PyCharm Gateway, MacBook (.6) to Pi 5 | Pi side is fine: the 2026-10-06 21:01 session connected and opened `~/ros2_ws`; it ended at the power cut (log ends in NULs). `.idea` files checked, not corrupted. The Pi announces itself as `rakhi24-desktop` (resolves only as `.local`), and an old Gateway entry pointed at the dead .22 | **owner, on the Mac:** key login + `Host pi5` (HostName 192.168.1.16) in `~/.ssh/config`, delete old Gateway entries, connect with key pair to 192.168.1.16, PyCharm 252.26830.27, `/home/rakhi24/ros2_ws` |

## TRIAL in place: LiDAR grounding for doors / walls (G1) -- verify or remove

**What it does:** when the brain asks to approach a door, wall, cupboard, wardrobe,
fridge or sofa, `pixel_to_goal` measures it with the LiDAR (the nearest continuous
surface across the middle of the VLM box's bearing) instead of the camera.
Everything else is unchanged.

| proven | not proven yet |
|---|---|
| 16 offline tests; live "the wall" under the desk: 1.24 m, past the legs and the bin (camera said 1.08) | **the real door** (closed, open, at an angle); a full "go near the door" drive through it |

Known weak spots: an **open** door (the LiDAR may measure the next room); a wall
with furniture in front (takes the furniture); only `approach` sends `what=`
(`locate.py`, `photo_recall.py` do not).

**Test:** rover ~2 m facing the closed door, then
`docker exec rover bash -lc 'source /opt/ros/lyrical/setup.bash; python3 /opt/rover/perception/tools/ground_check.py "the door"'`
(never drives) and compare with the LiDAR; again at an angle and with the door open.

**If it does not work:**
- *Turn it off:* `LIDAR_GROUNDING = False` in `perception/nodes/pixel_to_goal.py`, then `./rover vlm`.
- *Remove it:* `git revert ad1319f 9fda655` (Jetson) and, on the Pi 5,
  `git revert 72e0bae` + restart the brain (the Pi side alone is harmless: the
  Jetson ignores `what=` when the trial is off or reverted).

**Keep regardless** (proven tonight): the camera re-calibration (add9474) and
D1 -- ignore specks, prefer the middle of the box (866a97d, 1dc6d96).

## 2026-10-04 (evening) — still open after the day's fixes

The day fixed S1-S5, S7, S10, the ghost marks, the RViz colours and the lost
CLI goals (sections below). **Tested live through Studio's API** (Pi 5
`/tmp/studio_test.py`, the same thread calls as the Studio page): "where are
you?" answered from the robot (B, after a wording fix, Pi 5 41dd3e4); "go near
my dad" asked what he looks like and did not move (E); "send me a picture"
went to the owner (C). The ghost rule and the blocker view were floor-tested
with the owner. Unit tests: Pi 5 492, Jetson trail 7 + ghost 8 + blocker 4 +
obstacle suite. What is left, most useful first:

| # | what | evidence | next |
|---|---|---|---|
| E1 | ~~Studio arrival report not yet seen live~~ **passed 2026-10-04** | Studio "go near the box": drove (1.1 m), and 22 s later "[SYSTEM] Navigation succeeded ... I can see the box ... 0.5 m away" arrived in the Studio thread by itself; "where are you?" then said "arrived 37 s ago". Cosmetic: the arrival check reads "the box in front of me in front of me" (the description is quoted inside a sentence that says it again) | trim "in front of me"-style phrases in `approach.arrival_check` |
| E2 | **The way back, after its fixes, not re-run** | live 2026-10-04: started as designed (2 hops, 1.41 m nearer), then a real tight spot; the 45 s hop limit and the honest note came after | a blocked-doorway drive with the owner; expect a goal over in < MAX_S and a note that matches the failure |
| E3 | **S6: a small turn stalls beside furniture** | a -27 deg turn beside the cot moved 1.5 deg, twice (goal_exec "turn stuck") | floor test with the rover beside the cot; swing check vs deadband |
| E4 | **The Jetson is overloaded** (= issue 1) | load 12-14 on 6 cores today; nav2 needed two bringups; depth stopped 7.8 s mid-approach; ghost_clear adds ~15% of a core | the heavy Python nodes first (fusion2, lidar_odom); nvpmodel is the owner's call (power supply) |
| E5 | **The vision model is slow** (= issue 3) | camera turns took 83-286 s in the 2026-10-04 conversation | Mac side: model / server flags (`--swa-full`, speculative decoding) |
| E6 | **People cannot be recognised** | "go to my dad" now asks what he looks like (S5) -- safe, not smart | a face/person-ID step, owner's choice whether to build it |
| E7 | **S8: corrections are not remembered** | "that screen is a cot" was only acknowledged | label a photo-log entry from a correction |
| E8 | **ghost_clear at walls** | a few marks right AT walls 2+ m away were erased (a slanting wall's return from beyond them) | if the rover ever touches a low thing against a far wall: `ROVER_GHOST_CLEAR=off` and report |
| E9 | **A LiDAR-layer mark in a shadow stays** | 1.4 m behind the rover, with something at 1.15 m in front of it: no beam reaches it | correct (nothing can say it is gone); clears when the blocker moves or the rover turns |
| E10 | **The Bluetooth speaker** | `br-connection-page-timeout` after the power cut: off or out of range | switch it on; the voice service picks it up |
| E11 | **Not pushed** | Jetson `rover-v1.1.7` 11 ahead, Pi 5 `dev-1.5.0-voice` 3 ahead of origin | push when the owner says |
| E13 | **ssh to the Pi 5 stalls at login** | three times on 2026-10-04: the Pi answers ping, teleop and the ssh banner, but key authentication hangs for minutes, then recovers on its own. Not memory (5.3 GB free, no swap, load 1.4 at the time); twice right after restarting the brain + Studio | next time: `journalctl -u ssh` on the Pi's own console; check `UseDNS` / reverse DNS for the Jetson's address |
| E14 | **Owner sees "some issue" in RViz -- not yet described** | checked 2026-10-04: every enabled display has a publisher and RViz is subscribed; blocker views carry all colours; no RViz errors but one, `glsl120/indexed_8bit_image` "active samplers ... same texture image unit", present in every RViz log since before that day (Intel Iris Plus, Mesa, GL 4.6). Remote screenshots are blocked by GNOME and an xwd grab garbles the 3D view, so the screen itself is unseen. A black square the size of the 8 x 8 m costmap showed in that grab | ask the owner what it looks like; first test: untick "Walls + body margin" -- if a black square goes, its clear cells draw black on this laptop |
| E12 | **Saved places are gone** | the power cut restarted odom; places saved before it are in the old frame | re-save the ones wanted |
| E15 | **"Go near the door" took 4.9 min; the yellow nav2 plan appeared only in the last 30 s** | Studio thread `01a10695`, 16:40:01-16:44:56 IST. The first `look()` VLM box was the whole door height, `[112,0,266,324]`. `pixel_to_goal` chose 1.76 m, but its depth slabs were at 2.1-2.3 m with clutter at 1.51 m, so the goal landed in front of the door among furniture at odom (-1.08, 0.65). `reach` moved it 25 cm to a free spot, but the only way in was a 31.6 cm gap (the rover needs 42 cm). nav2 said "no valid path found" every ~1.5 s for 40 s (so no `/plan`, no yellow line); then gap-pass "too tight", goal_exec "obstacle 0.42 m into the leg", nav2 no path again, a pass attempt that stalled, a 4th nav2 try. Cancelled at 241 s. A fresh look picked another part of the door, 2.48 m away and **confirmed by the LiDAR** (5 of 9 scan points). The plan drew at once and the rover arrived in 32 s, 3.3 cm off | (1) a large VLM box (door, wall) should take the LiDAR surface like the second query did, not the nearest depth slab; (2) when nav2's first plan fails "no valid path", try another pixel or look again within seconds, instead of spending 241 s on retries |

## 2026-10-04 — a Studio conversation with the robot, reviewed against the logs

Studio thread `01a104f3`, 08:56-09:11, rover on the fused pose; checked against
Jetson `reach` / `goal_exec` / `pixel_to_goal` logs and Pi 5 `/tmp/langgraph_dev.log`.
Fixes are in the Pi 5 brain (`~/ros2_ws`) unless marked Jetson.
**Fixed 2026-10-04:** S1-S5 in Pi 5 `a362e8a` (492 tests pass; deployed, brain +
Studio restarted); S7 + S10 in `3b15b5e` (reach: way back along its trail, look
first, stop after 3 identical failures; live-tested, see the commit). The `rover
wheels` check now also checks the ESP32 is subscribed to `/cmd_vel` (`2c29381`).
**Ghost marks fixed 2026-10-04 (owner's choice: the LiDAR rule):**
`mapping/nodes/ghost_clear.py` sits between nvblox and nav2 / goal_exec / reach
(`/ghost_clear/grid`): a camera mark the LiDAR also hit is tall (a person);
when the LiDAR sees through it, it is erased; marks under the rover are
erased; a mark only the camera saw (a shoe) is never erased by the LiDAR.
Floor-tested with the owner: legs left behind the rover after a turn were
erased (no LiDAR there now); a box under the LiDAR beam stayed kept (45 marks,
0 erased) with the camera turned 104 deg away. 15% of a core. Watch it:
`mapping/tools/ghost_watch.py`; RViz: `/ghost_clear/erased`; off:
`ROVER_GHOST_CLEAR=off`. Not yet seen: a few wall cells at 2+ m erased (a
slanting wall's return from beyond them) -- watch for low things at walls.
**Still open:** S6 (a small turn stalls beside furniture) needs a floor test; S8
(user corrections) not started; the ghost marks themselves (below) -- the way
back routes around them only when a look clears them. On 2026-10-04 the rover
was boxed in by marks under its own outline (LiDAR nearest 31 cm) and only a
map restart (`./rover map`) freed it. Clearing them for real is a choice for
the owner: nvblox decay off is deliberate (launch file, "DO NOT LET THE MAP
FORGET"), so the options are a slow decay, nvblox's dynamic mode, or clearing
marks the rover's own body has driven over.

| # | what the robot did | what really happened (evidence) | fix |
|---|---|---|---|
| S1 | "Where are you now?" -> "about 1.5 m from the door" | it had **arrived** at 09:00:30, 4.4 cm (reach). Studio log: `nav done ... listener=NONE` -- the arrival was thrown away. The Dad drive's failure (09:16, "gave up after 4 attempts") was thrown away too, so "say good morning" could never run | Studio registers the nav-done + system-turn callbacks like agent_node (issue 8), or Studio refuses to drive and says so |
| S2 | "check your location again" -> `move_robot S` (a STOP), then "I am positioned near the door" | no tool reports where the robot is or whether a drive is running; `get_robot_status` only says camera + body. It guessed, and stopped the robot to do it | `get_robot_status` adds pose, the active drive (label, distance left) and the last drive's result |
| S3 | "send me the picture" -> "I have sent a photo to Rakesh" | the tool **failed**: `I don't know 'Boss' on Telegram`. Nothing was sent | "Boss"/"me" resolves to the owner; the failure text says "NOT sent -- tell the user" (as scan_surroundings does) |
| S4 | "go near the person" -> after **286 s**: "couldn't measure the distance ... too close, too far, or reflective" | it **had driven 2.5 m** to her (reached 09:04:53, 7.5 cm). The arrival photo then lost its depth (`no_depth_near_stamp: 7849 ms`, `moved_before_depth`), the VLM took 45 s, the hold expired; the retry photo no longer showed her (she moved). The reply hid the drive and blamed reflectivity | the reply says what happened: "I got close; she moved out of view." Re-ground on the fresh photo without a second 45 s locate when the robot is still. Jetson: why depth stopped for 7.8 s after the drive (open issue 1) |
| S5 | "go near my Dad" -> "I have located your father" | the robot cannot recognise people. Photo recall picked the floral-dress woman's spot (same pixel 56,164, same 2.74 m as 09:03), then the search took the first man it saw, 4.1 m away. It passed "the man who is my Dad" to the VLM verbatim | person identity: ask the user what Dad looks like (or say it cannot tell who is who) before driving. A tool rule, not a prompt hope |
| S6 | door: first attempt "goal_exec stalled: turn stuck -26.8 deg" | Jetson: a -27 deg turn beside the cot moved 1.5 deg, twice; escape timed out, pass failed; reach gave up at 41 s. The search from where it stood then reached the door in 14 s | Jetson: why a small turn stalls next to furniture (swing check vs. deadband) -- reproduce beside the cot |
| S7 | Dad drive: 316 s of "no path: planner found none" | the goal 4.1 m away (through the doorway) had no plan, 4 attempts; nobody was told (S1) | after S1, the failure reaches the user; reach could say "no path" after 2 tries, not 4 |
| S8 | the woven cot was called "a decorative screen", and the correction was only acknowledged | VLM limit (issue 3); nothing stores a user's correction | optional: a user correction goes into the photo log as a label |
| S9 | "what are you looking at" while in `navigate` -> tried `scan_surroundings` | the backstop caught it and handed to `local_agent` (works as designed) | -- |

**S10 — the Dad drive went the wrong way and stayed stuck (Jetson).** The goal
(the brother, 4.1 m, (-0.73, -0.68) odom, in the other room) was back through the
doorway the rover had just driven in by. nav2 sent it 2 m **sideways** instead
((3.46,-0.41) -> (2.20,-2.49) in 17 s), into the pocket behind the cot, and from
there every plan failed for 5 min (4 identical retries, backup/wait each time).
Cause, measured on the live maps afterwards: the LiDAR SLAM map shows the
corridor it drove in by **free**; nvblox's grid has **specks** in it (12 blobs of
1-3 cells + larger ones, 2.5 cm cells, `/nvblox_node/static_occupancy_grid`),
each 0.04-0.2 m from the route. Rebuilt from nvblox alone with nav2's inflation,
the corridor costs match the real global costmap (99 = blocked wherever a speck
is within ~0.2 m). So the way back was closed by depth leftovers -- likely the
people who walked through the doorway (nvblox does not decay, issue 5) -- and
nothing in reach/nav2 re-checks them: the camera faced away, so they never
cleared. reach also never tries the path it **just drove**, which it knows is
passable. Pictures: `docs/img/2026-10-04_dad_drive_*.png`.
Fixes: (a) on "no path", reach turns the camera toward the blocked direction so
nvblox re-observes and clears it, then replans; (b) a breadcrumb fallback --
retrace the rover's own recent track (checked against the live LiDAR, not
nvblox) toward the goal; (c) two identical "no path" from the same spot ->
stop and report, not 4; (d) maybe: drop nvblox specks the LiDAR does not
confirm *above the LiDAR's height only* -- but chair legs are 1-3 cells too,
so not without a floor test.

Slow turns: "move towards the door" 88 s, "go near the person" 286 s, "go near Dad" 83 s
before its drive started -- most of it VLM round trips (issue 3).

## 2026-10-03 (late) — Pi 5 ssh/IDE, ports, real-rover bring-up

Focus is the **real rover only**; the twin is parked (owner reviews it later).

| item | finding | status |
|---|---|---|
| ssh to the Pi 5 | 192.168.1.16 answers (MAC 2c:cf:67:24:d6:bf, hostname `rakhi24-desktop`, `~/ros2_ws` there); sshd on :22, all interfaces. 192.168.1.22 is **no host at all** (no ARP reply, no route). Nothing on the Jetson, Pi 5 or laptop (.17) mentions .22, so it is a saved connection in the **IDE client** (JetBrains Gateway/PyCharm on the machine at .6, which does log into the Pi 5 by password) | **owner: edit/delete the saved .22 connection in Gateway; recreate it as rakhi24@192.168.1.16, port 22, project `/home/rakhi24/ros2_ws`** |
| PyCharm can't open `~/ros2_ws` on the Pi 5 | `.idea/workspace.xml` was corrupt (a truncated save left `mponent>\n</project>` after the end, "junk after document element", line 257); PyCharm logged "Save blocked". It also has only the old 252 backend; the client is 262, so Gateway will download 262 the first time | fixed: moved aside to `.idea/workspace.xml.corrupt-2026-10-03` (per-user IDE state, untracked; PyCharm rebuilds it) |
| ports, Pi 5 | TCP: 22 (ssh), 8091 (teleop), 127.0.0.1:8090 (agent_node), 127.0.0.1:2024 (Studio). UDP: 8888 micro-ROS, 7000-7004 + 74xx DDS, 11811 discovery server. No strays, no duplicates | clean |
| ports, Jetson | TCP: 22, PyCharm remote-dev on 127.0.0.1 only (5990/63342/...), 5201 iperf3 server (left from the switch test), 6566 (saned) | clean. iperf3 is harmless; stop it if unwanted |
| Mac mini LLM/VLM | Was not on the rover's network (the owner moved it). Now `singireddys-mac-mini.local` = **192.168.1.5** from the Pi 5; `/health` ok; text reply 0.8 s; a live D555 frame described correctly (office chair + white chair, tiled floor) in 4.3 s. (.6 = owner's MacBook Air; .7:8080 is an unrelated web server) | **fixed**. The brain calls it by name, so no config change |
| bring-up | `./rover up` exit 0: IR 30 Hz, depth 28.6, VO 28.4, gyro 203, lidar 10, lidar odom 10, `/odom` 20 (LiDAR-anchored, sd 0.6-0.7 cm), cuVSLAM 44 landmarks, slam map 0.5, nvblox 4.9, costmaps 0.9/1.7, colour for Pi 5 4.6, wheel_state 20-21.5; teleop AUTO; RViz on the laptop (.17) | up |
| twin on the laptop | `home_real` world was still running from 18:42 (domain 42, so it never touched the real wheels, but it was using laptop CPU next to RViz) | stopped with `./sim down`. Twin brain (Pi 5) and twin Jetson stack were already down. Restart all: `fleet.sh twin up` on the Pi 5 |
| Jetson `/etc/hosts` | `192.168.2.10 rakhi24-desktop.local` ("ethernet via JioAirFiber switch") was left over, so on the Jetson the Pi 5's name went to a dead address; the container copies it at creation | fixed: now `192.168.1.16` on the host (backup `/etc/hosts.bak-2026-10-03`) and in the running container |
| "go near the door" from Studio: "I can't find the door" | the brain looked once (`snapshot_expired`), then both search turns (-45, +94 deg) **stalled at 0 deg rotation**; 0.61 m+ clear all round, so not boxed. Nudge: wheel peaks 0.060/0.068 vs 0.090/0.086 at 20:43 for the same 0.05 m/s: **battery sagging**; turns (skid scrub) fail before straight driving. The rover had also been moved 1.1 m / 112 deg after arriving at the door (pose healthy, same origin) | **owner: charge before more motion tests.** Code: a stalled search turn should say "my turn didn't move, battery may be low", not "can't find it" (D3) |
| two Studio servers | a second `langgraph dev` (19:28) could not get :2024 but kept its workers and a second `/studio_bridge` | killed the orphan; one bridge now |
| Studio + agent_node both up | both publish `/cmd_vel` and poll Telegram | known (see STARTUP.md): stop Studio before driving from Telegram |

## 2026-10-03 (evening) — wired network: the Waveshare switch and the D555 (PARKED, owner tests later)

Goal: D555 + Jetson + Pi 5 on one gigabit switch (Waveshare Industrial 5P, SKU TIFPS0683, RTL8367N),
no WiFi between Jetson and Pi 5. **Today the camera is back on its direct cable (works) and the Pi 5
talks to the Jetson over WiFi.** Jetson enP8p1s0 = 192.168.11.70 only, MTU 9000, as before.

| measured | result |
|---|---|
| D555 network config (`~/rs_build/rs-dds-config`, read-only) | MTU **9000**; `--mtu 1500` refused: "Camera FW supports only MTU 9000" (FW 7.56.19919.4144). Nothing written to the camera |
| D555 streaming, direct cable | 4764 of 5000 packets are **9010-byte** frames; 659 Mbit/s; IR 30 Hz, depth 30 Hz |
| D555 through the switch (2 ports, same cable + injector, full 2-3 min boot) | only <= 700-byte packets arrive (discovery, IMU); no jumbo frame ever; driver "zeroed intrinsics" / "No RealSense devices" / emitter "control channel not ready" |
| switch port lights | Jetson port yellow + orange, camera port yellow only (camera leg possibly negotiated < 1000 Mb/s) |
| Jetson <-> Pi 5 through the switch (DDS, 200 kB messages) | 160/160 each way at MTU 1500; 0/160 when the Jetson port was 9000 (the Pi 5 is 1500) |

Waveshare's wiki claims "forwarding 9216 bytes huge data packet". Two explanations remain, both on
the switch side: (1) the board only forwards ~1536-byte frames, or (2) the camera's port negotiates
100 Mb/s with this switch (a 660 Mbit/s stream cannot fit). The clean test: Jetson <-> Pi 5 through the
switch with both at MTU 9000 (`sudo ip link set eth0 mtu 9000` on the Pi 5, temporary) and a ping-size
sweep. Options: a USB 3 gigabit adapter on the Jetson (camera direct, switch on the adapter) --
recommended; D555 FW 7.58.38448.10612 (librealsense 2.58.2's, "enables configuration of MTU size and
delay") then `rs-dds-config --mtu 1500 --transmission-delay N`, only helps under (1); or a switch with
real 9K jumbo. Traps found on the way (memory note): the D555 refuses pings > 1472 bytes although its
data is jumbo; it takes ~2 min to boot; plain `rs-enumerate-devices` in the container has no DDS (use
`LD_LIBRARY_PATH=/root/librealsense/install/lib`).

**2026-10-04 retest with the owner -- the switch drops every frame over ~1.5 kB.** Both cables were proven
first, each on its own direct to the camera: the RealSense cable, and an unbranded Cat6+ that sent 45,105
x 8968-byte payloads in 5 s, IR/depth 30 Hz, 0 errors, and real IR/colour/depth images (checked by eye).
Then Jetson -> Cat6+ -> switch -> RealSense cable -> D555:

| run | link (Jetson side) | largest frame from camera | topics |
|---|---|---|---|
| ports A, camera not power-cycled | 1000 Mb/s, 0 errors | 1384-byte payload; **0 jumbo** in 10 s | IMU 200.9 Hz; IR1, IR2, depth, colour, aligned: **no data** |
| ports B (both cables moved), D555 PoE-cycled | 1000 Mb/s, 0 errors | 702-byte frame; **0 jumbo** in 10 s | IMU 201.8 Hz; every image topic **no data**; driver "notification sample(s) lost" x34, "control channel not ready" |

Two ports and two runs, proven cables, and the same result: small packets pass and nothing large ever
does. That is explanation (1) above. Explanation (2), a 100 Mb/s camera leg, would still let *some*
9010-byte frames through, and none ever arrived. Return reason: the switch does not forward jumbo
frames, which its wiki advertises (9216 bytes).

**The Pi 5 cannot be the test partner for a ping sweep.** Its eth0 (macb, kernel 6.8.0-1065-raspi)
reports maxmtu 10222 and takes MTU 9000 (only with the link down: "Device or resource busy"
otherwise), but on a *direct* cable to the Jetson nothing over 1500 crossed in either direction, not even
1600 bytes. Its rx counters didn't move and tcpdump on the Jetson saw only 1514-byte frames. Set back to
1500 the same day. A ping sweep needs a laptop whose jumbo ping passes on a direct cable first.
The procedure for that, from the Mac mini: [WAVESHARE_SWITCH_TEST.md](reports/WAVESHARE_SWITCH_TEST.md).

**2026-10-07 retest, direct cable Jetson `enP8p1s0` <-> Pi 5 `eth0` -- jumbo frames DO work; the note above is overturned.**
Pi 5 set with `sudo ip link set eth0 down; ... mtu 9000; ... up` (temporary, run over WiFi SSH); Jetson given a
temporary 192.168.2.70/24 on `enP8p1s0` (Pi 5 eth0 is 192.168.2.10/24), removed afterwards. Both links 1000 Mb/s.
Ping with DF set: payloads 1472/1600/2000/4000/8000/8972 all 5/5 Jetson->Pi, 1472/1600/4000/8972 all 5/5 Pi->Jetson,
RTT 0.6 ms at 8972. Then 2000 x 8972-byte pings at 2 ms spacing: 2000/2000, 0 errors/drops; the Ethernet port carried
18 MB (2110 packets, ~8.6 kB each) while WiFi sent 107 kB, and WiFi's MTU is 1500 so DF jumbo cannot route there.
Before the Pi 5 was at 9000, everything over 1472 failed, so the earlier "nothing over 1500 crossed" was most likely
the MTU not actually applied (NetworkManager's `netplan-eth0` has mtu `auto`; check `ip link show eth0` after setting).
**So the Pi 5 IS a valid jumbo test partner** for the switch sweep (WAVESHARE_SWITCH_TEST.md) -- no laptop needed.
The Pi 5's MTU 9000 lasts until reboot.

**2026-10-07, same pair through the Waveshare switch -- the switch has a hard 1500-byte limit. Final.**
Jetson and Pi 5 each on a switch port, both MTU 9000, both 1000 Mb/s, same addresses. DF ping payloads Jetson->Pi:
1472 passes (3/3); 1480, 1500, 1518, 1550, 1600, 2000, 4000, 8972 all 0/3. Pi->Jetson: 1472 passes; 1500, 1600, 8972
all 0/3. The owner's own run: 1472 10/10, 8972 0/10. The cutoff is exactly a standard 1518-byte Ethernet frame
(1500-byte IP packet), so the switch does not do jumbo at all, whatever the wiki says. Every part other than the switch
is proven (both cables, D555, Jetson, Pi 5). **Return/replace the switch; any replacement must be tested with this
same ping (`ping -M do -s 8972`) before the camera goes on it.**

## 2026-10-03 (night) — the twin (simulator) and what it found

A laptop twin of this rover: github.com/Rakeshreddysr2401/kino_sim
(private). The laptop is only the WORLD (measured body, lidar, depth camera,
gyro, the wheels' real slide); THIS code is the brain, then run as a second
nav-only instance in the rover container on ROS domain 42, beside the real
stack on domain 0 (since 2026-10-11 the whole stack: `TWIN=1 ./rover up`). Every run is judged on
the true pose against the true obstacles. Results: kino_sim docs/STATUS.md.

| found by the twin | status |
|---|---|
| goals > ~4 m away failed at once: the global costmap is an 8 x 8 m rolling window ("outside bounds") | fixed 302de1b: reach drives legs of <= 3.2 m |
| turn-and-shuffle came 0.2 cm from a box while the pivot was unlearned | fixed 302de1b: goal_exec +3 cm until learned |
| things under 3 cm (slippers, a laptop) are invisible to nvblox and the lidar: driven over | **open** -- a 1 cm slice sees them but floor noise then boxes the rover in (rejected); next: 2 cm, or a close-range floor sensor |
| gap passes 1-4 cm from the chair leg (S-gap 45/50/60) | **open** -- MPPI margin 4 cm froze it (rejected); next: speed / cost near obstacles |

The real rover's reach / goal_exec load 302de1b at the next `./rover nav`.

## 2026-10-03 — close quarters (narrow-gap tests with the owner)

Test: a 45 cm gap, spray bottle one side, a ~7 cm chair leg the other (an
S-gap); the rover touched the leg in all three runs. Root causes and fixes,
all committed on `rover-v1.1.7` (33fd348, 146361c, 15029cd, 11ee9b7 + the
review commit after it):

| what | fix | status |
|---|---|---|
| Nav2 Spin swung the outline blind in the gap | Spin out of both BT recoveries | in |
| reach's pass refused since 09-27 (sent 1 cm, goal_exec needs 2) | `PASS_MARGIN = 0.02` | in |
| Turn smear: objects mapped again 3-10 cm beside themselves | `mapping/nodes/turn_gate.py` + `depth_gate.py`: depth to nvblox only after 0.8 s with no turn; depth memory places frames at their stamp | measured (central-view smear 17 -> 5 cells at 6-10 cm) |
| Chair leg barely in the map | nvblox slice 5 -> 3 cm | measured (leg ~6 cells -> tip + edge) |
| Planner routed with 0.8 cm to the leg | global `footprint_padding` 0.04 | plan-checked; 45 cm gap = no path |
| Live depth reads mid-air points in front of white walls (emitter off for cuVSLAM) | exact moves use `nav/nodes/fused_obstacles.py` (nvblox fused map); `ROVER_OBSTACLES=depth` reverts | live turns OK; tests `nav/tests/test_obstacle_sources.py` |
| reach drove into the gap mouth / looped escape + nav2 | on no path or a jam: look, straight pass first (1.8 / 1.3 / 0.9 m) | floor run at 60 cm next |

**Open:**
- A 45 cm gap is below what can be promised: the fused map is 2.5 cm cells,
  the pass needs 38 + 2 x 2 cm, and it reads 41 cm. sim_gap_pass agrees
  (46 cm is the boundary). For 45: a sharper near view -- tilt the D555 down
  15-20 deg, or a low front webcam + a floor/not-floor model (owner has a
  Logitech webcam), or learned stereo (Isaac ROS ESS; not in the image).
- footprint_clear (global) clears 2 cm past the now 4 cm padding: the
  planner does not see anything within ~6 cm of the rover's outline.
- After moving obstacles, restart the map layer (`./rover map`): the static
  map has no decay, so the old positions stay until seen free.
- depth_gate costs ~17% of one core (Python relay of raw frames); a C++
  relay if CPU gets tight.


## 2026-10-02 (Pi 5 brain, floor-tested with the owner)

The robot's memory is now its PHOTOS (Pi 5 `tools/photo_recall.py`, `ask_photos`): the VLM reads every logged photo, picks one and a box, and pixel_to_goal places it with THAT photo's held depth + pose -- the background object survey is off. "go near X" asks the photos first; on arrival code takes one photo and checks X is really there; the drive tools carry an errand (`then`: "...and tell me what is on it") to the arrival report. Teleop: the page re-reads the mode every 2 s and logs every switch (81caf56) -- and the Pi 5 was still running the 08-22 copy, so 9d780b1 (MANUAL cancels reach + goal_exec) was **deployed only now**.

One page to come back to. Details and measurements live in the linked
documents; this is the list.

## Done 2026-09-26 (floor-tested with the owner)

| what | result | where |
|---|---|---|
| B1: the brain moves through the Jetson's exact controller | `move_robot` turns 6/6 within 2°; `F:30,L:90,F:30` legs end 0.8 / 0.5 cm; navigation goes through `/reach` | INTELLIGENCE_PLAN.md §5 |
| B2: coordinates from the moment of the photo, on the VLM's box | one bottle located from 3 poses: all within 0.7 cm (was 65 cm) | INTELLIGENCE_PLAN.md §5 |
| B3: object memory + the checker | found a bottle 1.45 m away, arrived 1.4 cm; backed off and turned away, "go near the bottle" turned back to it, "still where I saw it", arrived 1.0 cm | INTELLIGENCE_PLAN.md §5 |
| goal_exec turn fix | retries judged while coasting + arrival-time jitter; reproduced in the simulator, fixed | commit d313f5b |
| Idle depth subscriptions dropped | Jetson aligned depth 22 → 28 Hz, stalls > 0.5 s in 45 s: 3 → 0 (one sample) | commit 38a4c52 |
| Studio stale run queue | cleared; orphaned worker processes were writing it back | memory note |
| Lingering-obstacle checker | `nav/tools/ghost_check.py` | OPERATIONS.md §5 |

## Fixed 2026-09-28 — code review of both repos (offline; NOT yet run on the rover)

Each needs one look on the floor after deploy; the "check" column says what.

| what | fix | check on the rover |
|---|---|---|
| **Object memory ids collided** (Pi 5) | the id was the sighting time in ms, and the survey stores every object of a photo with that photo's time: all ~5 shared one id, so forgetting one forgot the whole photo, and approach's "has it moved?" compared an entry with itself (also why 2 tests were flaky). Ids are now unique; old files are repaired on load | "go near X" after a survey; `/status` → `objects_remembered` |
| `reach_and_wait` could cancel its own goal (Pi 5) | set the new goal's key BEFORE cancelling the background drive, as `start_nav_to_pose` already did; the old order let the old worker send `/reach/cancel` after the new goal | "go to the chair" while a drive is running |
| Late pixel replies wiped a waiting one (Pi 5) | the reply cache dropped ALL entries at 32; now drops the oldest | — |
| `#9` again, in 8 more places | `set -e` + a probe of something that is down (`curl` 7, `grep`/`ls`/`tail` finding nothing) ended the script silently: `./rover goto/navto/drive/pass` with teleop down, `./rover camera` emitter retry, `./rover view`, `./rover grade`, `./rover status` (no nav2 restarts yet → no health report), and the Pi 5's `fleet.sh check` when the brain/LLM/teleop was down — the moment it exists for. New `refuse_if_manual` (uses `$PI5_HOST`, not a hard-coded IP) | `./rover status` on a fresh nav2; `fleet.sh check` with the brain stopped |
| `fleet.sh check` said "LLM down" when a token is set | sends `LANGROBO_API_TOKEN` from `.env`; a 401 is its own FAIL | — |
| Depth gap + TF lag dropped the photo (Jetson) | pixel_to_goal now also waits for the photo's camera pose when TF lags the stamp (both come from the same CPU load), then the still-camera rule of c4a5ee5 | `grep 'after a depth gap' /tmp/pixel_to_goal.log` |
| A gyro stall silenced `/fusion/status` too (Jetson, #2) | status keeps coming from the LiDAR callback with `gyro_alive: false`; **goal_exec refuses to move on it** ("gyro stalled: the pose is frozen") — it used to refuse only because status went silent; `health.py` says so | `./rover status` during the next stall: pose ✗ "the gyro has stopped" |

From the floor-test record (TODO / commit history; the robot's own logs were not reachable):

| what | fix | check on the rover |
|---|---|---|
| **The photo survey used a slot the documented server does not have** (Pi 5) | every doc said `--parallel 3` (slots 0-2); the survey pins slot 3, so on such a server each survey call failed, counted only as an error, and object memory stayed empty. **2026-09-29:** slot 3 is the vision-TOOL slot for every one-shot photo prompt (search views, locate, survey) -- `_vlm_locate` used to run on local_agent's slot 1 and overwrite the vision conversation's cached photos up to 8 times per search; on a smaller server the survey is off rather than evicting an agent; docs and `fleet.sh check` say `--parallel 4 --swa-full` | Pi 5 boot log: "vision-tool slot 3"; `/status` → `photo_survey.enabled` true, `errors` 0 |
| **MANUAL flipped mid-move did not stop the brain** (Pi 5; 2026-09-27 a "look around" turn went ~120° across a MANUAL→AUTO flip) | the switch was checked only when a tool started; a scan/search kept turning against teleop's zeros and a reach retried for minutes. agent_node now watches the switch (2 Hz) and on the edge into MANUAL cancels the drive and interrupts the tool, as a new utterance does | "look around", flip MANUAL after the first turn: it stops and says so |

Second review, 2026-09-29:

| what | fix | check on the rover |
|---|---|---|
| **Any Telegram member could drive the robot** (Pi 5, security) | `CAP_MOVE` was defined and never checked; family and guests could send it anywhere. Every motion tool now refuses a sender without it; "stop" stays open to all. Tool schemas unchanged (the KV cache is untouched) | from a family account: "go forward" is refused, "stop" works |
| **MANUAL did not cancel reach or goal_exec** (teleop) | it cancelled nav2 goals only; goal_exec kept commanding against teleop's zeros (the rover jerks) and reach retried for minutes. MANUAL now also publishes `/reach/cancel` and `/goal_exec/cancel`. **Redeploy:** copy `teleop/teleop_web.py` to `~/langrobo_teleop/` on the Pi 5, then `pkill -f teleop_web.py` (teleop/README.md) | `./rover goto 0.5 0` then flip MANUAL: stops at once **Deployed 2026-10-02** -- it had never reached the Pi 5; verified: teleop publishes /reach/cancel and /goal_exec/cancel. |
| Saved places lost on a power cut mid-save (Pi 5) | `locations.json` is written atomically | — |

Checked and fine: the ESP32's 500 ms /cmd_vel watchdog; goal_exec and gap-pass
simulator suites (both SUITE PASS).

New: `GET :8090/status` on the Pi 5 carries `photo_survey` (photos, objects,
errors, queue) and `objects_remembered`; `fleet.sh check` prints them.

## Open — most damaging first

| # | issue | evidence | next step |
|---|---|---|---|
| 1 | **The Jetson is CPU-bound, and the camera pays for it** | every core 76-88%; the D555 driver logs "callback took too long"; depth stopped for up to 9 s (in the frames' own stamps); `/odom` stamped 50 ms apart arrived 0.6-441 ms apart | a longer measurement, then the heavy Python nodes: fusion2 ~40%, lidar_odom ~38%, gyro ~29%, goal_exec / reach ~27% idle (likely TF listeners at 66 Hz), pixel_to_goal ~25%, image_bridge ~21% **2026-10-02:** idle py-spy showed the Python nodes spending 77-86% of their time in rclpy's stock executor; EventsExecutor cut pixel_to_goal 24.7->11.0%, goal_exec 26.4->8.1%, image_bridge 21.1->17.5%, gyro 28.7->15.7%, reach 24.3->8.4% (each floor-tested); Jetson idle 27.0->37.8%. **fusion2 + lidar_odom are changed but load only at the next ./rover up: grade them then** (turns within 2 deg, F:30 ending ~1 cm, /fusion/status healthy; ROVER_EXECUTOR=single reverts). Also: nvpmodel is 15W (CPU 1.5 of 1.73 GHz) -- a higher mode is the owner's call (power supply). |
| 2 | **The gyro rides the camera's link** (LOCALIZATION_GAPS G12) | the same link stalled for 9 s; fusion2 publishes the pose from the gyro callback, so a camera stall freezes the pose; since 2026-09-28 the status says so (`gyro_alive: false`) and goal_exec refuses | an IMU on the ESP32 or the Jetson; or fusion2 predicting on wheels + LiDAR while the gyro is out (an estimator change: grade it offline on a recording with a gyro gap first) |
| 3 | **The VLM is slow and loose** | Gemma 4 12B on the Mac: ~9 tok/s writing; y off by up to 45 px (boxes + pixel_to_goal's padded slab work around it); sensitive to wording ("spray can" missed where "air freshener spray can" was found) and misses flat things (a keyboard). Photo questions now ~5 s warm (photos cached on slot 3). A false sighting seen once (a toy car taken for something by a backpack) -- caught by the Pi 5 arrival check | the Mac: `--swa-full` + speculative decoding (needs ssh to the Mac); a better model later |
| 4 | ~~The checker's "bottle gone" path is only unit-tested~~ **superseded 2026-10-02** | the photo-based approach + the arrival check: floor-tested "it has moved about 0.6 m", "can't see the toy car in front of me" (a wrong sighting), and a full search for an absent object | -- |
| 5 | ~~Obstacles linger in the RViz costmap~~ **fixed 2026-10-04 by `ghost_clear`** (0efdf58) | reproduced at last (S10): people's legs closed a doorway and boxed the rover in. Now a camera mark the LiDAR also saw, and later sees through, is erased; low things stay (floor-tested) | what remains is a LiDAR-layer mark in the SHADOW of something nearer (no beam reaches it): `ghost_check.py` + `ghost_watch.py` (OPERATIONS.md §5) |
| 6 | Turns land slightly short; slides are large | all within 2° but ~1.3° short; a 180° turn slid 34 cm | tighten the tolerance once the coast is modelled; the slide is the pivot, which moves with the battery |
| 7 | ~~Object memory~~ **replaced 2026-10-02 by the photo log** | the Pi 5 no longer keeps "object at x,y" (owner's call); photos are asked directly, 24 kept = SNAPSHOTS here | pixel_to_goal's 24 held snapshots are now the memory's depth: keep SNAPSHOTS >= the Pi 5's photos.MAX_PHOTOS |
| 8 | Studio and the Telegram brain run the same graph | both can drive; a restart that kills only the parent leaves orphaned workers. **Since 2026-10-04 Studio's own drives report back into its thread** (Pi 5 a362e8a) | one brain at a time for DRIVING; restart kills the whole process tree. (Studio takes no voice/Telegram input — only agent_node polls — so it cannot steal a request.) Pi 5 skills are now `/robot-start` and `/robot-stop` |
| 9 | ~~`./rover up` exited 7 right after starting Studio~~ **fixed 2026-09-27** | curl's exit 7 (Studio not listening yet) inside a `$(...)` under `set -e` ended the script; two sibling checks had the same trap | `|| true` on all three; the laptop RViz step runs again |
| 10 | Seen once, not reproduced | a captured frame PIL could not open; a Pi 5 ssh drop mid-run | watch |
| 11 | Localization leftovers | depth time offset unmeasured (G8); wheel ticks unstamped (G6); Pi 5 clock ahead of the Jetson (G9) | LOCALIZATION_GAPS.md |
| 12 | Power system | the turn slide depends on the battery; charge before motion tests | ROVER_BUILD_PLAN.md §4.5 |

## Ahead in the plan

| step | what | INTELLIGENCE_PLAN.md |
|---|---|---|
| B4 | fast eyes: a detector on the GPU (TensorRT), feeding object memory. **TensorRT part built 2026-10-21** (branch `detector-trt`, live check next); the closed loop on top: CLOSED_LOOP_PLAN.md | §4 |
| B5 | smart search: overlapping exact turns, one VLM call lists everything | §4 |
| B6 | learning loop: episode log, weekly detector fine-tune on the owner's own objects | §1.4, §4 |

## Suggested order

0. Deploy both repos and walk the "check on the rover" column of the
   2026-09-28 table (≈10 minutes).
1. #4 — two minutes at the rover.
2. #1 + #2 together — CPU load and the camera-borne gyro are behind most of
   the flakiness, and B4 needs a healthy Jetson.
3. B4, then B5.

## Housekeeping

- The Pi 5 sudo password was typed into a chat session on 2026-09-26: change it.
- 2026-10-03 tidy of all repos and machines (SYSTEM_OVERVIEW.md §5, C1–C13): done. The
  leftover hand copy of the twin's Jetson files was deleted 2026-10-18.

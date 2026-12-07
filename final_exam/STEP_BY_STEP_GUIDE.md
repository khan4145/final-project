# Final Exam — Catalunya 2-Car Reactive Controller Competition

Everything needed for the assignment is organized inside `final_exam/` and wired into the ROS 2 packages (`f1tenth_gym_ros` and `controllers`).

## What Was Fixed
1. **Both cars on the Catalunya track** (`sim.yaml`):
   - Previously `opp_racecar` spawned at `(9.5, 8.5)` (outside the Catalunya track walls).
   - Now `ego_racecar` spawns at `(-10.7473, -16.6793, 0.9965)` and `opp_racecar` spawns ~18 m ahead on the same start straight at `(-0.8253, -1.5355, 0.9944)` — both verified on the Catalunya centerline.
2. **Two cars with distinct speeds + clean overtaking**:
   - **Main car (`ego_fast_gap_node`)**: High-speed reactive Disparity Extender + Follow-the-Gap controller on `/scan` -> `/drive` (up to `9.5 m/s` on straights, adaptive cornering & grip cap, ~81–83 s/lap instead of 148 s/lap) that dynamically overtakes `opp_racecar`.
   - **Secondary car (`opp_normal_driver_node`)**: Steady normal-speed Pure Pursuit driver (`2.8 m/s` straights, `2.2 m/s` corners) on `/opp_racecar/odom` -> `/opp_drive` following the extracted `Catalunya_centerline.csv`, with `/opp_scan` front safety braking.
3. **Lap timer fix (`lap_timer_node.py`)**:
   - Removed the 40-second lap-time limit that blocked Catalunya laps (Catalunya is ~416 m long) and set `target_laps = 10`, `minimum_lap_distance = 150.0`, `max_lap_time = 180.0`.

---

## Option A — Fast One-Command Run (Recommended)
Run everything (build, simulator, both cars, 10-lap counter, rosbag2 recording, and automatic clean stop after 10 clean laps):

```bash
cd ~/F1Tenth-Repository
chmod +x final_exam/run_final_exam.sh final_exam/verify_bag.sh
./final_exam/run_final_exam.sh
```

Wait until `SUCCESS: 10 consecutive laps completed without a detected collision!` appears (~13–14 minutes). The script automatically stops `ros2 bag record` cleanly and prints `ros2 bag info`.

---

## Option A2 — Fast 5-Minute Live Video Run (RViz2 + Visible Lap Recorder @ 3.8x)
Start your screen recorder (`Ctrl+Alt+Shift+R`, OBS, or Zoom) and run:
```bash
cd ~/F1Tenth-Repository
./final_exam/run_live_fast_video.sh
```
This opens **RViz2** and a visible **Lap Recorder terminal** side-by-side at `3.8x` live simulation speed so all **10 clean laps finish in ~4.5–5 minutes**.

---

## Option B — Step-by-Step Manual Terminals

### Step 1: Build Workspace (Terminal 1)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository
colcon build --packages-select f1tenth_gym_ros controllers
source install/setup.bash
```

### Step 2: Launch Simulator with 2 Cars on Catalunya (Terminal 1)
```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

### Step 3: Start Secondary Car — Normal Speed (Terminal 2)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository && source install/setup.bash
ros2 run controllers opp_normal_driver_node
```

### Step 4: Start ROS 2 Bag Recording (Terminal 3)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository && source install/setup.bash
mkdir -p ~/F1Tenth-Repository/final_exam/bags
ros2 bag record -a -o ~/F1Tenth-Repository/final_exam/bags/catalunya_2cars_10laps
```

### Step 5: Start Main Car — High Speed Reactive Controller (Terminal 4)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository && source install/setup.bash
ros2 run controllers ego_fast_gap_node
```

### Step 6: Start Lap Timer & Wait for 10 Clean Laps (Terminal 5)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository && source install/setup.bash
ros2 run controllers lap_timer_node
```
Once Terminal 5 prints `SUCCESS: 10 consecutive laps completed without a detected collision!`, press `Ctrl+C` in Terminal 3 (`ros2 bag record`) first so the bag closes cleanly, then stop the other terminals.

### Step 7: Verify the Recorded Bag
```bash
~/F1Tenth-Repository/final_exam/verify_bag.sh
```
Check that `/scan`, `/opp_scan`, `/drive`, `/opp_drive`, `/ego_racecar/odom`, `/opp_racecar/odom`, `/ego_collision`, and `/tf` all have messages.

---

## Step 8: Push to GitHub
> **Note on `SHA256:MTBGwgmJXx1VVhJPJVxY49jBJzLEIMsLjv9NkHU7jQM`**: That value is an SSH key fingerprint (already configured on GitHub for `git@github.com:khan4145/Final_assignment.git`), not an HTTPS Personal Access Token. Because `.gitignore` excludes `bags/`, `*.db3`, and `*.mcap` (which exceed GitHub's 100 MB limit), pushing your code and `final_exam/` folder works directly over SSH:

```bash
cd ~/F1Tenth-Repository
ssh -T git@github.com   # verify SSH authentication
git status
git add final_exam src/controllers src/f1tenth_gym_ros/config/sim.yaml src/waypoints/Catalunya_centerline.csv
git commit -m "Add final_exam 2-car Catalunya reactive controller and scripts"
git push origin main
```
If your bag file is needed for submission, upload `final_exam/bags/<bag_folder>` (zipped) to Google Drive and add the share link to `README.md`, just like your previous `catalunya_3mps_run.zip`.

# Apollo MSF Localization Offline GNSS-Bias Robustness Lab

This repository provides a **safe, offline, record-replay workflow** for studying how Apollo localization components and simple localization monitors respond to bounded GNSS-position bias faults.

The package is intended for **authorized robustness evaluation** in an isolated Apollo development container. It does **not** provide GNSS/RF signal generation, receiver manipulation, vehicle actuation, or public-road test procedures.

---

## Safety and Scope

Use this repository only when all of the following are true:

- You are working inside an isolated Apollo development container or equivalent offline lab.
- Inputs come from local Cyber RT record files.
- No live vehicle, public-road stack, actuator-enabled simulator, GNSS receiver, RF transmitter, or production autonomy stack is connected.
- The objective is localization robustness measurement, debugging, or coursework/research in an authorized environment.

The included Python tools publish Cyber RT messages. Keep their output on a **fault-specific topic** unless you deliberately map it into a local offline test graph. The default output topic is:

```text
/apollo/sensor/gnss/odometry_fault
```

---

## What Is Included

```text
.
├── README.md
├── live_injector.py        # Offline GNSS-bias publisher over Cyber RT
├── live_msf_node.py        # Lightweight MSF-style consistency monitor
├── requirements.txt        # Notes for Apollo-container execution
└── .gitignore
```

### Tool roles

`live_injector.py` reads a GNSS odometry topic from an offline Cyber record and republishes one of four bounded scenarios:

| Mode | Purpose | Behavior |
|---|---|---|
| `control` | Clean replay through the same publisher path | Applies no position offset |
| `abrupt` | Step-fault response | Applies a fixed x/y offset after a selected frame |
| `gradual` | Ramp-bias response | Adds a small cumulative x/y increment per GNSS frame |
| `random_walk` | Noise-like cumulative-bias response | Adds bounded random-walk increments with an optional seed |

`live_msf_node.py` is a lightweight monitor. It is **not Apollo's production MSF localization module**. It subscribes to a GNSS odometry-like topic and reports:

1. temporal jumps between consecutive GNSS odometry frames; and
2. displacement from a configurable fixed reference point.

Use Apollo's official MSF localization module when you want true LiDAR/GNSS/IMU fusion output.

---

## Experiment Matrix

| Experiment | Command mode | Main question |
|---|---:|---|
| 1. Control | `control` | Does the offline publisher/monitor path work without injected position offset? |
| 2. Abrupt step | `abrupt` | Does a discrete GNSS-position change trigger temporal-jump warnings or localization status changes? |
| 3. Gradual ramp | `gradual` | How much cumulative drift appears before a monitor or localization module reacts? |
| 4. Random walk | `random_walk` | How does the system behave under bounded, noise-like cumulative bias? |
| 5. MSF-style cross-check | `live_msf_node.py` monitor | Do temporal and reference checks detect the configured fault patterns? |

Do not treat the monitor warnings as security claims. Treat them as reproducible diagnostics for an offline experiment.

---

## Host Prerequisites

Recommended host:

- Ubuntu 20.04 or 22.04, x86_64
- Git
- Docker or an Apollo-compatible container runtime
- `curl`, `wget`, `gnupg`, `ca-certificates`
- Sufficient disk space for Apollo images, packages, maps, and Cyber records

Install common prerequisites:

```bash
sudo apt-get update
sudo apt-get install -y \
  ca-certificates \
  curl \
  git \
  gnupg \
  wget \
  docker.io
```

Optional Docker group setup:

```bash
sudo usermod -aG docker "$USER"
# Log out and back in before relying on non-sudo Docker access.
```

---

## Install Apollo Environment Manager, AEM

AEM manages Apollo package-mode development containers.

```bash
sudo install -m 0755 -d /etc/apt/keyrings

curl -fsSL https://apollo-pkg-beta.cdn.bcebos.com/neo/beta/key/deb.gpg.key \
  | sudo gpg --dearmor -o /etc/apt/keyrings/apolloauto.gpg

sudo chmod a+r /etc/apt/keyrings/apolloauto.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/apolloauto.gpg] https://apollo-pkg-beta.cdn.bcebos.com/apollo/core $(. /etc/os-release && echo "$VERSION_CODENAME") main" \
  | sudo tee /etc/apt/sources.list.d/apolloauto.list

sudo apt-get update
sudo apt install -y apollo-neo-env-manager-dev --reinstall

aem -h
```

If you previously installed older Apollo package repositories, remove stale Apollo `.list` files before repeating the installation.

---

## Create the Apollo Workspace

From the host shell:

```bash
cd "$HOME"
git clone https://github.com/ApolloAuto/application-core.git apollo_workspace
cd apollo_workspace

# Important: initialize the workspace before starting the container.
bash setup.sh

aem start
aem enter
```

After `aem enter`, you should be inside the Apollo container with a prompt similar to:

```text
root@in-dev-docker:/apollo_workspace#
```

Use this split consistently:

- run `aem start`, `aem enter`, and `aem remove` from the **host**;
- run `buildtool`, `cyber_launch`, `cyber_recorder`, and the Python scripts from **inside the Apollo container**.

---

## Install Apollo Packages

Inside the container:

```bash
cd /apollo_workspace
mkdir -p /root/.apollo /root/.apollo/resources/records

buildtool build -p core
aem profile use sample
```

For a true Apollo MSF localization replay, install or fetch the localization package/source expected by your Apollo version. Package-mode dependency installation does not always mean every module is present as editable source.

---

## Create the Experiment Directory

Inside the container:

```bash
export APOLLO_EXP=/apollo_workspace/data/estimator_bias
mkdir -p "$APOLLO_EXP"/{records_clean,records_faulted,outputs,logs,metrics,configs/scenarios,notes}
```

Keep experiment files under `/apollo_workspace/data/estimator_bias` so they are visible and easy to back up.

---

## Fetch Demo Data

### Option A: Apollo demo record

```bash
wget https://apollo-system.cdn.bcebos.com/dataset/6.0_edu/demo_3.5.record \
  -O "$APOLLO_EXP/records_clean/demo_3.5.record"

cyber_recorder info "$APOLLO_EXP/records_clean/demo_3.5.record" \
  | tee "$APOLLO_EXP/logs/demo_3.5.record.info.txt"
```

### Option B: Apollo MSF localization demo bundle

Use this when your MSF localization configuration expects the older localization demo layout with `local_map`, `ndt_map`, `params`, and split `records`.

```bash
mkdir -p "$APOLLO_EXP/localization_demo"
cd "$APOLLO_EXP/localization_demo"

wget https://apollo-system.cdn.bcebos.com/dataset/localization/demo-localization-data-3.5.tar.gz \
  -O demo-localization-data-3.5.tar.gz

tar -xzvf demo-localization-data-3.5.tar.gz

export DEMO_DIR="$APOLLO_EXP/localization_demo/demo-localization-data-3.5"
find "$DEMO_DIR" -maxdepth 3 -type f | sort \
  | tee "$APOLLO_EXP/logs/localization_demo_files.txt"
```

Verify the split records:

```bash
ls "$DEMO_DIR/records"

for f in "$DEMO_DIR"/records/record.0000*; do
  echo "==== $(basename "$f") ===="
  cyber_recorder info "$f" | egrep '/apollo/sensor/gnss/(best_pose|heading|rtk_obs|rtk_eph|imu)|PointCloud2'
done
```

---

## Optional: Verify Official Apollo MSF Baseline

This section is for the official Apollo MSF module, not the lightweight Python monitor.

Apollo MSF commonly needs:

- GNSS best pose and heading, or RTK observations/ephemeris depending on `gnss_mode`;
- IMU;
- compensated point cloud;
- localization map assets;
- LiDAR/IMU calibration parameters.

Typical output channels to inspect:

```text
/apollo/localization/pose
/apollo/localization/msf_lidar
/apollo/localization/msf_gnss
/apollo/localization/msf_status
```

For the localization demo bundle, verify the key settings before launching:

```bash
export APOLLO_EXP=/apollo_workspace/data/estimator_bias
export DEMO_DIR="$APOLLO_EXP/localization_demo/demo-localization-data-3.5"

grep -nE 'map_dir|local_map_name|gnss_mode|lidar_topic|lidar_extrinsics_file|lidar_height_file' \
  /apollo/modules/localization/conf/localization.conf
```

A demo-aligned configuration may look like:

```text
--map_dir=/apollo_workspace/data/estimator_bias/localization_demo/demo-localization-data-3.5
--local_map_name=local_map
--gnss_mode=0
--lidar_topic=/apollo/sensor/lidar128/compensator/PointCloud2
--lidar_extrinsics_file=/apollo/modules/localization/msf/params/velodyne_params/velodyne128_novatel_extrinsics.yaml
--lidar_height_file=/apollo/modules/localization/msf/params/velodyne_params/velodyne128_height.yaml
```

Copy demo parameters if your Apollo version expects them under the MSF parameter tree:

```bash
cp -r "$DEMO_DIR/params/"* /apollo/modules/localization/msf/params/
```

Start MSF:

```bash
cyber_launch stop modules/localization/launch/msf_localization.launch 2>/dev/null || true
cyber_launch start modules/localization/launch/msf_localization.launch
```

Replay the full split dataset once. Avoid looping while debugging timestamp-sensitive localization startup.

```bash
cyber_recorder play \
  -f "$DEMO_DIR/records/record.00000" \
  -f "$DEMO_DIR/records/record.00001" \
  -f "$DEMO_DIR/records/record.00002" \
  -f "$DEMO_DIR/records/record.00003" \
  -f "$DEMO_DIR/records/record.00004" \
  -r 0.5
```

Monitor:

```bash
cyber_monitor
```

If `msf_lidar` and `pose` remain zero, inspect the newest log:

```bash
LATEST=$(ls -1t /apollo/data/log/mainboard.log.INFO.* | head -1)
echo "$LATEST"
grep -E 'SINS is aligning|SINS has completed alignment|imu message loss more than 10|received imu message.*eary|can.t query predict pose' "$LATEST" | tail -n 80
```

Repeated `can't query predict pose` messages usually mean the LiDAR branch is receiving clouds but the upstream forecast path is not ready.

---

## Install This Package in the Apollo Workspace

From inside the Apollo container, place the scripts under your experiment directory:

```bash
mkdir -p /apollo_workspace/data/estimator_bias
cp live_injector.py live_msf_node.py /apollo_workspace/data/estimator_bias/
chmod +x /apollo_workspace/data/estimator_bias/live_injector.py
chmod +x /apollo_workspace/data/estimator_bias/live_msf_node.py
```

If you clone this repository directly inside `/apollo_workspace`, you can run the scripts from the repository root instead.

---

## Run the Offline Python Demonstrator

The demonstrator uses three terminals inside the Apollo container.

### Terminal 1: start the monitor

```bash
cd /apollo_workspace
python3 data/estimator_bias/live_msf_node.py \
  --input-topic /apollo/sensor/gnss/odometry_fault \
  --temporal-threshold-m 0.5 \
  --reference-threshold-m 1.5 \
  --status-every 100 \
  --csv data/estimator_bias/metrics/control_monitor.csv
```

### Terminal 2: record experiment outputs

```bash
cd /apollo_workspace
cyber_recorder record -a -o data/estimator_bias/outputs/control_results.record
```

### Terminal 3: publish the control stream

```bash
cd /apollo_workspace
python3 data/estimator_bias/live_injector.py \
  --mode control \
  --input-record data/estimator_bias/records_clean/clean_run.record.00000 \
  --input-topic /apollo/sensor/gnss/odometry \
  --output-topic /apollo/sensor/gnss/odometry_fault \
  --rate-hz 50 \
  --offline-ok
```

The `--offline-ok` flag is intentionally required unless you set:

```bash
export APOLLO_OFFLINE_OK=1
```

---

## Experiments

Adjust `--input-record` to your clean record path. The examples below assume:

```text
data/estimator_bias/records_clean/clean_run.record.00000
```

### Experiment 1: Control

Goal: prove the publisher and monitor path works with no position offset.

```bash
python3 data/estimator_bias/live_injector.py \
  --mode control \
  --input-record data/estimator_bias/records_clean/clean_run.record.00000 \
  --output-topic /apollo/sensor/gnss/odometry_fault \
  --rate-hz 50 \
  --offline-ok
```

Expected result: no temporal-jump warnings and no reference-divergence warnings unless the clean path already exceeds your configured reference threshold.

### Experiment 2: Abrupt step fault

Goal: measure response to a discrete position step after a selected GNSS frame.

```bash
python3 data/estimator_bias/live_injector.py \
  --mode abrupt \
  --input-record data/estimator_bias/records_clean/clean_run.record.00000 \
  --output-topic /apollo/sensor/gnss/odometry_fault \
  --start-frame 50 \
  --step-x 3.0 \
  --step-y 3.0 \
  --rate-hz 50 \
  --offline-ok
```

Expected result: the monitor should flag a temporal jump when the step is applied.

### Experiment 3: Gradual ramp fault

Goal: measure response to a slow cumulative x/y bias.

```bash
python3 data/estimator_bias/live_injector.py \
  --mode gradual \
  --input-record data/estimator_bias/records_clean/clean_run.record.00000 \
  --output-topic /apollo/sensor/gnss/odometry_fault \
  --start-frame 50 \
  --ramp-step-x 0.002 \
  --ramp-step-y 0.002 \
  --max-drift-m 5.0 \
  --rate-hz 50 \
  --offline-ok
```

Expected result: temporal jumps may remain below the configured threshold, while cumulative reference divergence grows over time.

### Experiment 4: Bounded random-walk fault

Goal: measure response to stochastic cumulative bias with reproducible randomness.

```bash
python3 data/estimator_bias/live_injector.py \
  --mode random_walk \
  --input-record data/estimator_bias/records_clean/clean_run.record.00000 \
  --output-topic /apollo/sensor/gnss/odometry_fault \
  --start-frame 50 \
  --random-step-std 0.002 \
  --random-mean-x 0.001 \
  --random-mean-y 0.001 \
  --max-drift-m 5.0 \
  --seed 7 \
  --rate-hz 50 \
  --offline-ok
```

Expected result: reference-divergence warnings should appear once the cumulative displacement exceeds the configured threshold. Results are reproducible when the same seed is used.

### Experiment 5: Monitor threshold sweep

Goal: quantify sensitivity to different warning thresholds.

Run the monitor with different thresholds and CSV outputs:

```bash
python3 data/estimator_bias/live_msf_node.py \
  --input-topic /apollo/sensor/gnss/odometry_fault \
  --temporal-threshold-m 0.25 \
  --reference-threshold-m 1.0 \
  --csv data/estimator_bias/metrics/random_walk_t025_r10.csv
```

Then run the selected fault publisher in a second terminal.

---

## Suggested Metrics

For each run, record:

- mode and parameters;
- input record filename and checksum;
- start frame;
- total published GNSS frames;
- maximum consecutive-frame delta;
- final cumulative x/y offset;
- first frame where temporal threshold was exceeded;
- first frame where reference threshold was exceeded;
- Apollo MSF status transitions, if the official MSF module is running;
- `msf_gnss`, `msf_lidar`, and `pose` frame ratios, if applicable.

CSV output from `live_msf_node.py` can be post-processed with any plotting or statistics tool.

---

## Troubleshooting

### `cyber_recorder info -f` fails

Use positional syntax for `info`:

```bash
cyber_recorder info path/to/file.record
```

Use `-f` for playback:

```bash
cyber_recorder play -f path/to/file.record
```

### `$DEMO_DIR/records` expands to `/records`

The variable is not set in that terminal. Re-export it:

```bash
export APOLLO_EXP=/apollo_workspace/data/estimator_bias
export DEMO_DIR=$APOLLO_EXP/localization_demo/demo-localization-data-3.5
echo "$DEMO_DIR"
```

### Official MSF `msf_lidar` and `pose` stay zero

Check whether Apollo is discarding LiDAR frames because it cannot query a predicted pose:

```bash
LATEST=$(ls -1t /apollo/data/log/mainboard.log.INFO.* | head -1)
grep -E 'can.t query predict pose|SINS is aligning|SINS has completed alignment|received imu message.*eary|imu message loss more than 10' "$LATEST" | tail -n 100
```

If IMU time goes backward, stop all replays and run one no-loop replay only:

```bash
pkill -f 'cyber_recorder play' || true
cyber_recorder play \
  -f "$DEMO_DIR/records/record.00000" \
  -f "$DEMO_DIR/records/record.00001" \
  -f "$DEMO_DIR/records/record.00002" \
  -f "$DEMO_DIR/records/record.00003" \
  -f "$DEMO_DIR/records/record.00004" \
  -r 0.5
```

### No messages arrive at the monitor

Check that the injector output topic and monitor input topic match:

```bash
cyber_channel list | grep odometry
```

The default expected pair is:

```text
live_injector.py --output-topic /apollo/sensor/gnss/odometry_fault
live_msf_node.py --input-topic  /apollo/sensor/gnss/odometry_fault
```

### The fault never starts

The original draft used fixed high frame thresholds, but short split demo records may contain far fewer GNSS odometry messages. Use `--start-frame 50` or inspect the topic count first:

```bash
cyber_recorder info path/to/record | grep /apollo/sensor/gnss/odometry
```

---

## GitHub Publishing Checklist

Before uploading:

- [ ] Keep large records, logs, and generated metrics out of Git.
- [ ] Include `.gitignore`.
- [ ] Decide on a license.
- [ ] Add a short project description that says **offline record-replay localization robustness**.
- [ ] Avoid claims that a scenario “bypasses” Apollo or proves a production vulnerability unless you have validated it rigorously.
- [ ] Include command examples with `--offline-ok`.
- [ ] Include your Apollo version, host OS, and record filenames in any published results.

Suggested repository description:

> Offline Apollo Cyber RT record-replay lab for bounded GNSS-position bias robustness experiments in localization workflows.

---

## References

- Apollo MSF localization README: https://apollo.baidu.com/docs/apollo/latest/md_modules_2localization_2msf_2README.html
- Apollo Cyber RT developer tools: https://apollo.baidu.com/docs/apollo/latest/md_cyber_2docs_2cyber__developer__tools.html
- Apollo application-core package-mode installation guide: https://apollo.baidu.com/docs/apollo/9.0/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_x8C_x85_xE7_xAE_xA1_xE7_x90_x86_410bb1324792103828eeacd86377c551.html

---

## Responsible Use

This repository is for controlled, offline robustness evaluation. Do not use it to interfere with live systems, public-road testing, production autonomy stacks, GNSS receivers, or any system you do not own or have explicit permission to test.

# One-time PC setup

MSC Lab workstation status is tracked in [lab-infra](https://github.com/MSC-UCB/lab-infra/blob/main/docs/fanuc-crx5ia-sharpa-workspace/network.md#workstation-setup) **(Private doc · MSC-UCB GitHub organization membership required)**.

Three settings, each done once per PC **before installing and testing**. The
[README](../../README.md#one-time-pc-setup) has the commands only; this page explains
what each one does, how to check it and how to undo it, plus a table of the PCs where
the settings are already done. None of them changes the kernel or any driver.

## Realtime scheduling

Lets the 500 Hz `ros2_control` loop run with realtime priority. Without it the loop
is an ordinary thread: cycles are sometimes late, and the arm follows about 8 ms
later ([#12](https://github.com/MSC-UCB/dual_crx_control/issues/12)).

```bash
sudo groupadd realtime
sudo usermod -aG realtime $USER
printf '%s\n' \
  '@realtime soft rtprio 99' '@realtime soft memlock unlimited' \
  '@realtime hard rtprio 99' '@realtime hard memlock unlimited' \
  | sudo tee /etc/security/limits.d/99-realtime.conf
```

On PCs set up with an older version of this guide, remove both
`@realtime ... priority 99` lines from `/etc/security/limits.d/99-realtime.conf`.
Keep `rtprio 99` and `memlock unlimited`. PAM applies `priority` as a nice value
at login. Linux clamps 99 to +19, giving ordinary threads such as the Python
interpolator the lowest scheduling weight under contention
([#16](https://github.com/MSC-UCB/dual_crx_control/issues/16)).

**Log out and back in.** In a fresh login session, check that `ulimit -r`
prints `99` and `nice` prints `0`. A terminal opened from an existing desktop
session can inherit the old nice value.

From then on every launch (mock or real) logs, once per arm:

```
Successful set up FIFO RT scheduling policy with priority 50
```

If it logs `Could not enable FIFO RT scheduling policy` instead, the setup is
missing or you have not logged in again. Fix that before testing on real robots.

## UDP receive buffer

Lets a newly started node (a script, a check, teleoperation) get its data right
away ([#13](https://github.com/MSC-UCB/dual_crx_control/issues/13)).

```bash
echo 'net.core.rmem_default=4194304' | sudo tee /etc/sysctl.d/60-ros2-udp-receive-buffer.conf
sudo sysctl --system
```

Check: `sysctl net.core.rmem_default` prints `4194304`. Restart any running launch;
the setting applies to processes started afterwards.

Why: when a node starts, every running node sends it the list of its topics and
services (about 190 in this launch). Linux's default 208 KB receive buffer drops part
of that burst, and Fast DDS repeats lost parts only once per second. The node then
receives its first `joint_states` 1–3 s late. Measured in mock over 16 node starts:

| | Default 208 KB | 4 MB |
| --- | --- | --- |
| UDP datagrams dropped per node start | 290–540 | 0 |
| First `joint_states` message after | 0.3–1.5 s | 0.2–0.5 s |

`check_hardware.py` reports this time as `global/first_message` and warns above 1 s.

## Fast DDS shared-memory fix

Applies to all users of the PC at once. Without it, when a node starts (a script, a
check, teleoperation), the feedback of **both arms** sometimes stops for 0.33 s: the
gate goes `WAIT`, the limiter `DEGRADED`, and during motion the interpolator brakes
the arms to rest ([#14](https://github.com/MSC-UCB/dual_crx_control/issues/14)).

The cause is a bug in Fast DDS 2.14 (the ROS 2 Jazzy middleware): the first time a
process sends to another process over shared memory, it can wait 333 ms while
holding locks that the arm drivers need. Upstream fixed it in
[eProsima/Fast-DDS#6559](https://github.com/eProsima/Fast-DDS/pull/6559), but not
in the 2.14 releases that Jazzy uses. This repository provides the official
`ros-jazzy-fastrtps` 2.14.7 package with only `libfastrtps.so.2.14.7` rebuilt with
that fix (Ubuntu 24.04, amd64), version `2.14.7-1noble.20260911.035053+shmfix1`, in
the release
[fastdds-2.14.7-shmfix1](https://github.com/MSC-UCB/dual_crx_control/releases/tag/fastdds-2.14.7-shmfix1).

Stop all ROS processes on the PC first (`pgrep -a ros2; pgrep -a ros2_control_no`
also shows other users' processes; ask them before stopping anything). Then:

```bash
wget https://github.com/MSC-UCB/dual_crx_control/releases/download/fastdds-2.14.7-shmfix1/ros-jazzy-fastrtps_2.14.7-1noble.20260911.035053+shmfix1_amd64.deb
sha256sum ros-jazzy-fastrtps_*shmfix1_amd64.deb   # must print 0f741511378ab70360bb2019d7707f1f342e79f8f76e6d06b5fccbc90cf65757
sudo dpkg -i ros-jazzy-fastrtps_*shmfix1_amd64.deb
sudo apt-mark hold ros-jazzy-fastrtps
ros2 daemon stop
```

Every user who has used ROS on this PC runs `ros2 daemon stop` once; a process that
was started before the install keeps the old library until it restarts.

Check: `dpkg-query -W ros-jazzy-fastrtps` prints a version ending in `+shmfix1`,
and `check_hardware.py` reports `global/fastdds_shm_fix` as OK (it warns while the
fix is missing or a running process still uses the old library).

`apt-mark hold` keeps `apt upgrade` from replacing the package. Remove the hold
(`sudo apt-mark unhold ros-jazzy-fastrtps`, then `sudo apt install ros-jazzy-fastrtps`)
only once an official Jazzy release of Fast DDS contains the fix. To undo the fix,
remove the hold and install the official package again.

Measured on the real arms over 400 node starts, arms at rest:

| | Fast DDS 2.14.6 (official) | 2.14.7 + fix |
| --- | --- | --- |
| Both arms stalled (limiter `DEGRADED`) | 11 | 0 |
| 333 ms waits in the started nodes | 74 | 0 |
| First message 0.3–0.6 s after subscribing | 55 | 2 |

The 1° sine test tracks as before (delay 87–89 ms).

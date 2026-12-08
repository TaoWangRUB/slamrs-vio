# live-vio Specification (delta)

## ADDED Requirements

### Requirement: The live result is the replay's result

The VIO SHALL accept camera frames and IMU samples as they are produced and SHALL process
them with the same preparation and in the same order as the replay of a recorded log, so that
for the framesets it tracks its poses are those the replay computes from the same data.

#### Scenario: A log fed without loss reproduces the replay

- **WHEN** a recorded log is fed to the live VIO with every frameset delivered and tracked,
  and the VIO is told to start as the replay does
- **THEN** the pose of every tracked frameset agrees with the replay's in every pose column

#### Scenario: Arrival order does not reach the trajectory

- **WHEN** the same data arrives with the IMU earlier or later relative to the frames
- **THEN** the same framesets are tracked and their poses are unchanged

#### Scenario: The producer's pixels are the replay's pixels

- **WHEN** a frame is downscaled by the producer before it is sent
- **THEN** it is bit-identical to the frame the replay derives from the full-size log

### Requirement: A tracker that falls behind drops framesets and accounts for them

When framesets arrive faster than they are tracked, the VIO SHALL track the newest frameset
its IMU data covers, SHALL drop older ones, and SHALL report how many framesets were dropped
and for which cause.

#### Scenario: The newest frameset is tracked

- **WHEN** several framesets arrive while one is being tracked
- **THEN** the next one tracked is the newest that the IMU samples already cover, and the others
  are counted as dropped behind

#### Scenario: Late IMU data does not starve the tracker

- **WHEN** IMU samples reach the VIO later than the frames they belong to
- **THEN** a frameset waits for its samples instead of being replaced, and framesets keep being
  tracked

#### Scenario: Causes are told apart

- **WHEN** a run ends
- **THEN** its summary states separately the framesets dropped because the tracker was busy,
  because the IMU stream had a hole, because no IMU data arrived, because a camera's frame was
  missing, and the messages the producers could not deliver

### Requirement: Producers never wait for the VIO

The capture and IMU producers SHALL hand their data over without waiting on the VIO. A VIO
that is slow, restarting or absent SHALL cost data on the link, counted by the producer, and
SHALL NOT delay capture or sampling.

#### Scenario: The VIO is absent

- **WHEN** a producer runs with no VIO listening
- **THEN** it keeps capturing at its rate, keeps only a bounded amount of recent data, and
  connects when a VIO appears

#### Scenario: The VIO restarts

- **WHEN** the VIO process is stopped and started again while the producers run
- **THEN** the producers reconnect on their own and the VIO starts a new run from the data that
  follows

### Requirement: The VIO starts from a rig at rest, when it moves

The VIO SHALL start on a frameset that follows an interval in which the rig was at rest, SHALL
derive its gyro bias, its gravity and its start attitude from that whole interval, and SHALL
NOT start on a frameset that follows motion. While the rig lies motionless it SHALL wait, and
SHALL start on the last frameset before the rig moves, unless it is told to start at once.

#### Scenario: The rig moves before the first frameset

- **WHEN** the IMU samples of the interval before a frameset vary more than the configured limits
- **THEN** the VIO says so, does not track that frameset, and starts on the first one that
  follows an interval at rest

#### Scenario: A rig that lies still is waited for

- **WHEN** the rig lies motionless while framesets arrive, and is moved later
- **THEN** the VIO tracks nothing until then, reports that it waits for the rig to move, and
  its first pose is that of the last frameset before the rig moved

#### Scenario: A rig held in a hand starts at once

- **WHEN** the rig is at rest without lying motionless
- **THEN** the VIO starts on the first frameset that follows the interval at rest

#### Scenario: The start does not depend on one sample

- **WHEN** the same recorded start is fed with one accelerometer sample at the first frameset
  altered
- **THEN** the trajectory is unchanged

#### Scenario: The first frameset costs what the others cost

- **WHEN** the first frameset arrives at a VIO that has been running for a few seconds
- **THEN** its pose is as old as those of the framesets after it, and the frameset after it is
  tracked too

### Requirement: Poses are available as they are computed

The VIO SHALL deliver the pose of every tracked frameset to other processes when it is
computed, together with how old it is and how many framesets were skipped before it, and SHALL
write the same poses in the replay's file format.

#### Scenario: A subscriber joins a running VIO

- **WHEN** a process subscribes while the VIO is tracking
- **THEN** it receives one pose per tracked frameset from then on, each with its stamp, status,
  age and the number of framesets skipped since the previous pose

#### Scenario: A slow subscriber does not slow the VIO

- **WHEN** a subscriber does not read its poses
- **THEN** tracking continues at its rate and that subscriber misses poses

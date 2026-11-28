[![](https://jitpack.io/v/bouyio/Cyan-FTC.svg)](https://jitpack.io/#bouyio/Cyan-FTC)

# Cyan-FTC

*A lightweight motion-planning library for **FIRST Tech Challenge** teams.*

<div align="center">

[Getting Started](#-getting-started) •
[Features](#-features) •
[Installation](#-installation) •
[Usage Examples](#-usage-examples) •
[FAQ](#-faq) •
[Contributing](#-contributing) •
[License](#-license)

</div>

---

## Overview
Cyan-FTC is a community-driven project **independent of any single FTC team**.  
Its mission is to make advanced autonomous movement *approachable* for rookie teams while still being *powerful* enough for veterans.

> **Using Cyan-FTC at the Greek FTC Championship?**  
> Come say hi—I’d love to hear about your experience and help with any issues.

---

# Features
| Category | Highlights |
| -------- | ---------- |
| **Localization** | Plug-and-play odometry (`GyroTankOdometry`, `TankKinematics`) or bring your own by implementing `PositionProvider`. |
| **Path Following** | Pure Pursuit with configurable look-ahead, distance tolerance, and PID gains. |
| **Unit-Aware Math** | Smart `Distance`, `Vector`, and `Point` classes—convert seamlessly between *in*, *cm*, *m*, *ticks*, etc. |
| **Modularity First** | Works with tank, 2-wheel, 3-wheel, and (soon™) mecanum drivetrains. |
| **Rookie Friendly** | Clean API, extensive Javadoc, and annotated examples. |

---

## Installation

### Prerequisites
- Java Development Kit (JDK 8+ recommended)  
- Android-compatible IDE (Android Studio, IntelliJ, VS Code, etc.)  
- Official **FTC SDK**: [github.com/FIRST-Tech-Challenge/FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController)

### Step-by-Step

1. **Add JitPack to your root `build.dependencies.gradle`:**
   ```gradle
   repositories {
       // …other repositories…
       maven { url "https://jitpack.io" }
   }
   ```

2. **Add Cyan-FTC to `TeamCode/build.gradle`:**
   ```gradle
   dependencies {
       implementation "com.github.bouyio:Cyan-FTC:1.5.1"
   }
   ```

3. **Sync Gradle & build.** Done! 🎉

---

## Getting Started

The quickest way to explore Cyan-FTC is via the `disabledSamples` package in the [quickstart repository](https://github.com/The-Cyan-Project/Cyan-Quick-Start).  
Below is a high-level tour—see [📚 Javadocs](#) (link once published) for full details.

### Localization

1. **Create a measurement provider**
   ```java
   DoubleSupplier leftEnc  = leftEncoder::getCurrentPosition;
   DoubleSupplier rightEnc = rightEncoder::getCurrentPosition;
   DoubleSupplier heading  = imu::getAngle;            // degrees (CCW +)

   double ticksPerMeter = /* 2 π r / ticksPerRev */;
   var provider = new GyroTankOdometry.MeasurementProvider(
           leftEnc, rightEnc, heading, ticksPerMeter);
   ```

2. **Initialize odometry**
   ```java
   SmartVector2 startPos = new SmartVector2(0, 0, DistanceUnit.METER);
   double startHeading  = 0;       // rad

   GyroTankOdometry odometry =
           new GyroTankOdometry(startPos, startHeading, provider);
   ```

3. **Update (automatic or manual)**
   ```java
   odometry.update();   // call in your OpMode loop if manual
   ```

<details>
<summary><strong>No IMU?</strong> Use <code>TankKinematics</code></summary>

```java
DoubleSupplier leftEnc  = leftEncoder::getCurrentPosition;
DoubleSupplier rightEnc = rightEncoder::getCurrentPosition;
double trackWidth       = 0.32;    // meters

var provider = new TankKinematics.MeasurementProvider(
        leftEnc, rightEnc, ticksPerMeter);

TankKinematics odometry =
        new TankKinematics(startPos, startHeading, trackWidth, provider);
```
</details>

### Point Following

#### Tank Drive
```java
// Reverse driving enabled and reverse side left 
var vectorInterpreter = new TankDriveVectorInterpreter(true, LEFT); 
PathFollower follower = new PathFollower(odometry, vectorInterpreter);    // default PID
Point goal = new Point(1.2, 0.8, DistanceUnit.METER);

follower.followPoint(goal);

double[] motor = follower.getCalculatedPowers();
leftMotor.setPower(motor[0]);
rightMotor.setPower(motor[1]);
```

#### Mecanum Drive
```java
var vectorInterpreter = new MecanumDriveVectorInterpreter(LEFT); // Reverse side left 
PathFollower follower = new PathFollower(odometry, vectorInterpreter);    // default PID
Point goal = new Point(1.2, 0.8, DistanceUnit.METER);

follower.followPoint(goal);

double[] motor = follower.getCalculatedPowers();
leftFrontMotor.setPower(motor[0]);
rightFrontMotor.setPower(motor[2]);
leftBackMotor.setPower(motor[1]);
rightBackMotor.setPower(motor[3]);
```

### Sequencing & Paths
- `PointSequence` for visiting waypoints in order.
- `Path` + `purePursuitSetup()` for smooth curves (Pure Pursuit).

---

## 🔄 Changes in v1.5
- Added new `Exporter` interface for log dumping in external sources
- Updated `Loggable` interface to feature exporter support
- Added exporters for telemetry and standard output.
- Added drift correction during rotation for `TwoDeadWheelOdometry` and `ThreeDeadWheelOdomtry`.
- Added new `DebuggablePositionProvider` abstract class combining `Loggable` and `PositionProvider`.

### ⚠️ Compatibility Changes in v1.5
- Made `debug` method protected in all non-legacy localization systems. Please use the new `log` method.

### 🔄 Changes in v1.5.1
- Fixed `PinPointLocalized` not accepting heading offsets.

---

## Usage Examples
Find example opModes in the `disabledSamples` package of the [quickstart repository](https://github.com/The-Cyan-Project/Cyan-Quick-Start).

---

## FAQ
| Question                              | Answer                                                                            |
|---------------------------------------|-----------------------------------------------------------------------------------|
| “When will mecanum be supported?”     | I believe we have reached a very respectable level of support                     |
| “Can I use XYZ drivetrain?”           | Of course—implement `PositionProvider` & `VectorInterpreter`.                     |
| “Is there documentation?”             | Javadoc is generated each release. Detailed guides are WIP.                       |
| “What about FtcDashboard and Panels?” | Support in the form of an external module comming soon.                           |
| More Qs?                              | Open an [issue](https://github.com/bouyio/Cyan-FTC/issues) or ping me on Discord. |

---

## Contributing
Contributions are **welcome**! Please:

- Instructions WIP 🙃 

---

## License
This project is MIT-licensed.  
See [LICENSE](https://github.com/bouyio/Cyan-FTC/blob/main/LICENSE.txt) for details.

---

## Acknowledgements
Path-following logic was inspired by Gluten Free’s excellent tutorials—watch them [here](https://www.youtube.com/watch?v=gxnZ6Q8xo-o).  

> Dedicated to Foivos, my rookie-year teammate who made autonomous ***fun***.

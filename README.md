# ChickenLib

FRC Team 217's shared robot code library, installable in any WPILib Java robot project as a **vendordep**.

| Module | Package | What it does | Needs vendordeps | Docs |
|---|---|---|---|---|
| **MPC** | `org.team217.chickenlib.mpc` | Model Predictive Control for elevators, arms, turrets, flywheels and custom systems | none | [mpc.md](docs/mpc.md) |
| **Controllers** | `org.team217.chickenlib.controller` | One interface for Xbox and PS4 controllers | none | [utilities.md](docs/utilities.md#controllers) |
| **Logging** | `org.team217.chickenlib.logging` | Tunable numbers, loop timing, logged prints | AdvantageKit | [utilities.md](docs/utilities.md#logging) |
| **Vision** | `org.team217.chickenlib.vision` | PhotonVision camera wrapper with pose estimation, vision sim, layout upload | PhotonLib, AdvantageKit | [utilities.md](docs/utilities.md#vision) |
| **Math** | `org.team217.chickenlib.math` | Mapping, tolerances, interpolation tables, 3D pose helpers | none | [utilities.md](docs/utilities.md#math) |
| **Field** | `org.team217.chickenlib.field` | Blue-to-red alliance flipping | none | [utilities.md](docs/utilities.md#field) |
| **Hardware** | `org.team217.chickenlib.hardware` | Config-with-retry for CTRE/REV devices, CANdle LEDs, battery gauge | Phoenix 6, REVLib (PWF for battery gauge) | [utilities.md](docs/utilities.md#hardware) |
| **Dashboard** | `org.team217.chickenlib.dashboard` | Elastic notifications and tab switching | none | [utilities.md](docs/utilities.md#dashboard) |
| **Auto** | `org.team217.chickenlib.auto` | PathPlanner setup, replayable pathfinding, path helpers | PathPlannerLib, AdvantageKit | [utilities.md](docs/utilities.md#auto) |

ChickenLib doesn't bundle vendor libraries. A robot project only needs a module's vendordeps if it uses that module. Moving the 2026 robot code over: [docs/migrating-2026-robot-code.md](docs/migrating-2026-robot-code.md).

More modules can be added over time as subpackages of `org.team217.chickenlib` (see [Adding a new module](#adding-a-new-module)).

---

## Contents

- [Installing in a robot project](#installing-in-a-robot-project)
- [Quick start](#quick-start)
- [One-time GitHub setup](#one-time-github-setup)
- [Releasing a new version](#releasing-a-new-version)
- [Developing ChickenLib](#developing-chickenlib)
- [Adding a new module](#adding-a-new-module)
- [Updating for a new FRC season](#updating-for-a-new-frc-season)
- [Project layout](#project-layout)

---

## Installing in a robot project

ChickenLib installs like any vendor library (CTRE, REV, PathPlanner).

**In WPILib VS Code:**
1. Press `Ctrl+Shift+P` → **WPILib: Manage Vendor Libraries** → **Install new library (online)**.
2. Paste the vendordep URL for your robot project's season (`ChickenLib-2026.json`, `ChickenLib-2027.json`, ...):
   ```
   https://<github-owner>.github.io/ChickenLib/ChickenLib-2026.json
   ```
   (Replace `<github-owner>` with the GitHub account or organization that hosts the repository, in lowercase.)
3. Build the project once **while connected to the internet**, so Gradle downloads and caches the library before you go to an event.

**To pin a specific version** (recommended during competition season), use the versioned file instead:
```
https://<github-owner>.github.io/ChickenLib/versions/ChickenLib-2026.1.1.json
```

**Manual install:** download `ChickenLib-<year>.json` from a [GitHub Release](../../releases) and put it in your robot project's `vendordeps/` folder.

ChickenLib does **not** bundle WPILib. It uses whatever WPILib version your robot project already has.

---

## Quick start

```java
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCController;
import org.team217.chickenlib.mpc.MPCModels;
import org.team217.chickenlib.mpc.wpilib.MPCMechanism;
import org.team217.chickenlib.mpc.wpilib.MPCWpilib;
import org.team217.chickenlib.mpc.wpilib.ProfileReference;

// Build an elevator MPC from SysId gains
LinearMPC.Builder builder = MPCModels.position(kV, kA, kG, 0.02)
    .horizon(25)
    .stateTolerances(0.01, 0.2)
    .inputRateTolerances(3.0)
    .stateLimits(MPCModels.POSITION, 0.0, 1.2)
    .stateLimits(MPCModels.VELOCITY, -2.0, 2.0);
MPCWpilib.addCurrentLimit(builder, MPCModels.VELOCITY, DCMotor.getKrakenX60(1), gearRatio / drumRadius, 80.0);

MPCController.Fallback fallback = (x, ref) -> new double[] {pid.calculate(x[0], ref[0]) + kG};
MPCMechanism mpc = new MPCMechanism("Elevator", builder.build(), fallback, 0.1, 3.0);

// In periodic():
double[][] reference = profile.next(goal, 0.0);
double volts = mpc.calculate(new double[] {position, velocity}, reference)[0] + kS * Math.signum(reference[1][1]);
```

Complete subsystems (elevator, arm, flywheel) are in [`src/examples`](src/examples/java/frc/robot/subsystems). The full guide is [docs/mpc.md](docs/mpc.md).

---

## One-time GitHub setup

1. **Create a public GitHub repository** named `ChickenLib` under the team's account or organization. It must be public: FRC rules require code written before kickoff to be publicly available, and GitHub Pages hosting needs it.
2. **Push this folder** to the repository's `main` branch.
3. **Allow the workflows to publish:** repository **Settings → Actions → General → Workflow permissions → Read and write permissions**.
4. **Make the first release** (see below). This creates the `gh-pages` branch.
5. **Turn on GitHub Pages:** **Settings → Pages → Build and deployment → Source: Deploy from a branch → Branch: `gh-pages` / `(root)`**.
6. After a minute, `https://<github-owner>.github.io/ChickenLib/ChickenLib-<frcYear>.json` should load in a browser. That's the install URL.

You don't need to edit `githubOwner` in `gradle.properties`: the release workflow fills in the URLs from the repository automatically. That value is only used for local test builds.

---

## Releasing a new version

1. Make sure CI is green on the season's branch (the **Actions** tab): `main` for the newest season, or a year branch like `2026` for an older one.
2. Tag the commit and push the tag. The tag starts with the season's year, matching `frcYear` in that branch's `gradle.properties`:
   ```powershell
   git tag v2026.1.2
   ```
   ```powershell
   git push origin v2026.1.2
   ```
3. The **Release** workflow then:
   - stops with an error if the tag's year doesn't match `frcYear` (for example `v2027.0.1` on the 2026 code)
   - builds and tests the library as version `2026.1.2`
   - adds it to the Maven repository on GitHub Pages (older versions are kept, so robot projects pinned to them keep working)
   - updates that season's `ChickenLib-2026.json` (latest for 2026) and adds `versions/ChickenLib-2026.1.2.json`
   - creates a GitHub Release with the jar and JSON attached
4. Robot projects update via **WPILib: Manage Vendor Libraries → Check for updates (online)**, or by re-installing a pinned version URL.

**Version numbers** (`YEAR.MINOR.PATCH`, like WPILib):
- **YEAR** (2026.x.y → 2027.0.0): the FRC season (`frcYear`) the release is built for
- **MINOR** (2026.1.0 → 2026.2.0): new features or modules, or anything that requires changes in robot code
- **PATCH** (2026.1.0 → 2026.1.1): bug fixes, nothing breaks

Never re-use or move a released tag. Release a new version instead.

---

## Developing ChickenLib

Requirements: **JDK 17**. The one bundled with WPILib works: `C:\Users\Public\wpilib\2026\jdk`.

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"
```
```powershell
.\gradlew.bat build
```

| Command | What it does |
|---|---|
| `.\gradlew.bat build` | Compiles the library and examples, runs all tests, builds the jars |
| `.\gradlew.bat test` | Runs the JUnit tests only (report: `build/reports/tests/test/index.html`) |
| `.\gradlew.bat benchmark` | Measures MPC solve times on this computer |
| `.\gradlew.bat javadocCheck` | Fails if any class, method or field (including private ones, examples and tests) is missing Javadoc, `@param` or `@return` |
| `.\gradlew.bat pagesSite "-PchickenlibVersion=2026.1.2"` | Builds the Maven repo + vendordep locally into `build/pages` (for testing a release) |

> **PowerShell tip:** put quotes around Gradle arguments that contain a dot, like `"-PchickenlibVersion=2026.1.2"`. Without quotes, PowerShell splits them at the dot and the build fails with "Task '.1.2' not found".

**Testing an unreleased version in a robot project:** run the `pagesSite` command above, copy `build/pages/ChickenLib-<frcYear>.json` into the robot project's `vendordeps/` folder, and change its `mavenUrls` entry to the local folder, for example `file:///C:/path/to/ChickenLib/build/pages/repo`.

**Rules for library code:**
- WPILib and vendor libraries are `compileOnly` dependencies (the `wpilib` and `vendor` configurations in `build.gradle`). Never make them `implementation`: the robot project supplies them through its vendordeps, and bundling them would cause version conflicts.
- Keep vendor-specific code in the modules that need it, and list the module's vendordeps in the README table, so projects without that vendor can still use the rest of ChickenLib.
- Keep vendor versions in `gradle.properties` matched to the robot code's vendordeps.
- Nothing season-specific (game timing, field elements, a specific robot's mechanisms). That stays in robot code.
- Every feature gets a JUnit test. CI runs them on every push.
- Every class, method and field gets Javadoc (with `@param` / `@return`). CI fails if anything is missing; run `javadocCheck` before committing to catch it locally.

---

## Adding a new module

1. Create a package under `src/main/java/org/team217/chickenlib/<module>/` (for example `vision`, `auto`, `util`).
2. Add a `package-info.java` describing the module.
3. Add tests under `src/test/java/org/team217/chickenlib/<module>/`.
4. Add a guide at `docs/<module>.md` and a row in the module table at the top of this README.
5. Release a new **minor** version.

All modules ship in the same jar and vendordep, so robot projects get new modules just by updating ChickenLib.

---

## Updating for a new FRC season

`main` holds the newest season. Each older season keeps a branch named after its year (`2026`, ...) for bug-fix releases; fixes needed in both seasons are made on one branch and cherry-picked to the other.

0. Before starting, create the branch for the season that's ending: `git branch 2026 main`, then `git push origin 2026`.
1. Update `wpilibVersion` and `frcYear` in `gradle.properties` to the new season's WPILib release, and the vendor library versions to the new season's vendordeps (the Maven URLs in `build.gradle` may change too: copy them from the vendordep JSON files).
2. Update the local WPILib path year in `build.gradle` (the `localWpilib` line) and the JDK path in the instructions above if it moved.
3. Run `.\gradlew.bat build` and fix anything WPILib changed.
4. Release `vYYYY.0.0` for the new season from `main`. It publishes `ChickenLib-YYYY.json`; the previous season's JSON and versions stay on Pages for robot projects still on that season.

---

## Project layout

```
ChickenLib/
  src/main/java/org/team217/chickenlib/   library code (one subpackage per module)
  src/test/java/...                        JUnit tests + benchmark
  src/examples/java/...                    example subsystems (compiled on every build, not shipped)
  docs/                                    module guides
  vendordep/ChickenLib.json.template       vendordep template (version/URLs filled in at release)
  .github/workflows/ci.yml                 build + test on every push / pull request
  .github/workflows/release.yml            publish on version tags (v*)
  build.gradle, gradle.properties          build configuration
```

---

## License

BSD 3-Clause (the same license as WPILib); see [LICENSE](LICENSE). Change it before publishing if your team prefers a different license.

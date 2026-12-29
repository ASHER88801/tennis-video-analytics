# Tennis Video Analytics

**Live demo:** https://asher88801.github.io/tennis-video-analytics/

A privacy-preserving, browser-based analyzer for single-camera tennis video. It estimates court geometry, tracks ball candidates, fits three-dimensional trajectories, and presents shot speed, net clearance, bounce location, landing patterns, and annotated video.

All video processing happens locally in the browser. User videos are not uploaded to a backend.

## Live application and source

This repository is ready for **GitHub Pages** publishing from the repository root.

- Published web application: `index.html` in the repository root
- Modular source code: `src/`
- Build and test scripts: `src/build.js`, `src/eval.js`, and `src/test.js`
- Detailed validation summary: [`docs/validation.md`](docs/validation.md)
- English usage guide: [`docs/usage.md`](docs/usage.md)

The user interface is in English. It runs offline after loading and can also be used as an installable mobile web app when hosted over HTTPS.

## Main features

- Automatic court-line and camera calibration, with manual point correction and line snapping
- Candidate detection using temporal differencing, color information, and weak-signal enhancement
- Ballistic trajectory reconstruction with gravity and aerodynamic drag
- Joint fitting of pre-bounce and post-bounce motion to improve impact and bounce timing
- Explicit labels for inferred rather than directly observed bounce locations
- Manual shot correction, player and outcome filters, landing-zone maps, and practice history
- CSV export and annotated video export
- Local-only processing with no account, server API, or machine-learning model required

## Method overview

1. **Camera calibration:** Court-line hypotheses and white-line evidence are used to estimate camera position, orientation, and focal length. A projective model then maps image points to court coordinates.
2. **Ball candidate generation:** Three-frame temporal differencing and color/weak-signal detectors produce candidate observations. Spatial priors and background clutter reduce obvious distractions.
3. **Image-space tracking:** Candidate sequences are linked into locally quadratic arcs, which are less likely to come from random body motion than isolated points.
4. **3D trajectory fitting:** Physical trajectory models are fitted to candidate positions and event timing. Solutions are constrained by plausible impact heights, bounce locations, net crossing, and speed.
5. **Refinement and false-positive control:** Pre-bounce and post-bounce observations are jointly evaluated. Missing-stroke and serve searches use control searches, including wiped and shuffled candidates, before inferred results are accepted.

## Source layout

```text
index.html                  Standalone published application
manifest.webmanifest        Web app manifest
sw.js                       Offline service worker
icon.png                    Application icon
src/
  core.js                   Camera model, physics, detection, tracking, fitting
  net.js                    Half-court fitting, uncertainty estimates, calibration refinement
  court.js                  Court search, trajectory refinement, serve and gap analysis
  page.html                 Interface and overlay/export logic
  build.js                  Builds the standalone HTML and PWA assets
  eval.js                   Cached-candidate benchmark
  test.js                   Full video decoding and regression test
  sample.json               Precomputed sample results
  sample_small.mp4          Embedded demonstration video
  tests/                    Public benchmark inputs and expected results
docs/
  usage.md                  English user guide
  validation.md             Benchmark results and limitations
```

The application-specific supplement for graduate applications and the private original videos are intentionally not part of this repository.

## Build from source

Requires Node.js 18 or later. The application itself has no npm dependencies.

```bash
cd src
node build.js
```

Build outputs are written to `src/dist/`. For deployment, copy these four files to the repository root:

```text
index.html
manifest.webmanifest
sw.js
icon.png
```

## Run validation

Cached-candidate tests do not require video decoding tools:

```bash
cd src
node eval.js
```

Full camera and video regression tests require FFmpeg on `PATH`:

```bash
node test.js
```

The full test script was not run in the environment used to prepare this public copy because FFmpeg was unavailable. Cached-candidate tests and source builds were run after path translation.

## Publish with GitHub Pages

1. Push the contents of this directory to the root of a public GitHub repository.
2. Open **Settings → Pages**.
3. Under **Build and deployment**, choose **Deploy from a branch**.
4. Select `main` and `/(root)`, then save.

The site will normally be available at:

```text
https://USERNAME.github.io/tennis-video-analytics/
```

## Accuracy and appropriate use

This is a measurement and review prototype, not a certified sports-timing system or a substitute for a coach. Accuracy depends strongly on camera height, camera stability, resolution, frame rate, compression, occlusion, and background activity. Speed and landing values are estimates; inferred results should be checked manually. Low camera positions and moving cameras remain important failure cases.

See `docs/validation.md` for sample sizes and benchmark conditions rather than treating the summary metrics as universal accuracy claims.

## Third-party benchmark provenance

Real-broadcast source videos are not redistributed in this repository. Cached observations and labels are used for testing. Relevant source projects and annotations include:

- `https://github.com/marcomassa-unitn/tennis_players_tracking` — long-rally footage annotations, MIT license
- `https://github.com/Neil-001/tennis3d` — serve examples
- `https://github.com/ArtLabss/tennis-tracking` — additional test clips
- `https://github.com/abdullahtarek/tennis_analysis` — additional test clips

Original footage remains subject to its respective rights and licenses.

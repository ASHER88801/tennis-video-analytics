# Usage Guide

## Recommended browser and capture settings

Use current Chrome or Edge on desktop for the broadest feature compatibility, including annotated-video export.

For best analysis results:

- Mount the camera on a stable support at least 2.5 m high when possible.
- Use a fixed camera. Panning, zooming, or cuts invalidate the calibration.
- Prefer 1080p at 60 fps and a normal 1x lens rather than an ultra-wide lens.
- Use the original video file, not a heavily compressed messaging-app copy.
- Include visible court lines and as much of both halves of the court as practical.
- Avoid strong backlighting and avoid other courts crowded with moving players in the background.

Browser support for HEVC video varies. If an iPhone video does not open, convert it to H.264 MP4 or record with a browser-compatible format.

## Analyze a video

1. Open the published site and select **Choose video**.
2. The tool attempts to find court lines automatically. Yellow overlays should align with the actual white lines.
3. If necessary, choose **1 Calibrate court**, drag points to matching court intersections, and select **Snap to lines**.
4. Select **2 Auto-detect shots**. Start with 5–12 seconds rather than a very long clip.
5. Review the overlaid trajectories and the shot table. Delete false detections and use **Mark a shot manually** to add missed shots manually.
6. To label a shot manually, pause at impact, click the ball, move to the bounce frame, and click the ball again.

## Interpret the results

- **Launch speed**: estimated speed immediately after impact.
- **Flight average**: average speed over the full flight before the first bounce; it is lower than launch speed.
- **Net clearance**: estimated clearance above the net at the crossing point.
- **拍到 / 推算**: directly observed versus extrapolated bounce information. Inferred results generally have higher uncertainty.
- **±** values: heuristic sensitivity estimates, not guaranteed statistical confidence intervals.

Filters above the table can restrict results by stroke label, in/out status, depth, and longest rallies. Forehand and backhand labels are manual in the current version.

## Export

- **Export CSV** saves a CSV file of the currently filtered shots.
- **Export annotated video** records the visible overlay. Keep the browser tab active and in the foreground during recording. Click once to finish recording and again to save.
- **Copy data for AI feedback** copies measured shot data for optional external analysis. Nothing is sent automatically.

## Known limitations

- Low camera positions below about 1.8 m substantially increase missed detections.
- Moving cameras, zoom, and edits are not currently handled.
- Heavy compression can remove the ball from many frames.
- Lens distortion is not modeled.
- Spin is not reported as a reliable user-facing measurement.
- Video export depends on real-time browser recording and browser codec support.

Your correction history is stored in local browser storage and is not uploaded.

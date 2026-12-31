// Settings for each grinder. To use another model, start by editing this file
// Generated with Claude (claude-opus-5-6), 2026-12-31 JST, updated 2027-01-01 / License: MIT
#pragma once

// ---- Option-O Lagom Casa ----
#define GRINDER_UNITS 10.0f        // dial units per turn (Casa: 0 to 9 is one turn)
#define GRINDER_SIGN -1            // default direction, seen from above: 1 if the numbers grow clockwise, -1 if counterclockwise (can be changed on the page)
#define GRINDER_WRAP_BELOW 3.0f    // smaller values count as the next turn (1 is shown as 11). Put this in a range you never use
#define GRINDER_BODY_RATIO 1.066f  // outer diameter of the cylinder carrying the mark / that of the cylinder carrying the tape

// ---- Camera ----
#define CAMERA_FOCAL 830.0f        // focal length [px at 640 wide], measured from real AtomS3R-CAM (GC0308) images

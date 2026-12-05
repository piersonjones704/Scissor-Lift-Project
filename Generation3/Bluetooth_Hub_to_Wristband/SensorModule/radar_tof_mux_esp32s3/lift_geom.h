// Geometry: turns a sensor reading into "horizontal distance from the LIFT's vertical axis".
// Pure math (no Arduino calls) so it can be unit-tested on a laptop. Mirrors radar_core.js
// (horizDist / tofAlertZone) so the receiver number and the viewer alert agree.
//
// World frame: x = right, y = straight ahead (out from the lift), z = up. Origin = the sensor module,
// which sits at the centre of the lift's FRONT edge, on top. Each sensor has a mount position
// (offX, offY) in metres from the module centre.
//
// "Distance from the lift" = horizontal distance from the object to the nearest point of the lift's
// footprint: a rectangle from x = -halfWidth..+halfWidth and y = -depth..0 (the front edge is y = 0).
#pragma once
#include <math.h>
#include <stdint.h>

struct Mount {
  float offX, offY;   // m, sensor position relative to the lift axis (+x right, +y forward)
  float heightM;      // m above the floor; > 0 enables floor rejection, 0 = off
};

struct LiftShape {
  float halfWidthM;   // lift extends this far left AND right of the module (3 ft wide -> 0.4572)
  float depthM;       // how far the lift extends BEHIND the module (sensors face forward, so 0 is fine)
};

static const float DEG = 0.017453292519943295f;

// Horizontal distance from point (px, py) to the lift footprint. 0 = over/inside the lift.
static inline float liftDist(float px, float py, const LiftShape &L) {
  float dx = fabsf(px) - L.halfWidthM;
  if (dx < 0) dx = 0;
  float dy = py > 0 ? py : (py < -L.depthM ? -L.depthM - py : 0);
  return hypotf(dx, dy);
}
static const float FLOOR_MARGIN_M = 0.15f;   // ignore returns within 5 cm of the floor

// Radar point in its sensor frame (x lateral, y boresight, z up), radar pitched down tiltDeg.
// Returns horizontal distance from the lift footprint, or -1 if the point is the floor.
// wx/wy (optional) receive the point's horizontal position relative to the module centre.
static inline float radarLiftDist(float x, float y, float z, float tiltDeg, const Mount &m, const LiftShape &L, float *wx = 0, float *wy = 0) {
  float ct = cosf(tiltDeg * DEG), st = sinf(tiltDeg * DEG);
  float yw = y * ct + z * st;          // forward, level
  float zw = -y * st + z * ct;         // up, relative to the sensor
  if (m.heightM > 0 && zw < -(m.heightM - FLOOR_MARGIN_M)) return -1;
  float px = m.offX + x, py = m.offY + yw;
  if (wx) *wx = px;
  if (wy) *wy = py;
  return liftDist(px, py, L);
}

// One ToF zone. zone = index as the driver returns it, side = 4 (4x4) or 8 (8x8), 45 deg FOV.
// yawDeg: + = turned right of straight ahead. downDeg: degrees below horizontal (boresight).
// Uses the zone's own direction (not the boresight). Returns -1 if the zone sees the floor.
//
// Zone orientation, confirmed on the bench for these breakouts as mounted (MultiSensorAngleCalibration,
// TopMiddleZoneOrientation): ROW = left/right (row 0 = right, last row = left),
// COL = up/down (col 0 = top, last col = bottom). 4x4: zone 0 top-right, 3 bottom-right,
// 12 top-left, 15 bottom-left. All four boards are mounted the same way round.
static inline float tofZoneLiftDist(int zone, int side, float mm, float yawDeg, float downDeg, const Mount &m, const LiftShape &L, float *wx = 0, float *wy = 0) {
  int r = zone / side, c = zone % side;
  float a = (22.5f - (r + 0.5f) / side * 45.0f) * DEG;   // azimuth: row 0 = right (+), last row = left
  float e = (22.5f - (c + 0.5f) / side * 45.0f) * DEG;   // elevation: col 0 = top, last col = bottom
  float x0 = sinf(a) * cosf(e), y0 = cosf(a) * cosf(e), z0 = sinf(e);
  float cp = cosf(-downDeg * DEG), sp = sinf(-downDeg * DEG);
  float y1 = y0 * cp - z0 * sp, z1 = y0 * sp + z0 * cp;  // pitch down
  float cy = cosf(yawDeg * DEG), sy = sinf(yawDeg * DEG);
  float xw = x0 * cy + y1 * sy, yw = y1 * cy - x0 * sy;  // yaw
  float d = mm / 1000.0f;
  if (m.heightM > 0 && d * z1 < -(m.heightM - FLOOR_MARGIN_M)) return -1;
  float px = m.offX + d * xw, py = m.offY + d * yw;
  if (wx) *wx = px;
  if (wy) *wy = py;
  return liftDist(px, py, L);
}

// Vertical offset of a ToF hit relative to the sensor, in metres (negative = below the sensor). For debugging the floor filter.
static inline float tofZoneDrop(int zone, int side, float mm, float downDeg) {
  int r = zone / side, c = zone % side;
  float a = (22.5f - (r + 0.5f) / side * 45.0f) * DEG;
  float e = (22.5f - (c + 0.5f) / side * 45.0f) * DEG;
  float y0 = cosf(a) * cosf(e), z0 = sinf(e);
  float z1 = y0 * sinf(-downDeg * DEG) + z0 * cosf(-downDeg * DEG);
  return mm / 1000.0f * z1;
}

// Wristband sector from a horizontal position: 0 = FRONT (+y), clockwise in 45 deg steps
// (1 = FRONT-RIGHT, 2 = RIGHT, ... 7 = FRONT-LEFT).
static inline uint8_t sectorOf(float wx, float wy) {
  float a = atan2f(wx, wy) / DEG;            // 0 = front, + = clockwise (right)
  if (a < 0) a += 360.0f;
  return (uint8_t)((int)floorf((a + 22.5f) / 45.0f) % 8);
}

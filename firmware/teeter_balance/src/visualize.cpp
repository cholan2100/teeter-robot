#include <Arduino.h>
#include "visualize.h"

// VIZ,<pitch>,<roll>,<yaw>,<accel magnitude>,<ax>,<ay>,<az>
// Angles are degrees relative to the upright reference (vzero).
//   pitch = soft acc[1] tilt (sideways / wheel-axle direction in the current
//           SNAP_BODY mapping; shown as "Wheel travel plane")
//   roll  = soft acc[2] tilt (forward/back balance tilt, + = forward; shown
//           as "Axle tilt is positive (+Z)")
//   yaw   = gyro-integrated turn about soft X (vertical/down stick axis)
//   ax,ay,az = bias-corrected soft body-frame acceleration in g.
// The field order and meanings are parsed by tools/visualize.py.
void visualizeWrite(float pitchDeg, float rollDeg, float yawDeg, float accelMagnitude,
                    float ax, float ay, float az) {
  Serial.print(F("VIZ,"));
  Serial.print(pitchDeg, 2);
  Serial.print(',');
  Serial.print(rollDeg, 2);
  Serial.print(',');
  Serial.print(yawDeg, 2);
  Serial.print(',');
  Serial.print(accelMagnitude, 3);
  Serial.print(',');
  Serial.print(ax, 3);
  Serial.print(',');
  Serial.print(ay, 3);
  Serial.print(',');
  Serial.println(az, 3);
}

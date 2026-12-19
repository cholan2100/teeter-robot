import argparse
import json
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import serial


# ---------------------------------------------------------------------------
# MCU MOUNT AND ROBOT ORIENTATION (keep in sync with src/main.cpp)
# ---------------------------------------------------------------------------
# Current Nano hardware uses the GY-521 / MPU-6050 mounted with chip axes:
#   chip +X = down the stick
#   chip +Y = backward (opposite forward travel/balance direction)
#   chip +Z = left, along the wheel axle
#
# Firmware readImu() maps those into the "soft" body frame sent in VIZ lines:
#   soft X (acc[0]) = chip +X = down the stick
#   soft Y (acc[1]) = -chip Z = right wheel-axle direction
#   soft Z (acc[2]) = chip +Y = backward
# The firmware removes a large accelerometer zero-g bias (accelBias) during
# startup calibration.  VIZ format:
#   VIZ,<pitch>,<roll>,<yaw>,<|a| g>,<ax>,<ay>,<az>
# where pitch = viewPitchAngle(acc) = atan2(soft acc[1], sqrt(ax^2+az^2)),
#       roll  = viewRollAngle(acc)  = atan2(soft acc[2], sqrt(ax^2+ay^2)),
#       yaw   = gyro-integrated turn about soft X (vertical/down stick axis),
#       ax/ay/az = bias-corrected soft-frame acceleration in g.
#
# The current panel wiring is:
#   "Wheel travel plane" / pitch = soft acc[1] = sideways / axle-direction tilt
#   "Axle tilt is positive (+Z)" / roll = soft acc[2] = forward/back balance
#       tilt, positive = leaning forward.  The PID balances on THIS channel
#       (main.cpp accelPitch() and pitchRate = -soft gyr[1]).
# If the IMU mount or readImu() mapping changes, update the controller axes,
# these VIZ meanings, and the panel titles/labels together.
# ---------------------------------------------------------------------------

PAGE = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Teeter Robot Orientation</title>
  <style>
    :root { color-scheme: dark; font-family: Segoe UI, sans-serif; }
    html, body { width: 100%; height: 100%; overflow: hidden; }
    body { margin: 0; display: flex; flex-direction: column; background: #10151d; color: #e7edf5; }
    header { flex: 0 0 auto; padding: 18px 24px 8px; }
    h1 { margin: 0 0 6px; font-size: 21px; }
    #status, #readout { color: #bac6d5; font-size: 14px; }
    canvas { display: block; width: 100%; flex: 1 1 auto; min-height: 0; }
    footer { flex: 0 0 auto; padding: 4px 24px 14px; color: #97a5b7; font-size: 12px; }
  </style>
</head>
<body>
  <header>
    <h1>Teeter robot · live MPU orientation</h1>
    <div id="status">Connecting to the Nano…</div>
    <div id="readout">Waiting for telemetry</div>
  </header>
  <canvas id="view"></canvas>
  <footer>Frame: +X down stick · +Y right axle · +Z backward (balance axis, + = forward). "Axle tilt (+Z)" is the forward/back balance tilt; angles are relative to startup zero.</footer>
  <script>
    const canvas = document.getElementById("view");
    const ctx = canvas.getContext("2d");
    let data = null;
    let statusText = "Waiting for Nano startup and gyro calibration; hold it upright and still.";

    function resize() {
      const ratio = window.devicePixelRatio || 1;
      canvas.width = Math.floor(canvas.clientWidth * ratio);
      canvas.height = Math.floor(canvas.clientHeight * ratio);
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    }

    function panel(x, y, width, height, title, angleDeg, axisLabel, color) {
      const baseX = x + width / 2;
      const baseY = y + height * 0.78;
      const length = Math.min(height * 0.53, width * 0.38);
      const angle = angleDeg * Math.PI / 180;
      const headX = baseX + Math.sin(angle) * length;
      const headY = baseY - Math.cos(angle) * length;

      ctx.fillStyle = "#18212d";
      ctx.fillRect(x, y, width, height);
      ctx.strokeStyle = "#344252";
      ctx.lineWidth = 1;
      ctx.strokeRect(x, y, width, height);
      ctx.fillStyle = "#e7edf5";
      ctx.font = "600 16px Segoe UI, sans-serif";
      ctx.fillText(title, x + 16, y + 26);
      ctx.fillStyle = "#98a8bb";
      ctx.font = "13px Segoe UI, sans-serif";
      ctx.fillText(axisLabel, x + 16, y + 47);

      ctx.setLineDash([5, 6]);
      ctx.strokeStyle = "#566578";
      ctx.beginPath();
      ctx.moveTo(baseX, baseY);
      ctx.lineTo(baseX, baseY - length);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.strokeStyle = "#75869a";
      ctx.beginPath();
      ctx.moveTo(x + 18, baseY + 1);
      ctx.lineTo(x + width - 18, baseY + 1);
      ctx.stroke();

      ctx.strokeStyle = color;
      ctx.lineWidth = 8;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(baseX, baseY);
      ctx.lineTo(headX, headY);
      ctx.stroke();

      ctx.fillStyle = "#dce6f2";
      ctx.beginPath();
      ctx.arc(baseX, baseY, 10, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(headX, headY, 8, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#e7edf5";
      ctx.font = "14px Segoe UI, sans-serif";
      ctx.fillText((angleDeg >= 0 ? "+" : "") + angleDeg.toFixed(1) + "°", x + 16, y + height - 18);
    }

    function draw() {
      const width = canvas.clientWidth;
      const height = canvas.clientHeight;
      ctx.clearRect(0, 0, width, height);
      const margin = 20;
      const gap = 16;
      const panelWidth = (width - margin * 2 - gap * 2) / 3;
      const panelHeight = height - 24;
      const pitch = data ? data.pitch : 0;
      const roll = data ? data.roll : 0;
      const yaw = data ? data.yaw : 0;
      // See orientation block at the top of this file for the axis mapping.
      // pitch uses soft acc[1] (sideways/axle direction); roll uses soft acc[2]
      // (forward/back balance tilt, + = forward, the PID's pitch channel).
      panel(margin, 12, panelWidth, panelHeight, "Wheel travel plane", pitch,
            "Backward is positive (+Y)", "#4eb4ff");
      panel(margin + panelWidth + gap, 12, panelWidth, panelHeight, "Axle-side plane", roll,
            "Axle tilt is positive (+Z)", "#ffb454");
      panel(margin + (panelWidth + gap) * 2, 12, panelWidth, panelHeight, "Vertical-axis turn", yaw,
            "Gyro-integrated turn around +X (down)", "#62d6a2");
      requestAnimationFrame(draw);
    }

    async function poll() {
      try {
        const response = await fetch("/data", { cache: "no-store" });
        const current = await response.json();
        statusText = current.status;
        if (current.received) {
          data = current;
          document.getElementById("readout").textContent =
            "Pitch " + current.pitch.toFixed(2) + "°  ·  roll " + current.roll.toFixed(2) +
            "°  ·  yaw " + current.yaw.toFixed(2) +
            "°  ·  |a| " + current.accel.toFixed(2) + " g  ·  body a (" +
            current.ax.toFixed(2) + ", " + current.ay.toFixed(2) + ", " +
            current.az.toFixed(2) + ") g";
        }
        document.getElementById("status").textContent = statusText;
      } catch (error) {
        document.getElementById("status").textContent = "Viewer server unavailable";
      }
      window.setTimeout(poll, 25);
    }

    window.addEventListener("resize", resize);
    resize();
    draw();
    poll();
  </script>
</body>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description="Live Python viewer for the Teeter Robot MPU orientation.")
    parser.add_argument("--port", default="COM3", help="Arduino serial port (default: COM3)")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    parser.add_argument("--http-port", type=int, default=8765, help="local browser viewer port")
    parser.add_argument("--no-browser", action="store_true", help="do not open the browser automatically")
    args = parser.parse_args()

    try:
        device = serial.Serial(args.port, args.baud, timeout=0.2)
    except serial.SerialException as exc:
        parser.error("cannot open %s: %s" % (args.port, exc))

    state = {
        "status": "Connected; waiting for Nano startup and gyro calibration.",
        "received": False,
        "pitch": 0.0,
        "roll": 0.0,
        "yaw": 0.0,
        "accel": 0.0,
        "ax": 0.0,
        "ay": 0.0,
        "az": 0.0,
    }
    state_lock = threading.Lock()
    stop_reader = threading.Event()

    def read_device():
        try:
            time.sleep(2.5)
            device.reset_input_buffer()
            # Do not send vzero automatically: the firmware boots with the
            # hard-coded upright calibration, so viewing starts without
            # re-zeroing/recalibrating at whatever pose the robot is in.
            device.write(b"viz 1\r\n")
            with state_lock:
                state["status"] = "Waiting for MPU telemetry on " + args.port + "."
            last_enable = time.monotonic()
            received_telemetry = False
            while not stop_reader.is_set():
                if not received_telemetry and time.monotonic() - last_enable >= 2.0:
                    device.reset_input_buffer()
                    device.write(b"viz 1\r\n")
                    last_enable = time.monotonic()
                line = device.readline().decode("ascii", errors="ignore").strip()
                if not line.startswith("VIZ,"):
                    continue
                fields = line.split(",")
                if len(fields) != 8:
                    continue
                try:
                    values = [float(field) for field in fields[1:]]
                except ValueError:
                    continue
                with state_lock:
                    state.update({
                        "pitch": values[0],
                        "roll": values[1],
                        "yaw": values[2],
                        "accel": values[3],
                        "ax": values[4],
                        "ay": values[5],
                        "az": values[6],
                        "received": True,
                        "status": "Live data from " + args.port,
                    })
                    received_telemetry = True
        except serial.SerialException as exc:
            with state_lock:
                state["status"] = "Serial connection failed: " + str(exc)

    reader = threading.Thread(target=read_device, daemon=True)
    reader.start()

    class ViewerHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/":
                body = PAGE.encode("utf-8")
                content_type = "text/html; charset=utf-8"
            elif path == "/data":
                with state_lock:
                    body = json.dumps(state).encode("utf-8")
                content_type = "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format, *args):
            return

    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.http_port), ViewerHandler)
    except OSError as exc:
        device.close()
        parser.error("cannot start local viewer: %s" % exc)

    url = "http://127.0.0.1:%d/" % args.http_port
    print("Viewing %s at %s. Keep the robot upright and still during startup; Ctrl+C to stop." % (args.port, url))
    if not args.no_browser:
        webbrowser.open(url)

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop_reader.set()
        try:
            device.write(b"viz 0\r\n")
        except serial.SerialException:
            pass
        device.close()
        server.server_close()


if __name__ == "__main__":
    main()

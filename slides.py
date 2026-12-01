"""Builds design_review.pptx next to this file.

Run (WSL):  ~/.venvs/slides/bin/python make_slides.py
Needs:      pip install python-pptx
"""

import os

from lxml import etree
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

NAVY = RGBColor(0x1F, 0x38, 0x64)
ACCENT = RGBColor(0x2E, 0x86, 0xAB)
GRAY = RGBColor(0x33, 0x33, 0x33)
MUTED = RGBColor(0x80, 0x80, 0x80)
LIGHT = RGBColor(0xEE, 0xF3, 0xF8)
STRIPE = RGBColor(0xF6, 0xF8, 0xFA)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
WARN = RGBColor(0xC0, 0x50, 0x1A)
WARN_FILL = RGBColor(0xFD, 0xEB, 0xDF)
OK = RGBColor(0x2E, 0x7D, 0x32)
OK_FILL = RGBColor(0xE3, 0xF1, 0xE4)
TODO_FILL = RGBColor(0xFF, 0xF2, 0xCC)

prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)
W, H = prs.slide_width, prs.slide_height
BLANK = prs.slide_layouts[6]


def style_run(run, size, bold=False, color=GRAY, italic=False):
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color


def add_rich(paragraph, text, size, color=GRAY, bold=False):
    """Adds text to a paragraph; segments between ** are bold."""
    text = text.replace("->", "\u2192")
    for i, part in enumerate(text.split("**")):
        if part:
            style_run(paragraph.add_run(), size, bold=bold or i % 2 == 1, color=color)
            paragraph.runs[-1].text = part


def new_slide(title, presenter, minutes, notes):
    s = prs.slides.add_slide(BLANK)
    bar = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, W, Inches(1.0))
    bar.fill.solid()
    bar.fill.fore_color.rgb = NAVY
    bar.line.fill.background()
    tf = bar.text_frame
    tf.margin_left = Inches(0.5)
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.LEFT
    add_rich(p, title, 30, color=WHITE, bold=True)

    tag = s.shapes.add_textbox(W - Inches(3.6), Inches(0.3), Inches(3.3), Inches(0.4))
    p = tag.text_frame.paragraphs[0]
    p.alignment = PP_ALIGN.RIGHT
    add_rich(p, f"{presenter}  |  {minutes}", 14, color=RGBColor(0xC8, 0xD6, 0xE5))

    foot = s.shapes.add_textbox(Inches(0.5), H - Inches(0.45), Inches(6), Inches(0.3))
    add_rich(foot.text_frame.paragraphs[0], "CS244P  |  Group 9  |  GPS Tracker", 11, color=MUTED)
    num = s.shapes.add_textbox(W - Inches(1.0), H - Inches(0.45), Inches(0.6), Inches(0.3))
    p = num.text_frame.paragraphs[0]
    p.alignment = PP_ALIGN.RIGHT
    add_rich(p, str(len(prs.slides)), 11, color=MUTED)

    s.notes_slide.notes_text_frame.text = f"Presenter: {presenter} ({minutes})\n\n{notes.strip()}"
    return s


def bullets(s, items, left, top, width, height, size=20, heading=None):
    """items: strings, or (string, level) tuples. Level 1 is indented."""
    tb = s.shapes.add_textbox(left, top, width, height)
    tf = tb.text_frame
    tf.word_wrap = True
    first = True
    if heading:
        p = tf.paragraphs[0]
        add_rich(p, heading, size + 2, color=NAVY, bold=True)
        p.space_after = Pt(8)
        first = False
    for item in items:
        text, level = item if isinstance(item, tuple) else (item, 0)
        p = tf.paragraphs[0] if first else tf.add_paragraph()
        first = False
        prefix = "\u2022  " if level == 0 else "        \u2013  "
        add_rich(p, prefix + text, size if level == 0 else size - 2)
        p.space_after = Pt(8)
    return tb


def table(s, rows, left, top, col_widths, size=15, row_h=0.45, fills=None):
    """fills: optional {(row, col): (fill, text_color)} overrides."""
    fills = fills or {}
    shape = s.shapes.add_table(len(rows), len(rows[0]), left, top,
                               sum(col_widths, Inches(0)), Inches(row_h) * len(rows))
    tbl = shape.table
    for c, w in enumerate(col_widths):
        tbl.columns[c].width = w
    for r, row in enumerate(rows):
        for c, value in enumerate(row):
            cell = tbl.cell(r, c)
            cell.text = ""
            cell.margin_left = cell.margin_right = Inches(0.1)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            p = cell.text_frame.paragraphs[0]
            fill, color = (NAVY, WHITE) if r == 0 else (STRIPE if r % 2 == 0 else WHITE, GRAY)
            fill, color = fills.get((r, c), (fill, color))
            add_rich(p, str(value), size, color=color, bold=r == 0)
            cell.fill.solid()
            cell.fill.fore_color.rgb = fill
    return tbl


def box(s, text, left, top, width, height, fill=LIGHT, line=ACCENT, size=16, color=GRAY):
    shp = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, left, top, width, height)
    shp.adjustments[0] = 0.12
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    shp.line.color.rgb = line
    shp.line.width = Pt(1.5)
    tf = shp.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    for i, line_text in enumerate(text.split("\n")):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = PP_ALIGN.CENTER
        add_rich(p, line_text, size if i == 0 else size - 3, color=color, bold=i == 0)
    return shp


def arrow(s, x1, y1, x2, y2, label=None, both=False, label_dx=0.0, label_dy=-0.35):
    c = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, x1, y1, x2, y2)
    c.line.color.rgb = GRAY
    c.line.width = Pt(2)
    ln = c.line._get_or_add_ln()
    if both:
        etree.SubElement(ln, qn("a:headEnd")).set("type", "triangle")
    etree.SubElement(ln, qn("a:tailEnd")).set("type", "triangle")
    if label:
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        tb = s.shapes.add_textbox(int(mx - Inches(1.0) + Inches(label_dx)), int(my + Inches(label_dy)),
                                  Inches(2.0), Inches(0.3))
        p = tb.text_frame.paragraphs[0]
        p.alignment = PP_ALIGN.CENTER
        style_run(p.add_run(), 12, italic=True, color=MUTED)
        p.runs[0].text = label


def callout(s, text, left, top, width, height, fill=WARN_FILL, color=WARN, size=16):
    shp = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, left, top, width, height)
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    shp.line.fill.background()
    tf = shp.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = Inches(0.2)
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    for i, line_text in enumerate(text.split("\n")):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = PP_ALIGN.LEFT
        add_rich(p, line_text, size, color=color)
    return shp


I = Inches

# ---------------------------------------------------------------- 1. Title
s = prs.slides.add_slide(BLANK)
bg = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, W, H)
bg.fill.solid()
bg.fill.fore_color.rgb = NAVY
bg.line.fill.background()
tb = s.shapes.add_textbox(I(0.9), I(2.2), I(11.5), I(1.2))
add_rich(tb.text_frame.paragraphs[0], "GPS Tracker", 54, color=WHITE, bold=True)
tb = s.shapes.add_textbox(I(0.9), I(3.3), I(11.5), I(0.8))
add_rich(tb.text_frame.paragraphs[0], "Design review: architecture decisions and trade-offs", 26,
         color=RGBColor(0xC8, 0xD6, 0xE5))
tb = s.shapes.add_textbox(I(0.9), I(4.6), I(11.5), I(1.5))
tf = tb.text_frame
add_rich(tf.paragraphs[0], "CS244P Project and Lab Group 9", 20, color=WHITE, bold=True)
p = tf.add_paragraph()
add_rich(p, "Alex Lopez  |  Areeba Rashid  |  Arthur Wei", 20, color=WHITE)
s.notes_slide.notes_text_frame.text = """Presenter: Arthur (0:30)

- Introduce the team and the project in one sentence: a battery-powered GPS tracker that reports its location to a nearby device over Bluetooth Low Energy, alerts when it leaves an area, and can be found by sound.
- Say who presents what: Arthur covers requirements, architecture and radio; Alex covers GPS, BLE interface, power and security; Areeba covers the geofence, fallbacks and the reliability test."""

# ---------------------------------------------------------------- 2. Problem
s = new_slide("Problem and requirements", "Arthur", "1:00", """
- Problem: know where a tracked item is and get alerted when it leaves an area, without needing the internet.
- Walk through the requirements; each one drives a later design decision:
  - alert works with no client connected -> geofence runs on the device, buzzer is local
  - multi-day battery -> motion-based GPS sleep
  - no internet -> BLE peer-to-peer instead of Wi-Fi + server
- Hardware list on the right: everything is from the course kit except the NEO-6M GPS.
""")
bullets(s, [
    "Report the tracker's location to the owner's nearby device",
    "Alert when the tracker leaves an area (geofence), **even with no device connected**",
    "Help find a lost tracker nearby (find-by-buzz)",
    "Run for days on a battery (target: at least 72 h)",
    "No internet or cloud dependency",
], I(0.6), I(1.4), I(7.4), I(5.0), size=22, heading="Requirements")
box(s, "Hardware\nESP32 DevKit V1 (WROOM-32)\nu-blox NEO-6M GPS\nMPU6050 accelerometer\nPassive buzzer\nSSD1306 OLED", I(8.6), I(1.6), I(4.2), I(3.6), size=24)

# ---------------------------------------------------------------- 3. Architecture
s = new_slide("Architecture", "Arthur", "1:30", """
- Follow the arrows left to right.
- GPS sends NMEA sentences over UART at 9600 baud; the accelerometer is read over I2C.
- The ESP32 does all the logic: parses GPS, checks the geofence, decides when the GPS can sleep, keeps an event log in flash, drives the buzzer and OLED.
- It is a BLE GATT server. The client (today a laptop running our Python bridge) subscribes to notifications, once per second.
- The bridge turns BLE values into JSON for a Node-RED map and sends commands (fence, find) back.
- Biggest change since the proposal: we dropped Wi-Fi + cloud server. Gains: lower power, no internet, no cloud cost, smaller attack surface. Cost: only works within BLE range, no remote tracking.
- Be upfront: the client is a laptop, a phone app is future work.
""")
gps = box(s, "GPS\nNEO-6M", I(0.4), I(1.5), I(2.0), I(0.95))
mpu = box(s, "Accelerometer\nMPU6050", I(0.4), I(3.0), I(2.0), I(0.95))
esp = box(s, "ESP32\nNMEA parsing\nGeofence check\nMotion -> GPS sleep\nEvent log (flash)",
          I(3.4), I(1.5), I(2.7), I(2.45), fill=RGBColor(0xDD, 0xEA, 0xF5), line=NAVY, size=20)
buz = box(s, "Buzzer", I(3.4), I(4.6), I(1.25), I(0.7), size=15)
oled = box(s, "OLED", I(4.85), I(4.6), I(1.25), I(0.7), size=15)
lap = box(s, "Laptop\nble_bridge.py", I(7.6), I(1.5), I(2.4), I(0.95))
red = box(s, "Node-RED\nmap + buttons", I(7.6), I(3.0), I(2.4), I(0.95))
usr = box(s, "User", I(10.9), I(3.0), I(1.9), I(0.95))
arrow(s, I(2.4), I(1.97), I(3.4), I(1.97), "UART 9600")
arrow(s, I(2.4), I(3.47), I(3.4), I(3.47), "I2C")
arrow(s, I(4.02), I(3.95), I(4.02), I(4.6))
arrow(s, I(5.47), I(3.95), I(5.47), I(4.6))
arrow(s, I(6.1), I(1.97), I(7.6), I(1.97), "BLE GATT, 1/s", both=True)
arrow(s, I(8.8), I(2.45), I(8.8), I(3.0), "UDP JSON", both=True, label_dx=1.15, label_dy=-0.15)
arrow(s, I(10.0), I(3.47), I(10.9), I(3.47), both=True)
callout(s, "**Proposal:** ESP32 -> Wi-Fi -> cloud server -> dashboard\n"
           "**Now:** ESP32 -> BLE -> nearby laptop (no internet, no cloud cost)\n"
           "**Trade-off:** only works within BLE range (~10-30 m indoors)",
        I(6.9), I(4.45), I(5.95), I(1.55), fill=LIGHT, color=GRAY, size=15)
tb = s.shapes.add_textbox(I(0.4), I(5.6), I(6.0), I(0.5))
p = tb.text_frame.paragraphs[0]
style_run(p.add_run(), 13, italic=True, color=MUTED)
p.runs[0].text = "Phone app is future work; today's client is a laptop."

# ---------------------------------------------------------------- 4. Radio
s = new_slide("Radio choice: why BLE", "Arthur", "0:45", """
- Our data need is tiny: one ~70-byte update per second, under 1 kbps.
- The owner is nearby by design, so short range is acceptable.
- BLE is built into the ESP32 (no extra cost) and phones/laptops support it natively.
- Wi-Fi: more power than we need and depends on an access point and a server.
- LoRa: long range we don't need, needs a gateway, very low data rate.
- Cellular: monthly plan, highest power, most complexity.
- Trade-off we accept: no tracking beyond BLE range.
""")
table(s, [
    ["", "BLE (chosen)", "Wi-Fi", "LoRa", "Cellular"],
    ["Range", "10-30 m indoors", "~50 m, needs access point", "Kilometres", "Wherever there is coverage"],
    ["Data rate", "1 Mbps (we need < 1 kbps)", "Mbps", "0.3-50 kbps", "100s of kbps"],
    ["Power", "Low", "High (100+ mA transmitting)", "Low average, high peaks", "Highest"],
    ["Extra cost", "$0, built into ESP32", "$0 + server", "Module + gateway", "Module + monthly plan"],
    ["Client", "Phone/laptop directly", "Via server", "Via gateway", "Via cloud"],
], I(0.5), I(1.4), [I(1.7), I(2.75), I(2.75), I(2.5), I(2.6)], size=15, row_h=0.6,
    fills={(0, 1): (ACCENT, WHITE)})
callout(s, "Need: low data rate, owner nearby, low power  ->  BLE.   Cost: no long-range tracking.",
        I(0.5), I(5.5), I(12.3), I(0.7), fill=LIGHT, color=GRAY, size=18)

# ---------------------------------------------------------------- 5. GPS + BLE interface
s = new_slide("GPS pipeline and BLE interface", "Alex", "1:00", """
- GPS: NEO-6M outputs NMEA sentences at 1 Hz. We parse GGA (fix quality, satellites) and RMC (valid/void flag).
- Every sentence is validated: checksum, field count, coordinate ranges. Bad data is dropped, never shown.
- Status tells the client how much to trust the position: FIX, STALE, LAST, NO FIX, OFFLINE, SLEEP.
- BLE: one custom service, one characteristic per value.
- Trade-off: the progress report planned JSON messages. A JSON update is ~70 bytes but the default BLE payload is 20 bytes, so we send short plain-text values and the laptop bridge builds the JSON.
""")
bullets(s, [
    "NMEA at 9600 baud, 1 update/s",
    "Parse GGA (fix, satellites) + RMC (valid flag, time)",
    "Validate checksum, fields and ranges; drop bad data",
    "Status: FIX | STALE | LAST | NO FIX | OFFLINE | SLEEP",
    "**Trade-off:** short text values instead of JSON: fit the 20-byte default BLE payload; bridge builds JSON",
], I(0.5), I(1.4), I(5.6), I(5.0), size=18, heading="GPS pipeline")
table(s, [
    ["UUID", "Characteristic", "Access"],
    ["...0001 / 0002", "Latitude / longitude", "Read, notify"],
    ["...0003", "GPS status + satellites", "Read, notify"],
    ["...0004", "Fence config", "Read, write"],
    ["...0005 / 0006", "Fence state / alerts", "Read, notify"],
    ["...0007", "Phone position", "Write"],
    ["...0008", "Find-by-buzz", "Read, write, notify"],
    ["...0009", "Recent event log", "Read, notify"],
], I(6.4), I(1.5), [I(1.9), I(2.65), I(1.95)], size=14, row_h=0.5)

# ---------------------------------------------------------------- 6. Power
s = new_slide("Power", "Alex", "1:45", """
- Budget from datasheets: average about 28 mA, so a 3000 mAh battery at 80% usable gives about 85 hours.
- The GPS is the biggest consumer, so the main design decision is turning it off when the tracker isn't moving.
- After 30 s without motion, the ESP32 sends a u-blox power-management command over the existing serial wire. Any byte on the GPS RX line wakes it. After waking we wait for a fresh fix.
- Trade-off 1: command vs. a MOSFET power switch. No extra wiring and the GPS keeps satellite data, so re-fix is fast (datasheet: hot start ~1 s vs cold start ~27 s). But the breakout board's LED and regulator still draw current.
- Trade-off 2: we poll the accelerometer instead of using its interrupt pin. Saves a wire, but the ESP32 has to stay awake.
- Be honest: the 1.1 mA sleep row assumes ESP32 light sleep, which is not implemented, and we had no meter to measure current.
""")
table(s, [
    ["State", "Current (mA)", "Time per cycle (s)"],
    ["Sense (GPS on)", "45", "40"],
    ["Transmit", "160", "1"],
    ["Sleep", "1.1", "30"],
    ["Average", "28.07", "period ~71"],
], I(0.5), I(1.4), [I(2.2), I(1.75), I(2.05)], size=16, row_h=0.5,
    fills={(4, 0): (LIGHT, NAVY), (4, 1): (LIGHT, NAVY), (4, 2): (LIGHT, NAVY)})
callout(s, "3000 mAh \u00d7 0.8 \u00f7 28.07 mA = **85.5 h (3.6 days)**\nSource: datasheets",
        I(0.5), I(4.2), I(6.0), I(0.95), fill=LIGHT, color=GRAY, size=17)
bullets(s, [
    "**Done:** GPS sleeps after 30 s without motion (u-blox backup-mode command)",
    "Wakes on motion; waits for a fresh fix",
    "CPU slowed to 80 MHz",
    "**Trade-off:** sleep command, not a power switch: no wiring, fast re-fix; board LED still draws",
    "**Trade-off:** polling the accelerometer: no extra wire, but ESP32 can't sleep",
], I(6.9), I(1.3), I(6.0), I(4.0), size=16)
callout(s, "**Not done:** ESP32 light sleep (the 1.1 mA row)  |  current not measured (no meter)",
        I(0.5), I(5.55), I(12.3), I(0.65), size=16)

# ---------------------------------------------------------------- 7. Geofence
s = new_slide("Geofence", "Areeba", "1:30", """
- The check runs on the ESP32 every second, using haversine distance from the fence centre.
- Why on the device: the buzzer alert works even with no client connected, and the client doesn't have to stream anything.
- Two modes: a fixed centre the user writes as lat,lon,radius, or PHONE,radius where the centre follows the client's own position (it must send it at least every 30 s).
- GPS wanders 3-10 m, so a naive check flips inside/outside at the boundary. Three layers stop that:
  1. minimum radius 20 m
  2. once outside, you must be 10 m back inside the radius to count as inside
  3. three readings in a row must agree before the state changes
- Trade-off: alerts arrive about 3 seconds later. We accept that for no false alarms.
- On exit: 3 alerts one second apart, each with a buzz. Back inside: one alert.
""")
bullets(s, [
    "Checked **on the ESP32** every second (haversine distance)",
    "Alerts + buzzer work **with no client connected**",
    "Fixed centre: write **lat,lon,radius**",
    "Phone-centred: write **PHONE,radius**; client sends its position at least every 30 s",
    "Exit: 3 alerts, 1 s apart, with buzzer. Re-entry: 1 alert",
], I(0.5), I(1.4), I(6.1), I(5.0), size=18, heading="How it works")
tb = s.shapes.add_textbox(I(7.0), I(1.4), I(5.8), I(0.5))
add_rich(tb.text_frame.paragraphs[0], "Stopping false alerts (GPS wanders 3-10 m)", 20, color=NAVY, bold=True)
box(s, "1. Minimum radius 20 m\nSmaller fences are rejected", I(7.0), I(2.05), I(5.8), I(0.95), size=18)
box(s, "2. 10 m buffer\nMust be 10 m back inside to count as inside", I(7.0), I(3.15), I(5.8), I(0.95), size=18)
box(s, "3. Confirm 3 readings\nState changes only after 3 agreeing readings", I(7.0), I(4.25), I(5.8), I(0.95), size=18)
callout(s, "**Trade-off:** ~3 s slower alerts in exchange for no flapping at the boundary",
        I(7.0), I(5.4), I(5.8), I(0.75), fill=LIGHT, color=GRAY, size=16)

# ---------------------------------------------------------------- 8. Find + fallbacks
s = new_slide("Find-by-buzz and fallbacks", "Areeba", "1:15", """
- Find-by-buzz: the client writes 1 to the find characteristic. The buzzer plays a pattern, the GPS is forced awake, and the location is sent every second.
- It turns itself off after 2 minutes. Trade-off: if the client disconnects, it can't buzz forever and drain the battery; the user may need to restart it.
- Fallbacks: the rule is "fail safe, keep reporting".
  - Accelerometer missing: the GPS stays on all the time. Costs power but never loses location. We also try to unstick the I2C bus every 2 s.
  - GPS silent: alert, keep sending the last known position, restart the serial link every 30 s.
  - Phone-centred mode and the client disconnects for 10 s: the client can't hear an alert, so the buzzer sounds.
  - Everything is logged to flash with a timestamp, which is also our reliability evidence.
""")
bullets(s, [
    "Client writes **1**: buzzer pattern 0.7 s on / 0.3 s off",
    "GPS forced on; location sent every second",
    "Client writes **0** to stop",
    "**Auto-off after 2 min**: a dropped connection can't drain the battery",
], I(0.5), I(1.4), I(5.2), I(4.5), size=18, heading="Find-by-buzz")
tb = s.shapes.add_textbox(I(6.0), I(1.4), I(6.8), I(0.5))
add_rich(tb.text_frame.paragraphs[0], "When something fails", 20, color=NAVY, bold=True)
table(s, [
    ["Failure", "Response"],
    ["Accelerometer missing / failing", "GPS stays on; retry I2C every 2 s"],
    ["GPS silent for 10 s", "Alert + beep; keep last position; restart link every 30 s"],
    ["Client gone 10 s (phone mode)", "Alert + 3 beeps on the device"],
    ["OLED fails", "Keep running without display"],
    ["Any event", "Logged to flash with timestamp"],
], I(6.0), I(2.0), [I(2.75), I(4.05)], size=14, row_h=0.62)

# ---------------------------------------------------------------- 9. Security
s = new_slide("Security (STRIDE)", "Alex", "1:00", """
- We used STRIDE on our own system.
- Done: the event log covers repudiation; input checks and fixed-size buffers limit what a malformed write can do; the buzzer still works locally if someone blocks BLE.
- The main gap is pairing. Right now anyone within BLE range can read the location and change the fence. That's spoofing and information disclosure, both planned.
- Why: we prioritised core functionality, and pairing complicates the Windows laptop bridge.
- Plan: ESP32 BLE security with LE Secure Connections and bonding, a passkey shown on the OLED, encrypted-only permissions on every characteristic, and drop connections that don't pair within a few seconds.
- Known bug, say it before they find it: the fence parser accepts "inf" as a radius and has no maximum. Fix: reject non-finite values and cap the radius.
""")
P, D = (WARN_FILL, WARN), (OK_FILL, OK)
table(s, [
    ["Threat", "Mitigation", "Status"],
    ["Spoofing", "Pairing + bonding (LE Secure Connections)", "Planned"],
    ["Tampering", "Range checks, 20 m min radius; encrypted writes", "Partial"],
    ["Repudiation", "Timestamped event log in flash", "Done"],
    ["Information disclosure", "Encrypted-only reads", "Planned"],
    ["Denial of service", "Local buzzer, client-lost alert; drop unpaired links", "Partial"],
    ["Elevation of privilege", "Fixed-size buffers, strict parsing; require pairing", "Partial"],
], I(0.5), I(1.4), [I(2.9), I(7.2), I(2.2)], size=16, row_h=0.55,
    fills={(1, 2): P, (2, 2): (TODO_FILL, GRAY), (3, 2): D, (4, 2): P, (5, 2): (TODO_FILL, GRAY),
           (6, 2): (TODO_FILL, GRAY)})
callout(s, "**Main gap:** no pairing yet: anyone in range can read the location or change the fence\n"
           "**Known bug:** radius \"inf\" is accepted and there is no maximum (fix: reject non-finite, cap it)",
        I(0.5), I(5.4), I(12.3), I(0.95), size=16)

# ---------------------------------------------------------------- 10. Reliability
s = new_slide("Reliability test", "Areeba", "1:00", """
FILL IN THE YELLOW CELLS BEFORE THE DEMO.
- Say plainly how many hours we ran and that the target was 72.
- Evidence: the flash event log (type "log" in the serial monitor). Every unexpected reset shows up as an extra BOOT line.
- Explain what we'd expect over the remaining hours and why (e.g. no resets and no memory growth so far).
- Power: no meter, so battery life is still the datasheet estimate. Say how we would measure it (USB power meter or INA219 per state).
""")
T = (TODO_FILL, GRAY)
table(s, [
    ["Metric", "Result"],
    ["Hours run (target 72 h)", "__ h"],
    ["Unexpected resets (extra BOOT lines)", "__"],
    ["BLE disconnects / reconnects", "__ / __"],
    ["Time with a GPS fix", "__ %"],
    ["False fence alerts while stationary", "__"],
    ["GPS sleep / wake cycles", "__"],
], I(0.5), I(1.4), [I(4.6), I(2.2)], size=16, row_h=0.55,
    fills={(r, 1): T for r in range(1, 7)})
bullets(s, [
    "**Evidence:** timestamped event log in flash (serial command **log**)",
    "**Projection to 72 h:** __",
    "**Power:** datasheet estimate only (no current meter)",
], I(7.6), I(1.4), I(5.3), I(4.0), size=17)

# ---------------------------------------------------------------- 11. Lessons
s = new_slide("Lessons and next steps", "All (Arthur closes)", "0:45", """
- Each person says one lesson (keep it short).
- Close with the next steps, then hand over to the live demo.
""")
bullets(s, [
    "Measure power early; datasheets aren't enough",
    "Start long-running tests early",
    "Design security in from day one",
    "Keep logic testable (out of main.cpp)",
], I(0.5), I(1.4), I(5.8), I(4.5), size=20, heading="Lessons")
bullets(s, [
    "Pairing + encrypted characteristics",
    "Accelerometer interrupt + ESP32 light sleep",
    "Phone app (automatic phone-centred fence)",
    "Fix radius validation (non-finite, max)",
    "Unit tests for GPS parser + fence logic",
], I(6.8), I(1.4), I(6.0), I(4.5), size=20, heading="Next steps")

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "design_review.pptx")
prs.save(out)
print("Saved", out, "-", len(prs.slides), "slides")
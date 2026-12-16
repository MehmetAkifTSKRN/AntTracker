#!/usr/bin/env python3
"""
Desk test for the antenna tracker - no aircraft needed.

Sends a simulated aircraft flying a circle around the tracker over UDP, the same way the
ELRS TX Backpack does in WiFi telemetry mode:
  --proto mavlink : raw MAVLink v2 frames (ArduPilot)          HEARTBEAT, GPS_RAW_INT, GLOBAL_POSITION_INT
  --proto crsf    : MSPv2-wrapped CRSF frames (Betaflight/iNav) GPS, ATTITUDE, FLIGHT_MODE, VARIO

Usage (PC joined to the tracker WiFi "AAT-Tracker"):
  python tools/telemetry_sim.py --proto mavlink --rate 2
  python tools/telemetry_sim.py --proto crsf --rate 4 --radius 150 --alt 40
Then press "Set Home" in the web UI (Actions) while the "aircraft" is at the start point
(heading source 2 uses the simulated heading = north at the start), and watch the
Status page: raw bearing (blue) jumps once per packet, predicted bearing (green) moves smoothly.

  python tools/telemetry_sim.py --selftest      # check the generated frames, no network
"""
import argparse, math, socket, struct, time

# ----------------------------------------------------------------------------- MAVLink v2
CRC_EXTRA = {0: 50, 24: 24, 33: 104}

def x25(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc

_seq = 0
def mav2(msgid, payload, sysid=1, compid=1):
    global _seq
    hdr = struct.pack('<BBBBBBBHB', 0xFD, len(payload), 0, 0, _seq & 0xFF, sysid, compid,
                      msgid & 0xFFFF, (msgid >> 16) & 0xFF)
    _seq += 1
    crc = x25(hdr[1:] + payload + bytes([CRC_EXTRA[msgid]]))
    return hdr + payload + struct.pack('<H', crc)

def mav_heartbeat(armed=True):
    base_mode = 0x80 if armed else 0
    return mav2(0, struct.pack('<IBBBBB', 0, 1, 3, base_mode | 1, 4, 3))   # quad, ArduPilot

def mav_gps_raw(lat, lon, alt_m, sats=14, fix=3):
    return mav2(24, struct.pack('<QiiiHHHHBB', int(time.time() * 1e6), int(lat * 1e7), int(lon * 1e7),
                                int(alt_m * 1000), 80, 120, 0, 0, fix, sats))

def mav_gpi(lat, lon, rel_alt_m, vn, ve, vu, hdg):
    return mav2(33, struct.pack('<IiiiihhhH', int(time.monotonic() * 1000) & 0xFFFFFFFF,
                                int(lat * 1e7), int(lon * 1e7), int((rel_alt_m + 1500) * 1000),
                                int(rel_alt_m * 1000), int(vn * 100), int(ve * 100), int(-vu * 100),
                                int(hdg * 100) % 36000))

# ----------------------------------------------------------------------------- CRSF + MSPv2
def crc8_dvb_s2(data, crc=0):
    for a in data:
        crc ^= a
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc

def crsf(ftype, payload, sync=0xEA):
    body = bytes([ftype]) + payload
    return bytes([sync, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])

def crsf_gps(lat, lon, alt_m, spd_ms, course, sats=12):
    return crsf(0x02, struct.pack('>iiHHHB', int(lat * 1e7), int(lon * 1e7), int(spd_ms * 3.6 * 10),
                                  int(course * 100) % 36000, int(alt_m + 1000), sats))

def crsf_attitude(pitch, roll, yaw):
    r = lambda d: int(math.radians(d) * 10000)
    yaw = yaw if yaw <= 180 else yaw - 360
    return crsf(0x1E, struct.pack('>hhh', r(pitch), r(roll), r(yaw)))

def crsf_vario(vu):
    return crsf(0x07, struct.pack('>h', int(vu * 100)))

def crsf_mode(mode):
    return crsf(0x21, mode.encode() + b'\0')

def msp2(payload, func=0x0011):
    body = struct.pack('<BHH', 0, func, len(payload)) + payload
    return b'$X<' + body + bytes([crc8_dvb_s2(body)])

# ----------------------------------------------------------------------------- flight path
def position(t, home_lat, home_lon, radius, alt, period):
    """Circle centred on a point `radius` north of home; starts at home heading north."""
    w = 2 * math.pi / period
    a = w * t
    north = radius - radius * math.cos(a)       # starts at 0,0
    east = radius * math.sin(a)
    vn = radius * w * math.sin(a)
    ve = radius * w * math.cos(a)
    climb_t = 20.0
    up = alt * min(1.0, t / climb_t)
    vu = alt / climb_t if t < climb_t else 0.0
    lat = home_lat + math.degrees(north / 6371000.0)
    lon = home_lon + math.degrees(east / (6371000.0 * math.cos(math.radians(home_lat))))
    course = (math.degrees(math.atan2(ve, vn)) + 360) % 360
    return lat, lon, up, vn, ve, vu, course, math.hypot(vn, ve)

def selftest():
    from pymavlink.dialects.v20 import ardupilotmega as mav
    m = mav.MAVLink(None)
    m.robust_parsing = True
    frames = mav_heartbeat() + mav_gps_raw(-26.1, 28.0, 1500) + mav_gpi(-26.1, 28.0, 50, 3, 4, 1, 53)
    msgs = m.parse_buffer(frames) or []
    names = [x.get_type() for x in msgs]
    assert names == ['HEARTBEAT', 'GPS_RAW_INT', 'GLOBAL_POSITION_INT'], names
    g = msgs[2]
    assert abs(g.lat / 1e7 + 26.1) < 1e-6 and g.vx == 300 and g.vy == 400 and g.vz == -100, g
    print('MAVLink frames decode with pymavlink:', names)
    f = crsf_gps(-26.1, 28.0, 50, 10, 90)
    assert crc8_dvb_s2(f[2:-1]) == f[-1] and f[1] == len(f) - 2
    p = msp2(f)
    assert p[:2] == b'$X' and struct.unpack('<H', p[4:6])[0] == 0x11 and p[8:8 + len(f)] == f
    print('CRSF GPS frame', f.hex(' '), '\nMSPv2 wrapped ', p.hex(' '))
    print('selftest OK')

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ip', default='10.0.0.255', help='tracker IP or broadcast (default 10.0.0.255)')
    ap.add_argument('--port', type=int, default=14550)
    ap.add_argument('--proto', choices=['mavlink', 'crsf'], default='mavlink')
    ap.add_argument('--rate', type=float, default=2.0, help='position packets per second')
    ap.add_argument('--radius', type=float, default=200.0, help='circle radius, m')
    ap.add_argument('--alt', type=float, default=50.0, help='altitude above home, m')
    ap.add_argument('--period', type=float, default=60.0, help='seconds per circle')
    ap.add_argument('--home', type=float, nargs=2, default=[-26.1, 28.0], metavar=('LAT', 'LON'))
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    dst = (a.ip, a.port)
    print(f'Sending {a.proto} to {dst} at {a.rate} Hz. Ctrl+C to stop.')
    t0 = time.monotonic()
    n = 0
    while True:
        t = time.monotonic() - t0
        lat, lon, up, vn, ve, vu, course, spd = position(t, a.home[0], a.home[1], a.radius, a.alt, a.period)
        if a.proto == 'mavlink':
            pkt = mav_gps_raw(lat, lon, 1500 + up) + mav_gpi(lat, lon, up, vn, ve, vu, course)
            if n % max(1, int(a.rate)) == 0:
                s.sendto(mav_heartbeat(), dst)
            s.sendto(pkt, dst)
        else:
            s.sendto(msp2(crsf_gps(lat, lon, up, spd, course)), dst)
            s.sendto(msp2(crsf_vario(vu)), dst)
            s.sendto(msp2(crsf_attitude(0, 0, course)), dst)
            if n % max(1, int(a.rate)) == 0:
                s.sendto(msp2(crsf_mode('ANGL')), dst)
        if n % max(1, int(a.rate) * 5) == 0:
            print(f't={t:6.1f}s  N={(lat - a.home[0]) * 111195:7.1f} m  alt={up:5.1f} m  course={course:5.1f}')
        n += 1
        time.sleep(max(0.0, t0 + n / a.rate - time.monotonic()))

if __name__ == '__main__':
    main()

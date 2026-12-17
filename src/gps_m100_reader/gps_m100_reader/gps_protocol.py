"""Parse the ESP32 text protocol without inventing a GNSS fix or accuracy."""
from dataclasses import dataclass
import math
import re

VALUE = r'(?:[-+]?(?:\d+(?:\.\d*)?|\.\d+)|N/A|nan)'
PACKET = re.compile(
    rf'^Lat:\s*({VALUE})\s+Lon:\s*({VALUE})\s+Alt:\s*({VALUE})(?:\s*m)?'
    rf'\s+Spd:\s*({VALUE})(?:\s*km/h)?\s+Head:\s*({VALUE})\s*(?:°|deg)?'
    r'\s+Sats:\s*(\d+)(?P<extra>.*)$', re.IGNORECASE)


@dataclass(frozen=True)
class GPSPacket:
    latitude: float
    longitude: float
    altitude_raw: float
    speed_kmh: float
    heading_deg: float
    satellites: int
    valid_fix: bool
    reason: str
    validity_source: str


def parse_line(line, *, trust_legacy_fix=False, max_age_ms=2000):
    """Optional fields: Fix: 0|1|true|false and Age_ms: <milliseconds>.

    Sats/coordinates alone do not establish receiver fix validity. A legacy
    firmware can be explicitly trusted after checking its invalid/stale data
    handling. Altitude datum and Head (often course over ground) are not inferred.
    """
    match = PACKET.fullmatch(line.strip())
    if not match:
        return None
    numbers = [math.nan if value.lower() in ('n/a', 'nan') else float(value)
               for value in match.groups()[:5]]
    lat, lon, alt, speed, heading = numbers
    satellites = int(match.group(6))
    extra = match.group('extra').strip()
    fix_match = re.search(r'(?:^|\s)Fix:\s*(0|1|true|false)(?=\s|$)', extra, re.I)
    age_match = re.search(r'(?:^|\s)Age_ms:\s*(\d+(?:\.\d+)?)(?=\s|$)', extra, re.I)
    if len(re.findall(r'Fix:', extra, re.I)) > 1 or len(re.findall(r'Age_ms:', extra, re.I)) > 1:
        return None
    remaining = re.sub(r'(?:Fix:\s*(?:0|1|true|false)|Age_ms:\s*\d+(?:\.\d+)?)',
                       '', extra, flags=re.I).strip()
    if remaining:
        return None
    source = 'receiver_flag' if fix_match else 'operator_trusted_legacy' if trust_legacy_fix else 'unknown'
    if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180):
        reason = 'invalid_coordinates'
    elif satellites < 4:
        reason = 'insufficient_satellites'
    elif fix_match and fix_match.group(1).lower() not in ('1', 'true'):
        reason = 'receiver_no_fix'
    elif age_match and float(age_match.group(1)) > max_age_ms:
        reason = 'stale_receiver_fix'
    elif not fix_match and not trust_legacy_fix:
        reason = 'legacy_fix_validity_unknown'
    else:
        reason = ''
    return GPSPacket(lat, lon, alt, speed, heading, satellites, not reason, reason, source)

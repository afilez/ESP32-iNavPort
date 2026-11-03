"""Named RC channel profiles shared by the CRSF host and the bench injector.

Channel map used by the FC_C6_GY87 target:

    1 roll (aileron), 2 pitch (elevator), 3 throttle, 4 yaw (rudder),
    5 ARM, 6 aux/PWM4, 7 mode switch (MANUAL/STAB/NAV)

CRSF carries 16 channels as 11-bit raw values, LSB first, packed into 22
bytes. The FC converts raw 172..1811 to 1000..2000 us; this module mirrors
that conversion so a profile can be written in microseconds.

Arming is not part of this module: the FC arms on channel 5 only when the
pulse is above 1500 us, and requires it to go low first after a failsafe.
"""

from typing import Dict, Iterable, List, Mapping, Optional

CHANNEL_COUNT = 16
US_MIN = 1000
US_CENTER = 1500
US_MAX = 2000

RAW_MIN = 172
RAW_CENTER = 992
RAW_MAX = 1811

_US_SPAN = US_MAX - US_MIN
_RAW_SPAN = RAW_MAX - RAW_MIN

_BASE_PROFILE = {
    1: US_CENTER,
    2: US_CENTER,
    3: US_MIN,
    4: US_CENTER,
    5: US_MIN,
    6: US_CENTER,
    7: US_MIN,
}

PROFILES: Dict[str, Dict[int, int]] = {
    "neutral": {},
    "aileron-pos": {1: US_MAX},
    "aileron-neg": {1: US_MIN},
    "throttle-low": {3: US_MIN},
    "throttle-high": {3: US_MAX},
    "mode-manual": {7: US_MIN},
    "mode-stab": {7: US_CENTER},
    "mode-nav": {7: US_MAX - 200},
    "armed": {5: US_MAX},
    "disarmed": {5: US_MIN},
}

PROFILE_NAMES = tuple(PROFILES)


def _clamp(value: int, low: int, high: int) -> int:
    return low if value < low else high if value > high else value


def us_to_raw(us: int) -> int:
    """Microseconds 1000..2000 -> CRSF raw 172..1811."""
    us = _clamp(int(us), US_MIN, US_MAX)
    return RAW_MIN + ((us - US_MIN) * _RAW_SPAN + _US_SPAN // 2) // _US_SPAN


def raw_to_us(raw: int) -> int:
    """CRSF raw 172..1811 -> microseconds; mirrors the FC conversion."""
    if raw <= RAW_MIN:
        return US_MIN
    if raw >= RAW_MAX:
        return US_MAX
    scaled = (raw - RAW_MIN) * _US_SPAN
    scaled = (scaled + _RAW_SPAN // 2) // _RAW_SPAN
    return US_MIN + scaled


def parse_overrides(items: Optional[Iterable[str]]) -> Dict[int, int]:
    """Parse ``CHANNEL=US`` strings into a 1-based channel -> us mapping."""
    overrides: Dict[int, int] = {}
    if not items:
        return overrides
    for item in items:
        try:
            channel_text, us_text = item.split("=", 1)
            channel = int(channel_text)
            us = int(us_text)
        except ValueError as exc:
            raise ValueError(f"bad override {item!r}; expected CHANNEL=US") from exc
        if not 1 <= channel <= CHANNEL_COUNT:
            raise ValueError(f"channel {channel} outside 1..{CHANNEL_COUNT}")
        if not US_MIN <= us <= US_MAX:
            raise ValueError(f"{us} us outside {US_MIN}..{US_MAX}")
        overrides[channel] = us
    return overrides


def profile_channels(name: str,
                     overrides: Optional[Mapping[int, int]] = None) -> List[int]:
    """Return 16 channel pulse widths in microseconds for a named profile."""
    if name not in PROFILES:
        raise ValueError(f"unknown profile {name!r}; "
                         f"known: {', '.join(PROFILE_NAMES)}")
    values = [US_CENTER] * CHANNEL_COUNT
    for channel, us in _BASE_PROFILE.items():
        values[channel - 1] = us
    for channel, us in PROFILES[name].items():
        values[channel - 1] = us
    if overrides:
        for channel, us in overrides.items():
            if not 1 <= channel <= CHANNEL_COUNT:
                raise ValueError(f"channel {channel} outside 1..{CHANNEL_COUNT}")
            values[channel - 1] = _clamp(int(us), US_MIN, US_MAX)
    return values


def channels_to_raw(values: Iterable[int]) -> List[int]:
    """Convert 16 microsecond values to CRSF raw values."""
    raw = [us_to_raw(us) for us in values]
    raw += [RAW_CENTER] * (CHANNEL_COUNT - len(raw))
    return raw[:CHANNEL_COUNT]

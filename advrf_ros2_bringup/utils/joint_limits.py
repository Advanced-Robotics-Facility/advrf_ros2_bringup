"""Validate joint configuration independently of launch composition."""
import xml.etree.ElementTree as ET

from .validation import number


def urdf_limits(description):
    """Return physical limits in URDF joint order."""

    if not description:
        return {}

    return {joint.get('name'): {key: float(value) for key, value in limit.attrib.items()}
            for joint in ET.fromstring(description).findall('joint')
            if joint.get('type') != 'fixed' and (limit := joint.find('limit')) is not None}


def limits_from_entries(entries, joints, description=''):
    physical = urdf_limits(description)
    result = {'joints': joints}

    for key in ('position_lower', 'position_upper', 'max_velocity', 'max_acceleration'):
        result[key] = []

    for name in joints:
        if description and name not in physical:
            raise ValueError(f'{name}: controlled joint missing from URDF limits')

        entry = entries.get(name)

        if not isinstance(entry, dict):
            raise ValueError(f'{name}: missing MoveIt limits')

        base = physical.get(name, {})
        values = [entry.get('min_position', base.get('lower')),
                  entry.get('max_position', base.get('upper')),
                  entry.get('max_velocity', base.get('velocity')),
                  entry.get('max_acceleration', base.get('acceleration'))]
        if any(value is None for value in values):
            raise ValueError(f'{name}: position, velocity and acceleration limits must be set in YAML or URDF')
        lo, hi, vel, acc = [number(v, f'{name} limits') for v in values]

        if any(entry.get(flag) is False for flag in
               ('has_position_limits', 'has_velocity_limits', 'has_acceleration_limits')):
            raise ValueError(f'{name}: finite enabled limits are required by ADVRF')

        if (lo > hi or vel <= 0 or acc <= 0 or
                lo < base.get('lower', lo) or hi > base.get('upper', hi) or
                vel > base.get('velocity', vel) or acc > base.get('acceleration', acc)):
            raise ValueError(f'{name}: invalid limits or limits exceed URDF')

        for key, value in zip(list(result)[1:], (lo, hi, vel, acc)):
            result[key].append(value)

    return result

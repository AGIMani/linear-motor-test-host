"""Choose the starting endpoint while preserving zero-based direction labels."""
import copy
KEY = 'dynamic_start_endpoint'
LABELS = {'zero': '零点起测：零点 → 另一端 → 零点',
          'end': '端点起测：另一端 → 零点 → 另一端'}


def start_endpoint(settings):
    value = settings.get(KEY, 'zero')
    if value not in LABELS:
        raise ValueError('测量起点必须选择零点或另一端')
    return value


def route_label(settings):
    return LABELS[start_endpoint(settings)]


def measuring_legs(config):
    # outbound is ALWAYS zero -> far end; return is ALWAYS far end -> zero.
    # Keep the Hall fit direction and signed friction convention unchanged.
    legs = (('outbound', float(config['end_mm'])), ('return', float(config['start_mm'])))
    return legs if start_endpoint(config) == 'zero' else legs[::-1]


def starting_position(config):
    return float(config['start_mm'] if start_endpoint(config) == 'zero' else config['end_mm'])


def require_start(scale, config):
    from bench_hall_capture import require_hall_origin
    # Change only the expected starting position, never the workpiece zero.
    first_target = measuring_legs(config)[0][1]
    return require_hall_origin(scale, dict(config, start_mm=starting_position(config), end_mm=first_target))


def without_start_selection(recipe):
    """For unrelated experiments only; Hall checkpoints validate this key."""
    result = copy.deepcopy(recipe)
    result.get('settings', {}).pop(KEY, None)
    return result

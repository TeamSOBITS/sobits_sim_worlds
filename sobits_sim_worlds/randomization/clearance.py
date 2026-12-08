"""The one overlap rule of the randomizers (world reset and random worlds): every object has a radius, and two
objects are clear of each other when their centres are at least radius + radius apart."""

import math


def is_clear(x, y, radius, placed, gap=0.0):
    """Whether a circle at (x, y) clears every placed (x, y, radius); placed circles of radius 0 block nothing."""
    for px, py, pradius in placed:
        if pradius > 0.0 and math.hypot(x - px, y - py) < radius + pradius + gap:
            return False
    return True


def sample_clear(draw, xy, radius, placed, max_tries, gap=0.0):
    """Draw samples until one is clear: draw() makes a sample, xy(sample) is its (x, y).
    -> (sample, tries); after max_tries failed draws one more is returned as (sample, None)."""
    sample = draw()
    for attempt in range(1, max_tries + 1):
        if is_clear(*xy(sample), radius, placed, gap):
            return sample, attempt
        sample = draw()
    return sample, None

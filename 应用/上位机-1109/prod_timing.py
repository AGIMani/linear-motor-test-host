"""Active measurement time, excluding preparation and pauses between attempts."""
from datetime import datetime
import math
import time


def saved_time(record):
    """Return seconds and a display qualifier for current and older records."""
    if not record:
        return 0.0, ''
    seconds = record.get('elapsed_s')
    if isinstance(seconds, (int, float)) and not isinstance(seconds, bool) and math.isfinite(seconds) and seconds >= 0:
        return seconds, record.get('elapsed_qualifier', '')
    if record.get('attempts', 1) == 1 and record.get('state') in ('completed', 'stopped', 'failed'):
        try:
            seconds = (datetime.fromisoformat(record['finished']) - datetime.fromisoformat(record['started'])).total_seconds()
            if seconds >= 0:
                return seconds, '≈'
        except (KeyError, TypeError, ValueError, OverflowError):
            pass
    return None, ''


def prepare_timed_resume(record):
    seconds, qualifier = saved_time(record)
    record.update(elapsed_s=0.0 if seconds is None else seconds,
                  elapsed_qualifier='≥' if seconds is None else qualifier)


def attempt_seconds(job, *, live=False):
    start = getattr(job, 'measurement_started', None)
    end = getattr(job, 'measurement_finished', None)
    if start is None:
        return None
    if end is None:
        if not live:
            return None
        end = time.monotonic()
    return max(0.0, end - start)


def save_elapsed(record, job):
    duration = attempt_seconds(job)
    if duration is None:
        return
    # Replaying one worker's completion must not count the attempt twice.
    if not hasattr(job, 'elapsed_before'):
        job.elapsed_before = record.get('elapsed_s', 0.0)
    record['elapsed_s'] = job.elapsed_before + duration


def clock_text(seconds, qualifier=''):
    if seconds is None:
        return '—'
    hours, rem = divmod(max(0, int(seconds)), 3600)
    minutes, secs = divmod(rem, 60)
    return f'{qualifier}{hours:02d}:{minutes:02d}:{secs:02d}'

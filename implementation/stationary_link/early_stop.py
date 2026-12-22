"""Fixed, non-overlapping checkpoints; only deadline-qualified responses count."""
DEFAULT_EARLY_STOP = dict(early_stop_enabled=False, early_stop_interval=50,
                          early_stop_success_threshold_percent=20)


def validate_early_stop(cfg):
    enabled = cfg.get('early_stop_enabled', False)
    interval = cfg.get('early_stop_interval', 50)
    threshold = cfg.get('early_stop_success_threshold_percent', 20)
    if type(enabled) is not bool:
        raise ValueError('early_stop_enabled must be boolean')
    if type(interval) is not int or interval < 1:
        raise ValueError('early_stop_interval must be a positive integer')
    if type(threshold) is not int or not 0 <= threshold <= 100:
        raise ValueError('early_stop_success_threshold_percent must be an integer 0..100')
    if enabled and interval > cfg['count']:
        raise ValueError('early_stop_interval cannot exceed count when enabled')


def checkpoint(cfg, attempts, successes):
    """Return the exact logged decision at a full-block boundary."""
    interval = cfg.get('early_stop_interval', 50)
    threshold = cfg.get('early_stop_success_threshold_percent', 20)
    if not cfg.get('early_stop_enabled', False):
        return None
    if attempts < interval or attempts % interval:
        return None
    if not 0 <= successes <= interval or attempts > cfg['count']:
        raise ValueError('invalid checkpoint counts')
    end = cfg['seq_start'] + attempts - 1
    # Integer comparison includes exact equality without floating-point rounding.
    met = 100 * successes <= threshold * interval
    return dict(attempts_completed=attempts, block_start_seq=end-interval+1,
                block_end_seq=end, block_attempts=interval,
                block_on_time=successes, block_success_percent=100*successes/interval,
                threshold_percent=threshold, threshold_met=met,
                stop=met and attempts < cfg['count'])

"""Shared endpoint loops; no ROS, no network control traffic, no movement."""
import time
from packet_codec import Parser, make_packet, payload_for, decode
from early_stop import checkpoint

NS = 1_000_000_000


def send(serial, log, cfg, direction, seq):
    payload = payload_for(direction, seq, cfg['dummy_bytes'])
    dest = cfg['pc_address'] if direction == 'up' else cfg['robot_address']
    raw = make_packet(dest, cfg['channel'], payload)
    log.event('tx_attempt', direction=direction, seq=seq,
              uart_hex=raw.hex(), uart_bytes=len(raw), payload_bytes=len(payload),
              internal_crlf_count=payload.count(b'\r\n'))
    t0 = time.perf_counter_ns()
    try:
        n = serial.write(raw)
    except Exception as exc:
        log.event('tx_error', direction=direction, seq=seq, error=repr(exc))
        raise
    t1 = time.perf_counter_ns()
    log.event('tx_result', direction=direction, seq=seq, tx_start_ns=t0,
              tx_end_ns=t1, written=n, expected=len(raw), ok=n == len(raw))
    if n != len(raw):
        raise IOError(f'partial UART write: {n}/{len(raw)}')
    return t0, t1


def read_frames(serial, parser, log, direction, cfg):
    t0 = time.perf_counter_ns()
    # A single nonblocking read per check; kernel availability is not RF arrival.
    n = serial.in_waiting
    raw = serial.read(n) if n else b''
    t1 = time.perf_counter_ns()
    if raw:
        log.event('rx_raw', direction=direction, read_start_ns=t0,
                  read_end_ns=t1, uart_hex=raw.hex(), uart_bytes=len(raw))
    for frame in parser.feed(raw):
        seq, err = (None, frame.error) if frame.error else decode(
            direction, frame.payload, cfg['dummy_bytes'])
        if err is None and not cfg['seq_start'] <= seq < cfg['seq_start'] + cfg['count']:
            err = 'out_of_range'
        t = time.perf_counter_ns()
        log.event('rx_frame', direction=direction, seq=seq, valid=err is None,
                  error=err, decoded_ns=t, payload_bytes=len(frame.payload),
                  uart_hex=frame.raw.hex(), rssi_raw=frame.rssi,
                  rssi_dbm=None if frame.rssi is None else frame.rssi - 256)
        if err is None:
            yield seq, t


def discard_before_start(serial, log):
    # Never silently flush bytes inside a trial. Keep discarded startup bytes.
    n = serial.in_waiting
    raw = serial.read(n) if n else b''
    if raw:
        log.event('startup_discard', uart_hex=raw.hex(), uart_bytes=len(raw))


def residual(parser, log, direction):
    data = parser.take_residual()
    if data:
        log.event('rx_residual', direction=direction, uart_hex=data.hex(), uart_bytes=len(data))


def robot(serial, log, cfg, start_delay=0):
    parser = Parser(cfg['rssi'])
    start, count = cfg['seq_start'], cfg['count']
    last = start + count - 1
    period = int(cfg['poll_s'] * NS)
    timeout = int(cfg['timeout_s'] * NS)
    sent, seen = {}, set()
    reason = 'interrupted'
    end_reason = 'completed'
    block_successes = 0
    try:
        if start_delay:
            print(f'Start in {start_delay:g} s (PC must be listening).', flush=True)
            time.sleep(start_delay)
        discard_before_start(serial, log)
        first = time.perf_counter_ns()
        log.event('trial_start', start_ns=first)
        tick = first + period
        current = start
        sent[current] = send(serial, log, cfg, 'up', current)[0]
        active = True
        drain_until = None
        while True:
            now = time.perf_counter_ns()
            completed = False
            if now >= tick:
                skipped = (now - tick) // period
                log.event('poll', scheduled_ns=tick, actual_ns=now, skipped=int(skipped))
                tick += (skipped + 1) * period
                for seq, t in read_frames(serial, parser, log, 'down', cfg):
                    if seq not in sent:
                        kind = 'unsent'
                    elif seq in seen:
                        kind = 'duplicate'
                    elif active and seq == current and t <= sent[seq] + timeout:
                        kind = 'on_time'
                        completed = True
                    else:
                        kind = 'late'
                    if seq in sent:
                        seen.add(seq)
                    log.event('response', seq=seq, classification=kind, decoded_ns=t,
                              rtt_ns=None if seq not in sent else t - sent[seq])
            now = time.perf_counter_ns()
            if active and (completed or now >= sent[current] + timeout):
                if not completed:
                    log.event('timeout', seq=current, deadline_ns=sent[current]+timeout)
                attempts = current - start + 1
                block_successes += int(completed)
                decision = checkpoint(cfg, attempts, block_successes)
                stop_early = bool(decision and decision['stop'])
                if decision is not None:
                    log.event('early_stop_check', **decision)
                    print(f"{attempts}/{count}: block {decision['block_on_time']}/{decision['block_attempts']} "
                          f"on time ({decision['block_success_percent']:g}%), "
                          f"{'early stop' if stop_early else 'complete' if current == last else 'continue'}",
                          flush=True)
                    block_successes = 0
                elif not cfg.get('early_stop_enabled', False) and attempts % 50 == 0:
                    print(f'{attempts}/{count} attempts finished', flush=True)
                if stop_early:
                    end_reason = 'early_stop'
                    log.event('early_stop', **decision)
                if current == last or stop_early:
                    active = False
                    log.event('active_end', end_ns=now)
                    drain_until = now + int(cfg['drain_s'] * NS)
                else:
                    previous = current
                    current += 1
                    if not completed:
                        log.event('restart', previous_seq=previous, seq=current)
                    sent[current] = send(serial, log, cfg, 'up', current)[0]
            if not active and time.perf_counter_ns() >= drain_until:
                # One final read at the end boundary, even if not a regular poll.
                for seq, t in read_frames(serial, parser, log, 'down', cfg):
                    kind = 'unsent' if seq not in sent else 'duplicate' if seq in seen else 'late'
                    if seq in sent: seen.add(seq)
                    log.event('response', seq=seq, classification=kind, decoded_ns=t,
                              rtt_ns=None if seq not in sent else t-sent[seq])
                reason = end_reason
                break
            wake = min(tick, sent[current]+timeout if active else drain_until)
            time.sleep(max(0, min(.005, (wake-time.perf_counter_ns())/NS)))
    except KeyboardInterrupt:
        reason = 'manual_stop'
    except Exception as exc:
        reason = 'error'
        log.event('error', error=repr(exc))
        raise
    finally:
        residual(parser, log, 'down')
        log.event('trial_end', reason=reason, end_ns=time.perf_counter_ns())
    return reason


def pc(serial, log, cfg, suppress=(), delay_seq=None, delay_s=0):
    parser = Parser(cfg['rssi'])
    seen = set()
    scheduled = []
    base_wait_s = cfg.get('pc_response_wait_s', 0.0)
    def respond(seq, rx_ns, pilot_extra_s, requested_wait_ns):
        t0, _ = send(serial, log, cfg, 'down', seq)
        log.event('pc_response', seq=seq, rx_decoded_ns=rx_ns, tx_start_ns=t0,
                  processing_ns=t0-rx_ns, configured_wait_s=base_wait_s,
                  pilot_extra_wait_s=pilot_extra_s, requested_wait_ns=requested_wait_ns)
    last = cfg['seq_start']+cfg['count']-1
    reason = 'interrupted'
    final_until = None
    try:
        discard_before_start(serial, log)
        log.event('listener_ready')
        print('PC ready; start robot. If robot finishes early or final uplink is lost, stop with Ctrl+C AFTER robot finishes (including drain).', flush=True)
        while True:
            for seq, t in read_frames(serial, parser, log, 'up', cfg):
                if seq in seen:
                    log.event('duplicate_uplink', seq=seq, decoded_ns=t)
                    continue
                seen.add(seq)
                if seq in suppress:
                    log.event('response_suppressed', seq=seq, pilot_only=True)
                else:
                    pilot_extra_s = delay_s if seq == delay_seq else 0.0
                    # Relative to valid decode on this host; no cross-host clock dependency.
                    requested_wait_ns = int(round((base_wait_s + pilot_extra_s)*NS))
                    if seq == delay_seq:
                        log.event('response_delayed', seq=seq, pilot_only=True, delay_s=delay_s)
                    if requested_wait_ns > 0:
                        due = t + requested_wait_ns
                        scheduled.append((due, seq, t, pilot_extra_s, requested_wait_ns))
                        log.event('response_scheduled', seq=seq, rx_decoded_ns=t, due_ns=due,
                                  configured_wait_s=base_wait_s, pilot_extra_wait_s=pilot_extra_s,
                                  requested_wait_ns=requested_wait_ns)
                    else:
                        respond(seq, t, pilot_extra_s, requested_wait_ns)
                if seq == last:
                    # Keep listening at least until robot's final timeout/drain could end.
                    final_until = time.perf_counter_ns()+int((cfg['timeout_s']+cfg['drain_s']+1)*NS)
            now = time.perf_counter_ns()
            for job in scheduled[:]:
                due, seq, t, pilot_extra_s, requested_wait_ns = job
                if now >= due:
                    respond(seq, t, pilot_extra_s, requested_wait_ns)
                    scheduled.remove(job)
            if final_until is not None and now >= final_until and not scheduled:
                reason = 'final_uplink_seen'
                break
            time.sleep(cfg['pc_poll_s'])
    except KeyboardInterrupt:
        reason = 'manual_stop'
    except Exception as exc:
        reason = 'error'
        log.event('error', error=repr(exc))
        raise
    finally:
        residual(parser, log, 'up')
        log.event('trial_end', reason=reason, end_ns=time.perf_counter_ns())
    return reason

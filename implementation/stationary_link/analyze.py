"""Pair logs by run ID and sequence; never subtract monotonic clocks across PCs."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from collections import Counter
from early_stop import checkpoint, validate_early_stop

NS=1e9


def read(path, role):
    with path.open(encoding='utf-8') as f: rows=[json.loads(x) for x in f if x.strip()]
    if not rows or rows[0]['event']!='session' or any(x['role']!=role for x in rows):
        raise ValueError(f'invalid {role} log')
    if any(b['mono_ns']<a['mono_ns'] for a,b in zip(rows,rows[1:])):raise ValueError('nonmonotonic log')
    return rows


def dist(vals):
    a=sorted(vals)
    if not a:return dict(n=0,min=None,mean=None,median=None,p95=None,max=None,sd=None)
    def q(p):
        j=(len(a)-1)*p;i=int(j);return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(j-i)
    return dict(n=len(a),min=a[0],mean=statistics.mean(a),median=statistics.median(a),p95=q(.95),max=a[-1],sd=statistics.stdev(a) if len(a)>1 else None)


def one(rows,event):
    a=[x for x in rows if x['event']==event]
    if len(a)!=1:raise ValueError(f'expected exactly one {event}; found {len(a)}')
    return a[0]


def events(rows,event): return [x for x in rows if x['event']==event]


def index_first(rows,key='seq'):
    out={}
    for x in rows:out.setdefault(x[key],x)
    return out


def intervals(rows):
    t=sorted(x['decoded_ns'] for x in rows)
    return [(b-a)/NS for a,b in zip(t,t[1:])]


def analyze(folder, confirm_coverage=False):
    r,p=read(folder/'robot.jsonl','robot'),read(folder/'pc.jsonl','pc')
    cfg=r[0]['config']
    if cfg!=p[0]['config']:raise ValueError('config mismatch')
    if r[0].get('version')!=p[0].get('version'):raise ValueError('endpoint version mismatch')
    ri,pi=one(r,'run_identity'),one(p,'run_identity')
    if ri['run_id']!=pi['run_id']:raise ValueError('run-id mismatch')
    re,pe=one(r,'trial_end'),one(p,'trial_end')
    one(p,'listener_ready')
    if re['reason'] not in ('completed','early_stop') or pe['reason'] not in ('manual_stop','final_uplink_seen') or events(r,'fatal') or events(p,'fatal'):
        raise ValueError('incomplete/error trial; preserve logs; do not use as completed trial')
    if not confirm_coverage:
        raise ValueError('Verify PC listened before first robot send and until robot finished (including drain); then use --confirm-coverage. Clocks are not synchronized.')
    rs,active_end=one(r,'trial_start'),one(r,'active_end')
    ua,da=events(r,'tx_attempt'),events(p,'tx_attempt')
    ut,dt=events(r,'tx_result'),events(p,'tx_result')
    def check_tx(a,t):
        if len(a)!=len(t) or any(not x['ok'] for x in t) or [x['seq'] for x in a]!=[x['seq'] for x in t] or len({x['seq'] for x in a})!=len(a):raise ValueError('invalid TX log')
    check_tx(ua,ut);check_tx(da,dt)
    validate_early_stop(cfg)
    planned=cfg['count']
    actual=len(ut)
    early_stopped=re['reason']=='early_stop'
    if not 1 <= actual <= planned or (early_stopped and actual >= planned) or (not early_stopped and actual != planned):
        raise ValueError('wrong attempted count for termination reason')
    expected=list(range(cfg['seq_start'],cfg['seq_start']+actual))
    if [x['seq'] for x in ut]!=expected:raise ValueError('wrong attempted range (must be consecutive prefix)')
    ui,di=index_first(ut),index_first(dt)
    uv=[x for x in events(p,'rx_frame') if x['valid']]
    dv=[x for x in events(r,'rx_frame') if x['valid']]
    u=index_first(x for x in uv if x['seq'] in ui)
    d=index_first(x for x in dv if x['seq'] in di)
    if not set(di)<=set(u):raise ValueError('PC sent response without logged valid uplink')
    resp=events(r,'response')
    timely={x['seq']:x for x in resp if x['classification']=='on_time' and x['seq'] in d}
    late={x['seq']:x for x in resp if x['classification']=='late' and x['seq'] in d}
    tout={x['seq'] for x in events(r,'timeout')}
    if set(timely)&tout or set(timely)|tout!=set(ui):raise ValueError('inconsistent cycle outcomes')
    if set(timely)|set(late)!=set(d):raise ValueError('inconsistent response log')
    # Recompute all scheduled checkpoints from independently logged outcomes.
    # The earliest triggering block must be the last attempted block.
    checks=[]
    if cfg.get('early_stop_enabled',False):
        interval=cfg['early_stop_interval']
        for end in range(interval,actual+1,interval):
            n=sum(seq in timely for seq in expected[end-interval:end])
            decision=checkpoint(cfg,end,n)
            checks.append(decision)
            if decision['stop'] and end!=actual:
                raise ValueError('run continued past an early-stop checkpoint')
    def same_decision(row,decision):
        return all(k in row and row[k]==v for k,v in decision.items())
    logged_checks=events(r,'early_stop_check')
    if len(logged_checks)!=len(checks) or any(not same_decision(row,d) for row,d in zip(logged_checks,checks)):
        raise ValueError('missing/inconsistent early-stop checkpoint log')
    triggered=bool(checks and checks[-1]['stop'])
    stop_events=events(r,'early_stop')
    if triggered != early_stopped or len(stop_events)!=int(early_stopped) or (early_stopped and not same_decision(stop_events[0],checks[-1])):
        raise ValueError('invalid early-stop decision or termination reason')
    prefix=set(expected[:50])
    down_prefix=set(di)&prefix
    first_50=dict(attempts=len(prefix),complete_50=len(prefix)==50,
                  on_time=len(prefix&set(timely)),on_time_percent=100*len(prefix&set(timely))/len(prefix),
                  up_received=len(prefix&set(u)),up_pdr_percent=100*len(prefix&set(u))/len(prefix),
                  down_sent=len(down_prefix),down_received=len(prefix&set(d)),
                  down_pdr_percent=100*len(prefix&set(d))/len(down_prefix) if down_prefix else None)
    duration=(re['end_ns']-ut[0]['tx_start_ns'])/NS
    active=(active_end['end_ns']-ut[0]['tx_start_ns'])/NS
    if duration<active or active<=0:raise ValueError('invalid trial window')
    up_intervals,down_intervals=intervals(list(u.values())),intervals(list(d.values()))
    timely_intervals=intervals(list(timely.values()))
    proc=events(p,'pc_response')
    def direction(t,rx,allrx,base,raw_events):
        n=len(rx);N=len(t)
        return dict(tx_attempts=N,valid_unique_rx=n,unmatched=N-n,pdr_percent=100*n/N if N else None,
                    duplicate_valid_rx=sum(x['seq'] in t for x in allrx)-n,
                    valid_unmatched_rx=sum(x['seq'] not in t for x in allrx),
                    payload_goodput_bps=8*sum(x['payload_bytes'] for x in rx.values())/active,
                    base_payload_goodput_bps=8*n*base/active,rx_rate_hz=n/active,
                    observation_payload_goodput_bps=8*sum(x['payload_bytes'] for x in rx.values())/duration,
                    observation_base_payload_goodput_bps=8*n*base/duration,observation_rx_rate_hz=n/duration,
                    on_time_cycle_payload_goodput_bps=8*sum(rx[seq]['payload_bytes'] for seq in timely)/active,
                    on_time_cycle_rx_rate_hz=len(timely)/active,
                    rssi_dbm=dist([x['rssi_dbm'] for x in rx.values() if x['rssi_dbm'] is not None]),
                    invalid_frames=dict(Counter(x['error'] for x in raw_events if not x['valid'])))
    summary=dict(analysis_version='0.2.2',endpoint_version=r[0].get('version'),run_id=ri['run_id'],config=cfg,pilot_faults=bool(ri['pilot_faults'] or pi['pilot_faults']),
        coverage_operator_confirmed=True,pc_end_reason=pe['reason'],robot_end_reason=re['reason'],
        planned_attempts=planned,actual_attempts=actual,early_stopped=early_stopped,
        early_stop_checkpoints=checks,first_50=first_50,active_duration_s=active,
        observation_duration_s=duration,up=direction(ui,u,uv,22,events(p,'rx_frame')),
        down=direction(di,d,dv,4,events(r,'rx_frame')),
        cycle=dict(on_time=len(timely),on_time_percent=100*len(timely)/len(ui),timeout=len(tout),
                   late_matched=len(late),restarts=len(events(r,'restart')),
                   rtt_s=dist([x['rtt_ns']/NS for x in timely.values()]),
                   late_rtt_s=dist([x['rtt_ns']/NS for x in late.values()]),
                   on_time_response_rate_hz=len(timely)/active,
                   on_time_interval_s=dist(timely_intervals)),
        up_interval_s=dist(up_intervals),down_interval_s=dist(down_intervals),
        up_intervals_over_1s=sum(x>1 for x in up_intervals),down_intervals_over_1s=sum(x>1 for x in down_intervals),
        pc_processing_s=dist([x['processing_ns']/NS for x in proc]),
        pc_response_wait_s=cfg.get('pc_response_wait_s', 0.0),
        pc_response_requested_wait_s=dist([x['requested_wait_ns']/NS for x in proc if 'requested_wait_ns' in x]),
        pc_response_wait_overshoot_s=dist([(x['processing_ns']-x['requested_wait_ns'])/NS for x in proc if 'requested_wait_ns' in x]),
        robot_write_api_s=dist([(x['tx_end_ns']-x['tx_start_ns'])/NS for x in ut]),
        pc_write_api_s=dist([(x['tx_end_ns']-x['tx_start_ns'])/NS for x in dt]),
        poll_lateness_s=dist([(x['actual_ns']-x['scheduled_ns'])/NS for x in events(r,'poll')]),
        skipped_polls=sum(x['skipped'] for x in events(r,'poll')),
        startup_discard_bytes=sum(x['uart_bytes'] for x in events(r,'startup_discard')+events(p,'startup_discard')),
        residual_bytes=sum(x['uart_bytes'] for x in events(r,'rx_residual')+events(p,'rx_residual')),
        internal_crlf_count=sum(x['internal_crlf_count'] for x in ua+da),
        notes=['Host-level application PDR; unmatched is not proven RF loss.',
               'Primary goodput/rate: all matched unique receptions (including late within observation) divided by robot first-write to active_end; trial-cohort normalization, NOT a strict active-window receive rate. Observation-prefixed values include drain in denominator.',
               'On-time-cycle goodput/rate restricts both directions to cycles completed before deadline and uses active duration. Up/down PDR retains all matched receptions. PC capture coverage operator-confirmed; no cross-host timestamp subtraction.',
               'Only on-time matched responses enter primary RTT. Late matches count toward PDR.',
               'RSSI is conditional on valid reception. No SNR or one-way delay.',
               'Pilot faults are excluded from main experiments.',
               'Configured PC response wait is a host-side minimum from decode to write start, not RF turnaround. Actual processing includes waiting, scheduler and logging. Legacy logs have no requested-wait events.',
               'Adaptive stop is an operational criterion, not proof of link unavailability. All metrics use actual attempts; no unattempted sequence is counted as a loss.',
               'first_50: fixed prefix for comparison; directional PDR includes matched late receptions within each run observation window.'])
    # Per-sequence output retains raw host timestamps, no cross-host subtraction.
    rows=[]
    for seq in expected:
        rows.append(dict(seq=seq,up_tx_ns=ui[seq]['tx_start_ns'],up_rx_ns=u.get(seq,{}).get('decoded_ns'),
          down_tx_ns=di.get(seq,{}).get('tx_start_ns'),down_rx_ns=d.get(seq,{}).get('decoded_ns'),
          up_received=seq in u,down_sent=seq in di,down_received=seq in d,
          up_rssi_dbm=u.get(seq,{}).get('rssi_dbm'),down_rssi_dbm=d.get(seq,{}).get('rssi_dbm'),
          timeout=seq in tout,response='on_time' if seq in timely else 'late' if seq in late else 'unmatched',
          rtt_s=timely[seq]['rtt_ns']/NS if seq in timely else None,late_rtt_s=late[seq]['rtt_ns']/NS if seq in late else None))
    return summary,rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder',type=Path);ap.add_argument('--confirm-coverage',action='store_true')
    args=ap.parse_args()
    try:s,rows=analyze(args.folder,args.confirm_coverage)
    except (ValueError,KeyError,OSError) as e:ap.error(str(e))
    (args.folder/'summary.json').write_text(json.dumps(s,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    with (args.folder/'packets.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(json.dumps(s,ensure_ascii=False,indent=2,allow_nan=False))

if __name__=='__main__':main()

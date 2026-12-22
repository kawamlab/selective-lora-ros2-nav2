"""One trial per invocation. Run PC first, then robot, with identical config."""
import argparse
import json
import math
import re
from pathlib import Path
from communication_logger import Logger
from lora import open_serial
from endpoints import robot, pc
from packet_codec import PAYLOADS
from early_stop import DEFAULT_EARLY_STOP, validate_early_stop

DEFAULT = dict(baud=9600, poll_s=.2, pc_poll_s=.002, pc_response_wait_s=0., timeout_s=2., drain_s=2.,
               dummy_bytes=0, count=500, seq_start=1, rssi=True,
               robot_address=2, pc_address=0, channel=2, distance_m=None,
               experiment='E1-A', condition_note='', environment=None, site=None, repetition=None,
               **DEFAULT_EARLY_STOP)


def validate(cfg):
    if set(cfg) != set(DEFAULT):
        raise ValueError('unknown/missing config keys: '+str(set(cfg)^set(DEFAULT)))
    for k in ('baud','count','seq_start','robot_address','pc_address','channel','dummy_bytes'):
        if type(cfg[k]) is not int: raise ValueError(k+' must be integer')
    if cfg['baud'] not in (1200,2400,4800,9600,19200,38400,57600,115200):
        raise ValueError('unsupported baud')
    if cfg['dummy_bytes'] not in PAYLOADS: raise ValueError('unsupported dummy_bytes')
    if not 1 <= cfg['seq_start'] <= cfg['seq_start']+cfg['count']-1 <= 9999:
        raise ValueError('sequence range must fit 0001..9999')
    for k in ('poll_s','pc_poll_s','timeout_s','drain_s'):
        if not isinstance(cfg[k],(float,int)) or not math.isfinite(cfg[k]) or cfg[k]<=0:
            raise ValueError(k+' must be finite and positive')
    wait = cfg['pc_response_wait_s']
    if type(wait) not in (int,float) or not math.isfinite(wait) or not 0 <= wait < cfg['timeout_s']:
        raise ValueError('pc_response_wait_s must be finite, nonnegative and less than timeout_s')
    if cfg['poll_s'] < .001 or cfg['pc_poll_s'] < .001 or cfg['timeout_s'] <= cfg['poll_s']:
        raise ValueError('invalid poll/timeout settings')
    if cfg['drain_s'] < cfg['poll_s']: raise ValueError('drain must cover one poll')
    if type(cfg['rssi']) is not bool: raise ValueError('rssi must be boolean')
    if not (0<=cfg['channel']<=30 and 0<=cfg['robot_address']<65535 and 0<=cfg['pc_address']<65535 and cfg['robot_address']!=cfg['pc_address']):
        raise ValueError('invalid addresses/channel for this experiment')
    if cfg['distance_m'] is not None and (not isinstance(cfg['distance_m'],(float,int)) or not math.isfinite(cfg['distance_m']) or cfg['distance_m']<0): raise ValueError('invalid distance')
    if cfg['environment'] not in (None, 'LoS', 'NLoS'): raise ValueError('invalid environment')
    if cfg['site'] is not None and (not isinstance(cfg['site'],str) or not cfg['site'].strip()): raise ValueError('invalid site')
    if cfg['repetition'] is not None and (type(cfg['repetition']) is not int or cfg['repetition'] < 1): raise ValueError('invalid repetition')
    if not isinstance(cfg['condition_note'],str): raise ValueError('invalid condition_note')
    validate_early_stop(cfg)
    return cfg


def main(forced_role=None):
    ap=argparse.ArgumentParser(description=__doc__)
    if forced_role is None: ap.add_argument('role',choices=['robot','pc'])
    ap.add_argument('--port',required=True,help='e.g. /dev/ttyUSB0 or COM5')
    ap.add_argument('--run-id',required=True,help='same unique trial name on both PCs')
    ap.add_argument('--config',type=Path,required=True)
    ap.add_argument('--out',type=Path,default=Path('logs'))
    for key in ('baud','count','seq_start','dummy_bytes'):
        ap.add_argument('--'+key.replace('_','-'),type=int)
    for key in ('poll_s','timeout_s','distance_m','pc_response_wait_s'):
        ap.add_argument('--'+key.replace('_','-'),type=float)
    ap.add_argument('--environment', choices=['LoS','NLoS'])
    ap.add_argument('--site')
    ap.add_argument('--repetition',type=int)
    ap.add_argument('--no-rssi',action='store_true')
    ap.add_argument('--start-delay',type=float,default=0,help='robot only; seconds before first send')
    ap.add_argument('--pilot-suppress',type=int,nargs='*',default=[],help='PC only; intentionally omit these responses')
    ap.add_argument('--pilot-delay-seq',type=int)
    ap.add_argument('--pilot-delay-s',type=float,default=0)
    args=ap.parse_args()
    role=forced_role or args.role
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,79}',args.run_id): ap.error('invalid run-id')
    if args.config.parent.name in ('e1a', 'e1a_retest') and args.config.stem != args.run_id:
        ap.error('use the trial config filename stem as --run-id')
    cfg={**DEFAULT, **json.loads(args.config.read_text(encoding='utf-8'))}
    for key in ('baud','count','seq_start','dummy_bytes','poll_s','timeout_s','distance_m','pc_response_wait_s','environment','site','repetition'):
        val=getattr(args,key)
        if val is not None: cfg[key]=val
    if args.no_rssi: cfg['rssi']=False
    try: validate(cfg)
    except ValueError as exc: ap.error(str(exc))
    pilot=bool(args.pilot_suppress or args.pilot_delay_seq is not None)
    if role=='robot' and pilot: ap.error('pilot faults are PC-only')
    if role=='pc' and args.start_delay: ap.error('start-delay is robot-only')
    for v in (args.start_delay,args.pilot_delay_s):
        if not math.isfinite(v) or v<0: ap.error('delay must be nonnegative and finite')
    if pilot and not all(cfg['seq_start']<=s<cfg['seq_start']+cfg['count'] for s in args.pilot_suppress+([args.pilot_delay_seq] if args.pilot_delay_seq is not None else [])):ap.error('pilot sequence outside run range')
    if args.pilot_delay_seq in args.pilot_suppress:ap.error('cannot delay and suppress same sequence')
    folder=args.out/args.run_id
    path=folder/(role+'.jsonl')
    print(json.dumps(cfg,ensure_ascii=False,indent=2),flush=True)
    print(f'Log: {path}',flush=True)
    log=Logger(path,role,cfg,args.port)
    log.event('run_identity',run_id=args.run_id,pilot_faults=pilot,
              pilot_suppress=args.pilot_suppress,pilot_delay_seq=args.pilot_delay_seq,
              pilot_delay_s=args.pilot_delay_s)
    ser=None
    try:
        ser=open_serial(args.port,cfg['baud'])
        reason=robot(ser,log,cfg,args.start_delay) if role=='robot' else pc(ser,log,cfg,args.pilot_suppress,args.pilot_delay_seq,args.pilot_delay_s)
        print('Finished:',reason,flush=True)
        return 0 if reason in ('completed','early_stop','final_uplink_seen','manual_stop') else 1
    except Exception as exc:
        log.event('fatal',error=repr(exc))
        raise
    finally:
        if ser is not None: ser.close()
        log.close()

if __name__=='__main__':
    raise SystemExit(main())

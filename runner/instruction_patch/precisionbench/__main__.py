"""python -m precisionbench --help"""
from .evaluation import *

def subset(p):
    p.add_argument('--case',action='append',dest='ids',help='repeat to name a fixed group')
    p.add_argument('--split',choices=('dev','val','test','stress'))
    p.add_argument('--task')
    p.add_argument('--arm',choices=('ac','l5','piper','panda'))
    p.add_argument('--station',type=int,choices=range(1,16))
    p.add_argument('--primary',action='store_true')

def main():
    import argparse
    p=argparse.ArgumentParser(description='PrecisionBench '+VERSION)
    sub=p.add_subparsers(dest='op',required=True)
    sub.add_parser('list',help='show public task identifiers')
    a=sub.add_parser('cases',help='show or export the fixed roster');subset(a)
    a.add_argument('--csv',type=Path)
    a=sub.add_parser('replay',help='fresh independent physics and observations')
    a.add_argument('episode',type=Path)
    a.add_argument('--skip-render',action='store_true',help='diagnostics only')
    a=sub.add_parser('run',help='roll out a trusted agent or a built-in diagnostic');subset(a)
    a.add_argument('folder',type=Path)
    a.add_argument('--agent',required=True,help='module:factory, hold or route')
    a.add_argument('--label',required=True,help='method identifier including version')
    for name,default in asdict(Track()).items():
        a.add_argument('--'+name.replace('_','-'),type=type(default),default=default)
    a=sub.add_parser('grade',help='verify a submission with fresh physics and image replay')
    a.add_argument('folder',type=Path);a.add_argument('output',type=Path)
    opts=p.parse_args()
    if opts.op=='list':
        for j,(t,s)in enumerate(BY_NAME.items(),1):
            print(f'{j:02}',f'{s.index:02}',s.code,s.side,'*'if t==s.primary else'-',s.role(t),t,s.title)
    if opts.op=='replay':
        v=replay(opts.episode,render=not opts.skip_render)
        with np.load(opts.episode,allow_pickle=False)as z:q=json.loads(str(z['report']))
        print(json.dumps(dict(**v,task=q['config']['task'],start=q['config']['protocol']['start'],
            strict=q['metrics']['strict'],fault=q['metrics'].get('fault'),
            retained=q['metrics'].get('inserted_and_retained')),ensure_ascii=False))
    if opts.op=='grade':
        y=grade(opts.folder,opts.output)
        print('checked',y['counts'],'unexpected',y['extra'],'probe',y['diagnostic'])
        if not y['all_requested_verified']:raise SystemExit(2)
    if opts.op in ('cases','run'):
        cases=select(**{k:getattr(opts,k)for k in ('ids','split','arm','station','primary','task')})
        if opts.op=='cases':
            if opts.csv:records(opts.csv,[line(c)for c in cases])
            else:
                for c in cases:print(c.key,c.task,c.start,c.split,c.seed,c.layout,c.variant,c.paired or'-')
            print(Counter(c.split for c in cases))
        else:
            track=Track(**{k:getattr(opts,k)for k in asdict(Track())})
            if opts.agent in ('hold','route'):
                require(0<track.probe<=5 and track.observation!='rgb','hold and route are 1-5 tick diagnostic probes using proprioception')
            execute(opts.folder,cases,track,opts.agent,opts.label)
if __name__=='__main__':main()

"""Standalone educational comparison inspired by Team B3's heading-aware A*.
This is a point-grid connection experiment, not the full robot coverage planner.
Run from any directory: python experiments/compare_search.py
"""
from collections import deque
from heapq import heappush, heappop
from itertools import count
from pathlib import Path
from statistics import median
from time import perf_counter
import csv
import platform
import json

ROOT = Path(__file__).resolve().parents[1]
DIRS = ((-1,0),(0,1),(1,0),(0,-1))
STEP = 0.15 / 0.25
TURN = 1.0


def neighbors(grid, p):
    for h, (dr, dc) in enumerate(DIRS):
        q = (p[0]+dr,p[1]+dc)
        if 0 <= q[0] < len(grid) and 0 <= q[1] < len(grid[0]) and grid[q[0]][q[1]] != '#':
            yield q, h


def turns(a,b):
    return 0 if a == -1 else min(abs(a-b),4-abs(a-b))


def restore(parent, state):
    route = [state]
    while state in parent:
        state = parent[state]
        route.append(state)
    return list(reversed(route))


def bfs(grid,start,goal):
    queue = deque([start]); seen = {start}; parent = {}; expanded = 0
    while queue:
        p = queue.popleft(); expanded += 1
        if p == goal:
            return restore(parent,p),expanded
        for q,_ in neighbors(grid,p):
            if q not in seen:
                seen.add(q); parent[q] = p; queue.append(q)
    raise ValueError('unreachable')


def weighted(grid,start,goal,heuristic):
    def estimate(p):
        return STEP*(abs(p[0]-goal[0])+abs(p[1]-goal[1])) if heuristic else 0
    initial=(start,-1); serial=count(); best={initial:0.0}; parent={}
    heap=[(estimate(start),0.0,next(serial),initial)]; expanded=0
    while heap:
        _,g,_,state=heappop(heap)
        if g > best[state]+1e-9:
            continue
        p,h=state; expanded+=1
        if p==goal:
            return [s[0] for s in restore(parent,state)],expanded
        for q,k in neighbors(grid,p):
            nxt=(q,k); cost=g+STEP+TURN*turns(h,k)
            if cost+1e-9<best.get(nxt,float('inf')):
                best[nxt]=cost; parent[nxt]=state
                heappush(heap,(cost+estimate(q),cost,next(serial),nxt))
    raise ValueError('unreachable')


def metrics(grid,route,start,goal):
    assert route[0]==start and route[-1]==goal
    h=-1; nturn=0
    for p,q in zip(route,route[1:]):
        valid=dict(neighbors(grid,p)); assert q in valid
        k=valid[q]; nturn+=turns(h,k); h=k
    steps=len(route)-1
    return steps,nturn,round(steps*STEP+nturn*TURN,6)


def make_grid(n,kind):
    grid=[['.']*n for _ in range(n)]
    if kind=='alternating_walls':
        for i,c in enumerate(range(4,n-2,6)):
            gap=n-2 if i%2==0 else 1
            for r in range(n):
                if r!=gap: grid[r][c]='#'
    return [''.join(row) for row in grid]


def draw_chart(rows, out):
    """Plot paired reductions in state expansions from the benchmark rows."""
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 340" width="800" height="340">',
           '<rect width="800" height="340" fill="#f6f9fc" rx="12"/>',
           '<g font-family="Arial, sans-serif" fill="#152e47">',
           '<text x="30" y="39" font-size="23" font-weight="bold">How much search does A* avoid?</text>',
           '<text x="30" y="66" font-size="16">Reduction in expanded states relative to Dijkstra (%)</text>']
    for i in range(5):
        x = 190 + 130*i
        svg.append(f'<path d="M{x} 92V301" stroke="#cbd5e1"/><text x="{x}" y="322" text-anchor="middle" font-size="14">{i*25}%</text>')
    data = [r for r in rows if r['algorithm'] != 'BFS']
    for i, (d,a) in enumerate(zip(data[::2],data[1::2])):
        y = 94 + i*33 + (12 if i>=3 else 0)
        label,color = ('Open','#2563ad') if i<3 else ('Walls','#087d78')
        pct = 100*(1-a['expanded_states']/d['expanded_states'])
        w = pct*5.2
        n = d['size']
        svg.append(f'<text x="30" y="{y+16}" font-size="16">{label}  {n} × {n}</text>'
                   f'<rect x="190" y="{y}" width="{w:.2f}" height="21" fill="{color}" rx="3"/>'
                   f'<text x="{200+w:.2f}" y="{y+16}" font-size="16">{pct:.1f}%</text>')
    (out/'expansions.svg').write_text('\n'.join(svg+['</g></svg>']),encoding='utf-8')


def main():
    from datetime import datetime, timezone
    started = datetime.now(timezone.utc).isoformat()
    samples = []
    rows=[]
    solvers={'BFS':bfs,'Dijkstra':lambda g,s,t:weighted(g,s,t,False),'A*':lambda g,s,t:weighted(g,s,t,True)}
    for kind in ['open','alternating_walls']:
        for size in [12,24,48]:
            grid=make_grid(size,kind); start=(1,1); goal=(size-2,size-2)
            costs={}
            for name,solver in solvers.items():
                durations=[]
                for _ in range(5):
                    t=perf_counter(); route,expanded=solver(grid,start,goal); durations.append((perf_counter()-t)*1000)
                    steps,nturn,cost=metrics(grid,route,start,goal)
                    samples.append([kind,size,name,len(durations),durations[-1]])
                costs[name]=cost
                rows.append(dict(map=kind,size=size,algorithm=name,steps=steps,quarter_turns=nturn,estimated_seconds=cost,expanded_states=expanded,median_ms=round(median(durations),4)))
            assert abs(costs['Dijkstra']-costs['A*']) < 1e-6
            assert costs['A*'] <= costs['BFS']+1e-6
    # Small exhaustive reference: all simple paths on an open 3x3 point grid.
    grid=make_grid(3,'open'); start=(0,0); goal=(2,2); costs=[]
    def visit(p,path):
        if p==goal:
            costs.append(metrics(grid,path,start,goal)[2]); return
        for q,_ in neighbors(grid,p):
            if q not in path: visit(q,path+[q])
    visit(start,[start]); route,_=weighted(grid,start,goal,True)
    assert metrics(grid,route,start,goal)[2]==min(costs)
    out=ROOT/'results'; out.mkdir(exist_ok=True)
    with (out/'search_comparison.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    env={'python':platform.python_version(),'platform':platform.platform(),'processor':platform.processor(),'repeats':5,'step_seconds':STEP,'quarter_turn_seconds':TURN,'tiny_exhaustive_paths':len(costs),'tiny_exhaustive_best_seconds':min(costs)}
    env.update(start_utc=started, architecture=platform.machine(),
               implementation=platform.python_implementation(), timer='time.perf_counter')
    if platform.system() == 'Windows':
        import winreg
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DESCRIPTION\System\CentralProcessor\0') as key:
            env['cpu_model'] = winreg.QueryValueEx(key, 'ProcessorNameString')[0].strip()
    with (out/'timings.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['map','size','algorithm','repeat','elapsed_ms'])
        writer.writerows(samples)
    draw_chart(rows,out)
    (out/'environment.json').write_text(json.dumps(env,indent=2)+'\n',encoding='utf-8')
    lines=['# Search comparison results','',f"Environment: {env['platform']}; Python {env['python']}. Five runs per case; median wall time.",'','| Map | Size | Algorithm | Steps | Quarter-turns | Estimated seconds | Expanded states | Median ms |','|---|---:|---|---:|---:|---:|---:|---:|']
    for r in rows:
        lines.append('| '+' | '.join(str(v) for v in r.values())+' |')
    lines+=['',f"Small exhaustive check: {len(costs)} simple paths on the open 3×3 grid; best cost {min(costs):.2f} s. A* matches.",'','All six Dijkstra/A* cost comparisons agree. A* never exceeds the BFS route cost under the common time model. BFS counts position expansions; weighted searches count position-heading expansions, so those counts are not directly equivalent.']
    (out/'search_results.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    readme=ROOT/'README.md'
    if readme.exists():
        import re
        selected=[r for r in rows if r['algorithm'] != 'BFS']
        table=['| Map | Size | Dijkstra states | A* states | Weighted cost (s) | Dijkstra median ms | A* median ms |','|---|---:|---:|---:|---:|---:|---:|']
        for i in range(0,len(selected),2):
            d,a=selected[i:i+2]
            table.append(f"| {d['map']} | {d['size']} | {d['expanded_states']} | {a['expanded_states']} | {a['estimated_seconds']} | {d['median_ms']} | {a['median_ms']} |")
        block='\n'.join(['<!-- measured:start -->',f"Latest recorded run: Python {env['python']}, {env['platform']} (five repeats).",'',*table,'',f"Exhaustive 3×3 reference: {len(costs)} simple paths; minimum cost {min(costs):.2f} s, matched by A*.",'<!-- measured:end -->'])
        source=readme.read_text(encoding='utf-8')
        source=re.sub(r'<!-- measured:start -->.*?<!-- measured:end -->',lambda _:block,source,flags=re.S)
        readme.write_text(source,encoding='utf-8')
    print('\n'.join(lines))

if __name__=='__main__': main()

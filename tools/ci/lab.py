"""lab.py groups|pack|run|table: the steps of the lab workflow. Inputs come only from the environment."""
import glob, json, os, re, shlex, shutil, statistics, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

E = os.environ


def seeds(s):
    out = []
    for part in s.split(','):
        a, _, b = part.strip().partition('-')
        out += range(int(a), int(b or a) + 1)
    return out[:80]


def groups():
    s = seeds(E['SEEDS'])
    print('groups=' + json.dumps(['-'.join(map(str, s[i:i + 4])) for i in range(0, len(s), 4)]))


def pack():
    shutil.rmtree('../lab', ignore_errors=True)
    os.makedirs('../lab')
    names = []
    for i, p in enumerate(x for x in open('cp.txt').read().split(';') if os.path.exists(x)):
        name = f'{i:03d}-' + (os.path.basename(p) if os.path.isfile(p) else 'classes')
        (shutil.copy if os.path.isfile(p) else shutil.copytree)(p, '../lab/' + name)
        names.append(name)
    open('../lab/cp.txt', 'w').write('\n'.join(names))


def one(seed):
    root = os.getcwd()
    cp = os.pathsep.join(f'{root}/lab/{n}' for n in open('lab/cp.txt').read().split('\n'))
    cmd = ['java', '-Xmx3g', '-Dqb.timing=report', *shlex.split(E['FLAGS'])]
    # the ball check needs a recording, kept only when asked for
    keep = 'out' if E.get('REC') == 'true' else 'tmp-rec'
    os.makedirs(keep, exist_ok=True)
    cmd.append(f'-Drec={root}/{keep}/s{seed}.wpilog')
    cmd += ['-cp', cp, 'org.firstinspires.ftc.teamcode.sim.auto.' + E['CLS'],
            *shlex.split(E['ARGS'].replace('{s}', str(seed)))]
    with open(f'out/s{seed}.txt', 'w') as f:
        try:
            return subprocess.run(cmd, cwd='QueenBee/TeamCode', stdout=f, stderr=subprocess.STDOUT, timeout=1500).returncode
        except subprocess.TimeoutExpired:
            f.write('\nTIMEOUT\n')
            return 1


def run():
    os.makedirs('out', exist_ok=True)
    with ThreadPoolExecutor(4) as ex:
        codes = list(ex.map(one, map(int, E['GROUP'].split('-'))))
    print('exit codes', codes)
    sys.exit(any(codes))


def penalty(fouls):
    """Manual TU16: 20 a MATCH for a rule broken again after its warning, 20 per G410 ball and G421 PIN. G408 and G409
    only bring a YELLOW CARD, and G405 counts balls swept out by driving, which is no foul."""
    n = {r: int(x) for r, x in re.findall(r'(G4\d\d) x(\d+)', fouls)}
    return 20 * (n.get('G410', 0) + n.get('G421', 0) + sum(n.get(r, 0) > 1 for r in ('G403', 'G404', 'G407', 'G417', 'G418', 'G420')))


def table():
    rows, bad = [], []
    for p in sorted(glob.glob('out/s*.txt'), key=lambda x: int(re.search(r's(\d+)', x)[1])):
        t = open(p, errors='replace').read()
        seed = int(re.search(r's(\d+)\.txt', p)[1])
        full = re.findall(r'^FULL .*?: ([\d.]+) points = (\d+) TIPs \((\d+) in AUTO\).*?AUTO PARK (\w+), PARK (\w+) \| made (\d+)/(\d+).*?\| fouls (.*)$', t, re.M)
        if not full:
            bad.append((seed, (t.strip().splitlines() or ['no output'])[-1][:160]))
            continue
        f = full[-1]
        late = re.search(r'settled in the transition.*?: (\d+)', t)
        waste = re.search(r'^WASTE (\d+) of', t, re.M)
        over = re.search(r'^PARK overshoot (\d+) mm', t, re.M)
        ball = re.search(r'BALL CHECK.*?: (\d+) jumps.*?; (\d+) overlaps.*?worst ([\d.]+)', t)
        rows.append([seed, float(f[0]), int(f[1]), int(f[2]) + int(late[1] if late else 0), f[3], f[4], int(f[5]), int(f[6]),
                     int(waste[1]) if waste else -1, int(over[1]) if over else -1, '/'.join(ball.groups()) if ball else '-', f[7].strip()])
    print(f"LAB {E['CLS']} {E['ARGS']} {E['FLAGS']} seeds {E['SEEDS']}\n")
    print('| seed | points | TIPs | AUTO TIPs | AUTO PARK | PARK | made | shots | wasted | overshoot mm | jumps/overlaps/worst mm | fouls |')
    print('|' + '---|' * 12)
    for r in rows:
        print('| ' + ' | '.join(map(str, r)) + ' |')
    if rows:
        pts = [r[1] for r in rows]
        n = len(rows)
        sd = statistics.stdev(pts) if n > 1 else 0.0
        print(f'\nSUMMARY n {n} | points mean {statistics.mean(pts):.1f} (+-{2 * sd / n ** .5:.1f}) median {statistics.median(pts):.0f} '
              f'worst {min(pts):.0f} best {max(pts):.0f} | TIPs {sum(r[2] for r in rows) / n:.2f} | AUTO TIPs {sum(r[3] for r in rows) / n:.2f} '
              f'(3 or more: {sum(r[3] >= 3 for r in rows)}, 2: {sum(r[3] == 2 for r in rows)}) | AUTO PARK {sum(r[4] == "true" for r in rows)}/{n} '
              f'| PARK {sum(r[5] == "true" for r in rows)}/{n} | make {sum(r[6] for r in rows) / max(1, sum(r[7] for r in rows)):.3f} '
              f'| wasted {sum(max(0, r[8]) for r in rows)} | MATCHES WITH FOULS {sum(r[11] != "none" for r in rows)}/{n}; points without them: '
              f'{statistics.mean([r[1] for r in rows if r[11] == "none"] or [0]):.1f} | NET {sum(r[1] - penalty(r[11]) for r in rows) / n:.1f} | NET, every G407 at 20: {sum(r[1] - penalty(r[11]) - 20 * ('G407 x1' in re.findall(r'G407 x[0-9]+', r[11])) for r in rows) / n:.1f}')
    for b in bad:
        print('NO RESULT seed', *b)
    if not rows:
        sys.exit(1)


{'groups': groups, 'pack': pack, 'run': run, 'table': table}[sys.argv[1]]()

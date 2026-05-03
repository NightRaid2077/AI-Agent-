"""
油桶爆破 - 关卡物理模拟验证 v2
通过迭代优化找到每关的最佳布局和策略
"""
import math
import itertools

# Physics constants
FRICTION = 0.997
GRAVITY = 0.05
RESTITUTION = 0.65
EXPLOSION_FORCE = 28
EXPLOSION_RADIUS = 300
MIN_VELOCITY = 0.05
WALL_BOUNCE = 0.55
BALL_RADIUS = 15
DESIGN_W = 1200
DESIGN_H = 600
CHAIN_DIST = 180

def dist(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

class Ball:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.vx = 0.0
        self.vy = 0.0

    @property
    def speed(self):
        return math.sqrt(self.vx**2 + self.vy**2)

    def update(self):
        self.vy += GRAVITY
        self.vx *= FRICTION
        self.vy *= FRICTION
        self.x += self.vx
        self.y += self.vy

def wall_collision(ball, walls):
    for wall in walls:
        left = wall['x']
        right = wall['x'] + wall['w']
        top = wall['y']
        bottom = wall['y'] + wall['h']

        cx = clamp(ball.x, left, right)
        cy = clamp(ball.y, top, bottom)
        dx = ball.x - cx
        dy = ball.y - cy
        d = math.sqrt(dx*dx + dy*dy)

        if 0 < d < BALL_RADIUS:
            nx = dx / d
            ny = dy / d
            overlap = BALL_RADIUS - d
            ball.x += nx * overlap
            ball.y += ny * overlap

            dot = ball.vx * nx + ball.vy * ny
            if dot < 0:
                ball.vx -= (1 + RESTITUTION) * dot * nx
                ball.vy -= (1 + RESTITUTION) * dot * ny
                ball.vx *= WALL_BOUNCE
                ball.vy *= WALL_BOUNCE

    if ball.x < BALL_RADIUS:
        ball.x = BALL_RADIUS
        ball.vx *= -WALL_BOUNCE
    if ball.x > DESIGN_W - BALL_RADIUS:
        ball.x = DESIGN_W - BALL_RADIUS
        ball.vx *= -WALL_BOUNCE
    if ball.y < BALL_RADIUS:
        ball.y = BALL_RADIUS
        ball.vy *= -WALL_BOUNCE

def apply_explosion(barrel_pos, ball):
    d = dist(barrel_pos, (ball.x, ball.y))
    if 0 < d < EXPLOSION_RADIUS:
        force = EXPLOSION_FORCE * (1 - d / EXPLOSION_RADIUS)
        angle = math.atan2(ball.y - barrel_pos[1], ball.x - barrel_pos[0])
        ball.vx += math.cos(angle) * force
        ball.vy += math.sin(angle) * force
        return True
    return False

def in_goal(ball, goal):
    return (goal['x'] - goal['w']/2 < ball.x < goal['x'] + goal['w']/2 and
            goal['y'] - goal['h']/2 < ball.y < goal['y'] + goal['h']/2)


def simulate(level, strategy, max_frames=900, verbose=False):
    ball = Ball(*level['ball'])
    barrels = list(level['barrels'])
    exploded = [False] * len(barrels)
    walls = level['walls']
    goal = level['goal']
    chain = level.get('chain', False)

    pending = list(strategy)

    for frame in range(max_frames):
        to_explode_now = [idx for (f, idx) in pending if f == frame and not exploded[idx]]
        for idx in to_explode_now:
            exploded[idx] = True
            apply_explosion(barrels[idx], ball)
            if chain:
                for j, b in enumerate(barrels):
                    if not exploded[j] and dist(barrels[idx], b) < CHAIN_DIST:
                        pending.append((frame + 9, j))

        pending = [(f, i) for f, i in pending if f > frame]

        ball.update()
        wall_collision(ball, walls)

        if ball.y > DESIGN_H + 100:
            if verbose:
                print(f"  Frame {frame}: Fell off at ({ball.x:.0f},{ball.y:.0f})")
            return False, frame, ball

        if in_goal(ball, goal) and ball.speed < 10:
            if verbose:
                print(f"  Frame {frame}: GOAL at ({ball.x:.0f},{ball.y:.0f}) speed={ball.speed:.2f}")
            return True, frame, ball

        if verbose and frame % 60 == 0:
            print(f"  Frame {frame}: pos=({ball.x:.0f},{ball.y:.0f}) vel=({ball.vx:.2f},{ball.vy:.2f}) speed={ball.speed:.2f}")

    if verbose:
        print(f"  Timeout! pos=({ball.x:.0f},{ball.y:.0f}) speed={ball.speed:.2f}")
    return False, max_frames, ball


LEVELS = [
    {
        'name': "L1-start",
        'ball': (250, 470),
        'goal': {'x': 850, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(150, 470), (500, 470), (700, 470)],
        'walls': [{'x': 0, 'y': 500, 'w': 1200, 'h': 30}],
        'chain': False,
        'strategy': [(0, 0), (30, 1)],
    },
    {
        'name': "L2-uphill",
        'ball': (200, 470),
        'goal': {'x': 900, 'y': 340, 'w': 80, 'h': 120},
        'barrels': [(100, 490), (400, 450), (700, 350)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 600, 'h': 30},
            {'x': 600, 'y': 400, 'w': 600, 'h': 30},
            {'x': 600, 'y': 400, 'w': 30, 'h': 130},
        ],
        'chain': False,
        'strategy': [(0, 0), (25, 1)],
    },
    {
        'name': "L3-wall",
        'ball': (250, 440),
        'goal': {'x': 850, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(200, 490), (300, 490), (750, 470)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 1200, 'h': 30},
            {'x': 500, 'y': 280, 'w': 25, 'h': 220},
        ],
        'chain': False,
        'strategy': [(0, 0), (5, 1)],
    },
    {
        'name': "L4-pit",
        'ball': (200, 470),
        'goal': {'x': 900, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(100, 490), (250, 430), (650, 350), (800, 470)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 400, 'h': 30},
            {'x': 700, 'y': 500, 'w': 500, 'h': 30},
        ],
        'chain': False,
        'strategy': [(0, 0), (5, 1)],
    },
    {
        'name': "L5-chain",
        'ball': (900, 470),
        'goal': {'x': 1100, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(200, 470), (340, 465), (480, 460), (620, 465), (760, 470)],
        'walls': [{'x': 0, 'y': 500, 'w': 1200, 'h': 30}],
        'chain': True,
        'strategy': [(0, 0)],
    },
    {
        'name': "L6-floors",
        'ball': (150, 220),
        'goal': {'x': 950, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(80, 230), (350, 220), (800, 470), (900, 470)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 1200, 'h': 30},
            {'x': 0, 'y': 260, 'w': 500, 'h': 20},
            {'x': 650, 'y': 260, 'w': 550, 'h': 20},
            {'x': 0, 'y': 100, 'w': 1200, 'h': 20},
        ],
        'chain': False,
        'strategy': [(0, 0), (15, 1), (80, 2)],
    },
    {
        'name': "L7-bounce",
        'ball': (300, 200),
        'goal': {'x': 100, 'y': 440, 'w': 80, 'h': 120},
        'barrels': [(380, 200), (300, 300), (150, 470)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 1200, 'h': 30},
            {'x': 0, 'y': 100, 'w': 1200, 'h': 20},
            {'x': 150, 'y': 300, 'w': 300, 'h': 20},
        ],
        'chain': False,
        'strategy': [(0, 1)],
    },
    {
        'name': "L8-final",
        'ball': (150, 400),
        'goal': {'x': 1050, 'y': 440, 'w': 90, 'h': 130},
        'barrels': [(80, 430), (200, 350), (450, 400), (650, 430), (900, 470)],
        'walls': [
            {'x': 0, 'y': 500, 'w': 1200, 'h': 30},
            {'x': 0, 'y': 70, 'w': 1200, 'h': 20},
            {'x': 350, 'y': 250, 'w': 25, 'h': 250},
            {'x': 700, 'y': 70, 'w': 25, 'h': 280},
        ],
        'chain': True,
        'strategy': [(0, 0), (10, 1)],
    },
]


def try_all_strategies(level, max_barrels=3):
    """Brute-force find a working strategy"""
    barrels = level['barrels']
    n = len(barrels)
    goal = level['goal']
    goal_pos = (goal['x'], goal['y'])
    best = None
    best_dist = float('inf')

    for count in range(1, min(max_barrels, n) + 1):
        for combo in itertools.combinations(range(n), count):
            for perm in itertools.permutations(combo):
                for delay_step in [0, 5, 10, 15, 25, 40, 60]:
                    strategy = [(i * delay_step, idx) for i, idx in enumerate(perm)]
                    success, frame, ball = simulate(level, strategy, max_frames=900)
                    d = dist((ball.x, ball.y), goal_pos)
                    if success:
                        return strategy, True, d
                    if d < best_dist:
                        best_dist = d
                        best = strategy

    return best, False, best_dist


def main():
    print("=" * 60)
    print("OilBarrel Blast - Level Physics Test v2")
    print("=" * 60)
    print(f"Physics: friction={FRICTION}, gravity={GRAVITY}, "
          f"explForce={EXPLOSION_FORCE}, explRadius={EXPLOSION_RADIUS}")
    print()

    passed = 0
    failed = 0
    results = []

    for i, level in enumerate(LEVELS):
        print(f"--- L{i+1}: {level['name']} ---")
        print(f"  Ball: {level['ball']} -> Goal: ({level['goal']['x']},{level['goal']['y']})")
        strategy = level['strategy']
        print(f"  Designed strategy: {strategy}")
        success, frame, ball = simulate(level, strategy, max_frames=900, verbose=True)

        if success:
            print(f"  Result: PASS (frame {frame})")
            passed += 1
            results.append(('PASS', strategy))
        else:
            print(f"  Designed strategy failed. Searching...")
            best_strat, found, best_d = try_all_strategies(level, max_barrels=3)
            if found:
                print(f"  Found working strategy: {best_strat}")
                passed += 1
                results.append(('PASS_ALT', best_strat))
            else:
                print(f"  No strategy found. Closest: {best_d:.0f}px")
                failed += 1
                results.append(('FAIL', best_strat, best_d))
        print()

    print("=" * 60)
    print(f"Results: {passed}/{len(LEVELS)} passable")
    for i, r in enumerate(results):
        status = r[0]
        strat = r[1]
        extra = f" (closest: {r[2]:.0f}px)" if len(r) > 2 else ""
        print(f"  L{i+1}: {status} - strategy {strat}{extra}")
    print("=" * 60)


if __name__ == '__main__':
    main()

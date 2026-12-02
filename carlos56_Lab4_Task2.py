#Lab 4 Task 2 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import random
import time
from carlos56_MyRobot import MyRobot

# (N, E, S, W) wall table, 1 = wall
MAP = {
    1: (1, 0, 0, 1),   2: (1, 1, 0, 0),   3: (1, 0, 1, 1),   4: (1, 1, 0, 0),
    5: (0, 1, 0, 1),   6: (0, 0, 1, 1),   7: (1, 1, 0, 0),   8: (0, 1, 0, 1),
    9: (0, 0, 0, 1),  10: (1, 1, 0, 0),  11: (0, 0, 1, 1),  12: (0, 1, 0, 0),
   13: (0, 1, 1, 1),  14: (0, 0, 1, 1),  15: (1, 1, 1, 0),  16: (0, 1, 1, 1),
}

DIRS = ["N", "W", "S", "E"]              # counter-clockwise from North
COMPASS = {"N": 0, "E": 1, "S": 2, "W": 3}
N_PARTICLES = 250
CONVERGE = 0.8


def wall_at(cell, d):
    return MAP[cell][COMPASS[d]]


def neighbor(cell, d):
    r, c = divmod(cell - 1, 4)
    if d == "N":
        r -= 1
    elif d == "S":
        r += 1
    elif d == "E":
        c += 1
    else:
        c -= 1
    if 0 <= r < 4 and 0 <= c < 4:
        return r * 4 + c + 1
    return None


def predicted_robot_walls(cell, k):
    """Front, left, back, right walls a robot would see from this cell facing DIRS[k]."""
    return [wall_at(cell, DIRS[(k + i) % 4]) for i in range(4)]


def sensor_prob(s, z):
    """P(observation z | true wall s) from the quiz sensor model."""
    if z is None:
        return 1.0                       # no reading, don't use this side
    if s == 0:
        return 0.6 if z == 0 else 0.4
    return 0.2 if z == 0 else 0.8


def random_particles(n):
    return [(random.randint(1, 16), random.randint(0, 3)) for _ in range(n)]


def motion(particle):
    """Deterministic forward move. A blocked particle stays put."""
    cell, k = particle
    d = DIRS[k]
    if wall_at(cell, d) == 1:
        return particle
    nb = neighbor(cell, d)
    if nb is None:
        return particle
    return (nb, k)


def weight_particles(particles, z):
    weights = []
    for cell, k in particles:
        w = 1.0
        for s, zi in zip(predicted_robot_walls(cell, k), z):
            w *= sensor_prob(s, zi)
        weights.append(w)
    return weights


def resample(particles, weights):
    if sum(weights) <= 0:
        return random_particles(len(particles))
    return random.choices(particles, weights=weights, k=len(particles))


def summarize(particles):
    counts = {}
    for cell, _ in particles:
        counts[cell] = counts.get(cell, 0) + 1
    best = max(counts, key=counts.get)
    return best, counts[best] / len(particles), counts


def run_filter(bot, max_moves=10):
    particles = random_particles(N_PARTICLES)
    for step in range(max_moves + 1):
        walls, _ = bot.read_robot_walls()
        if walls is None:
            time.sleep(0.2)
            continue
        if walls["front"] is None:
            print("front reading missing, retrying")
            time.sleep(0.3)
            continue
        z = [walls["front"], walls["left"], walls["back"], walls["right"]]

        weights = weight_particles(particles, z)
        particles = resample(particles, weights)
        best, frac, counts = summarize(particles)
        top = sorted(counts.items(), key=lambda kv: -kv[1])[:4]
        print(f"step {step}: best cell {best} ({frac:.0%}) top {top}")

        if frac >= CONVERGE:
            print(f"converged on cell {best}")
            return best

        if walls["front"] == 1:
            turn = 90 if walls["left"] == 0 else (-90 if walls["right"] == 0 else 180)
            print(f"front blocked, turning {turn}")
            bot.rotate_imu(turn)
            particles = [(cell, (k + turn // 90) % 4) for cell, k in particles]
            continue

        if not bot.move_one_cell():
            return None
        particles = [motion(p) for p in particles]

    print("did not converge")
    return None


if __name__ == "__main__":
    bot = MyRobot(camera=False)
    try:
        time.sleep(3.0)
        run_filter(bot)
    finally:
        bot.stop_motors()
        bot.disconnect_robot()

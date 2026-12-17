
import sys
import matplotlib.pyplot as plt
from roblib import *            # numpy, matplotlib helpers

k1, k2 = 1.0, 1.0               # gains (to be identified)


def f(x, u):                    # x = (x, y, theta), u = (u1, u2)
    v = k2 * (u[0] + u[1]) / 2
    w = k1 * (u[1] - u[0])
    return array([v*cos(x[2]), v*sin(x[2]), w])


dt = 0.05
TASK = int(sys.argv[1]) if len(sys.argv) > 1 else 4

L = 8.0                          # side length
a = 1.0                          # thrust on the sides -> v = k2*a
T_turn = 1.0                     # duration of one 90-degree turn [s]
b = (pi/2) / (2*k1*T_turn)       # turn thrust so that w*T_turn = pi/2
N_side = int(round(L / (k2*a) / dt))   # 160 steps
N_turn = int(round(T_turn / dt))       # 20 steps
N_phase = N_side + N_turn


def control(k):
    t = k * dt
    if TASK == 1:                # u1 = u2
        return array([0.5, 0.5])
    if TASK == 2:                # u1 < u2 for 10 s, then u1 > u2
        return array([0.5, 1.0]) if t < 10 else array([1.0, 0.5])
    if TASK == 3:                # u1 = -u2
        return array([-1.0, 1.0])
    if k % N_phase < N_side:
        return array([a, a])
    return array([-b, b])


n_steps = 4 * N_phase if TASK == 4 else 400
titles = {1: "Task 1: u1 = u2", 2: "Task 2: u1 < u2, then u1 > u2",
          3: "Task 3: u1 = -u2", 4: "Task 4: square"}

x = array([0., 0., 0.])
path = [x[:2].copy()]

ax = init_figure(-10, 10, -10, 10)
for k in range(n_steps):
    u = control(k)
    x = x + dt * f(x, u)        
    path.append(x[:2].copy())

    clear(ax)
    P = array(path)
    ax.plot(P[:, 0], P[:, 1], 'b-', lw=1)
    ax.set_title(f"{titles[TASK]}   u = ({u[0]:.2f}, {u[1]:.2f})")
    draw_tank(x)               
    pause(0.01)

print("final state (x, y, theta):", x)
plt.ioff()
plt.show()                    
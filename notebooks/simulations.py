from roblib import *           

k1, k2 = 1.0, 1.0            

def f(x, u):                    
    v = k2 * (u[0] + u[1]) / 2
    w = k1 * (u[1] - u[0])
    return array([v*cos(x[2]), v*sin(x[2]), w])

dt = 0.05
L = 8.0                         # side length of the square
a = 1.0                         # thrust on straight sides -> v = k2*a
T_turn = 1.0                    # duration of each 90-degree turn [s]
b = (pi/2) / (2*k1*T_turn)      # turn thrust so that w*T_turn = pi/2

N_side = int(round(L / (k2*a) / dt))   # 160 steps
N_turn = int(round(T_turn / dt))       # 20 steps
N_phase = N_side + N_turn

x = array([0., 0., 0.])
path = [x[:2].copy()]

ax = init_figure(-10, 10, -10, 10)
for k in range(4 * N_phase):
    if k % N_phase < N_side:
        u = array([a, a])       # go straight
    else:
        u = array([-b, b])      # spin +90 deg in place (left turn)
    x = x + dt * f(x, u)        # Euler step
    path.append(x[:2].copy())

    clear(ax)
    P = array(path)
    ax.plot(P[:, 0], P[:, 1], 'b-', lw=1)
    draw_tank(x)                # check the exact name in your roblib version
    pause(0.01)

print("final state:", x)        # should be close to (0, 0, 2*pi)
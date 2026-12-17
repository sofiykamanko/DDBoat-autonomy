"""Minimal stand-in for Luc Jaulin's roblib: just what the boat exercise needs."""
import numpy as np
from numpy import *                      # array, cos, sin, pi, ...
import matplotlib.pyplot as plt
from matplotlib.pyplot import pause


def init_figure(xmin, xmax, ymin, ymax):
    plt.ion()
    fig = plt.figure()
    ax = fig.add_subplot(111, aspect='equal')
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    plt.show(block=False)
    return ax


def clear(ax):
    xlim, ylim = ax.get_xlim(), ax.get_ylim()
    ax.cla()
    ax.set_xlim(xlim)
    ax.set_ylim(ylim)


def draw_tank(x, col='darkblue', r=0.5, w=2):
    x = np.asarray(x, dtype=float).flatten()
    mx, my, th = x[0], x[1], x[2]
    # tank outline in body frame (points forward along +x)
    M = r * np.array([[1, -1, 0, 0, -2, -2, 0, 0, -1, 1, 0, 0, 3, 3, 0],
                      [-2, -2, -2, -1, -1, 1, 1, 2, 2, 2, 2, 1, 0.5, -0.5, -1]])
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    M = R @ M + np.array([[mx], [my]])
    plt.plot(M[0], M[1], color=col, linewidth=w)
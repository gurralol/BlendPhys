# SPDX-License-Identifier: GPL-2.0-or-later
"""Shaded relief illustrations for the ten sculpt brushes, in Blender preview coordinates."""
import numpy as np


def relief(name, x, y):
    # Work in stroke coordinates. Keep the primary gesture legible at 48 px.
    u, v = .8*x + .6*y, .8*y - .6*x
    exp, clip, hypot = np.exp, np.clip, np.hypot
    end = np.maximum(abs(u) - .51, 0)
    if name == "Clay":
        d = hypot(end, v + .12*np.sin(4*u))
        return .39*exp(-(d/.36)**3), (1., .56, .35)
    if name == "Clay Buildup":
        z = np.zeros_like(x)
        for i in (-1, 0, 1):
            d = np.maximum(abs(v - i*.29 + .06*np.sin(3*u)), abs(u + .13*i)*.24)
            z += .24*clip((.185 - d)*15, 0, 1)
        return z, (1., .63, .34)
    if name == "Draw":
        d = hypot(np.maximum(abs(x)-.68, 0), y - .29*np.sin(x*5))
        return .29*exp(-(d/.15)**2), (1., .72, .46)
    if name == "Crease":
        d = hypot(np.maximum(abs(u)-.66, 0), v + .15*np.sin(4*u))
        return .12*exp(-(d/.31)**2) - .45*exp(-d/.105), (1., .46, .33)
    if name == "Pinch":
        width = .046 + .34*u*u
        ridge = exp(-((abs(v)-width)/(.09+.08*u*u))**2)
        return .24*ridge*exp(-(u/.78)**6), (.51, .79, 1.)
    if name == "Grab":
        # Sweep a round mass to a pointed tip.
        t = clip((u+.3)/1.07, 0, 1)
        r = hypot(np.minimum(u+.3, 0), v+.18-.52*t**3)
        return .6*(1-t**2)*exp(-(r/(.45*(1-t)+.025))**2), (.4, .77, 1.)
    if name == "Inflate":
        r = hypot(x, y)
        return .62*clip(1-(r/.69)**2, 0, 1)**.68, (.47, .88, .98)
    if name == "Polish":
        r = np.maximum.reduce([x*np.cos(a)+y*np.sin(a) for a in np.arange(7)*2*np.pi/7])
        return clip((.74-r)*1.25, 0, .34) + .09*v, (.62, .68, 1.)
    if name == "Chisel":
        d = np.maximum(abs(v-.06), .51*abs(u+.44*v))
        return -.43*clip(1-d/.395, 0, 1), (.88, .64, 1.)
    if name == "Soft Tissue":
        r = hypot(.92*u, 1.12*v)
        return .18*exp(-((r-.52)/.18)**2) - .45*exp(-(r/.32)**2), (.35, .91, .76)
    raise ValueError(name)


def thumbnail(name):
    y, x = np.mgrid[-1:1:512j, -1:1:512j]
    z, tint = relief(name, x, y)
    z -= .065*(x*x + y*y)
    dy, dx = np.gradient(z, 2 / 511)
    nz = 1 / np.sqrt(1 + dx*dx + dy*dy)
    nx, ny = -dx*nz, -dy*nz
    light = np.maximum(0, -.54*nx + .67*ny + .51*nz)
    gloss = np.maximum(0, -.31*nx + .385*ny + .869*nz)**28
    # Short horizon shadows deepen grooves without black outlines.
    shadow = np.zeros_like(z)
    for step in (3, 9, 20, 40, 70):
        other = np.roll(z, (-step, step), axis=(0, 1))
        shadow = np.maximum(shadow, other-z-step*.0028)
    shade = (.24 + .74*light + .21*z)*np.exp(-2.8*shadow)
    shade *= np.clip(1.05-.35*(x*x+y*y), .35, 1.)
    rgb = shade[..., None]*tint + (.22*gloss + .08*(1-nz)**2)[..., None]
    rgba = np.ones((256, 256, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb.reshape(256, 2, 256, 2, 3).mean(axis=(1, 3)).clip(0, 1)
    return rgba

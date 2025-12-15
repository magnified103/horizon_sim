#%%
from horizon_sim.physics import Newton, WorldState
from horizon_sim.body import Body
from horizon_sim.components import RigidBodyComponent, TransformComponent
#%%
from skyfield.api import load
#%%
ts = load.timescale()
t = ts.utc(2020, 1, 1, 0, 0, 0)
#%%
planets = load('de421.bsp')
sun = planets['sun'].at(t)
mercury = planets['mercury barycenter'].at(t)
venus = planets['venus barycenter'].at(t)
earth = planets['earth barycenter'].at(t)
mars = planets['mars barycenter'].at(t)
jupiter = planets['jupiter barycenter'].at(t)
saturn = planets['saturn barycenter'].at(t)
uranus = planets['uranus barycenter'].at(t)
neptune = planets['neptune barycenter'].at(t)
pluto = planets['pluto barycenter'].at(t)
#%%
newton = Newton(G=6.67430e-11)
#%%
from skyfield.relativity import rmasses

sun_mass = 1.9885e30

bodies = []

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['sun'], sun.velocity.m_per_s
    ), TransformComponent(
        sun.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['mercury'], mercury.velocity.m_per_s
    ), TransformComponent(
        mercury.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['venus'], venus.velocity.m_per_s
    ), TransformComponent(
        venus.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['earth'], earth.velocity.m_per_s
    ), TransformComponent(
        earth.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['mars'], mars.velocity.m_per_s
    ), TransformComponent(
        mars.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['jupiter'], jupiter.velocity.m_per_s
    ), TransformComponent(
        jupiter.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['saturn'], saturn.velocity.m_per_s
    ), TransformComponent(
        saturn.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['uranus'], uranus.velocity.m_per_s
    ), TransformComponent(
        uranus.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['neptune'], neptune.velocity.m_per_s
    ), TransformComponent(
        neptune.xyz.m
    )))

bodies.append(Body(
    RigidBodyComponent(
        sun_mass / rmasses['pluto'], pluto.velocity.m_per_s
    ), TransformComponent(
        pluto.xyz.m
    )))
#%%
s0 = WorldState(0, bodies)

s = newton.simulate(s0, 3600*24*365*10, 10000)
#%%
import matplotlib.pyplot as plt
# #%%
# %matplotlib widget
n = len(bodies)
t_len = len(s)

from matplotlib.animation import FuncAnimation

# Plot the trajectories
fig = plt.figure(figsize=(6, 6))
ax = fig.add_subplot(111, projection='3d')

body = []
for i in range(n):
    trace,  = ax.plot([state.bodies[i].transform.position[0] for state in s],
                      [state.bodies[i].transform.position[1] for state in s],
                      [state.bodies[i].transform.position[2] for state in s],
                      linewidth=1)
    dot,    = ax.plot([s[-1].bodies[i].transform.position[0]],
                      [s[-1].bodies[i].transform.position[1]],
                      [s[-1].bodies[i].transform.position[2]],
                      'o',markersize=6)
    body.append([trace, dot])

def update_blit(frame):
    lower_lim = max(0, frame - 8000)

    for i in range(n):
        trace, dot = body[i]
        trace.set_data([state.bodies[i].transform.position[0] for state in s[lower_lim:frame+1]],
                       [state.bodies[i].transform.position[1] for state in s[lower_lim:frame+1]])
        trace.set_3d_properties([state.bodies[i].transform.position[2] for state in s[lower_lim:frame+1]])
        if frame >= len(s):
            assert False
        dot.set_data([s[frame].bodies[i].transform.position[0]],
                     [s[frame].bodies[i].transform.position[1]])
        dot.set_3d_properties(s[frame].bodies[i].transform.position[2])

    return sum(body, [])


animation = FuncAnimation(fig, update_blit, frames=range(0, t_len, 2), interval=10, blit=True)
animation.save('RK45.mp4', writer='ffmpeg', progress_callback = lambda i, n: print(f'Saving frame {i}/{n}'))

# plt.show()
#%%

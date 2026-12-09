import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
rows = """austin 419 242.9 1.72 4.2 0|brandshatch 356 148.1 2.39 4.4 0|budapest 402 199.2 2.01 4.0 0|catalunya 416 197.8 2.09 4.6 0|hockenheim 358 191.9 1.85 4.1 0|ims 293 61.0 4.77 5.0 0|melbourne 472 232.0 2.03 4.0 0|mexicocity 354 201.4 1.75 4.8 0|montreal 284 178.8 1.57 3.9 1|monza 445 183.5 2.41 4.7 0|moscowraceway 322 199.7 1.60 4.1 0|nuerburgring 445 212.8 2.08 4.2 0|oschersleben 260 142.0 1.81 3.4 0|sakhir 441 233.8 1.88 4.4 0|saopaulo 343 159.9 2.13 4.5 0|sepang 485 240.7 2.01 4.2 0|shanghai 497 242.9 2.04 4.9 0|silverstone 457 208.8 2.18 4.6 0|sochi 462 250.0 1.84 4.5 0|spa 553 233.2 2.36 4.9 0|spielberg 342 157.3 2.16 3.8 0|yasmarina 395 258.3 1.52 4.1 2|zandvoort 387 182.6 2.11 4.4 0"""
names = dict(austin='Austin', brandshatch='Brands Hatch', budapest='Budapest', catalunya='Catalunya', hockenheim='Hockenheim',
             ims='IMS oval', melbourne='Melbourne', mexicocity='Mexico City', montreal='Montréal', monza='Monza',
             moscowraceway='Moscow', nuerburgring='Nürburgring', oschersleben='Oschersleben', sakhir='Sakhir',
             saopaulo='São Paulo', sepang='Sepang', shanghai='Shanghai', silverstone='Silverstone', sochi='Sochi', spa='Spa',
             spielberg='Spielberg', yasmarina='Yas Marina', zandvoort='Zandvoort')
bg, fg, acc, mut = '#12182B', '#F4F2EA', '#C6E04A', '#9AA6BD'
fig, axs = plt.subplots(4, 6, figsize=(16.6, 9.4), facecolor=bg)
R = [r.split() for r in rows.split('|')]
for ax in axs.ravel():
    ax.set_facecolor(bg); ax.axis('off')
for ax, r in zip(axs.ravel(), R):
    p = np.loadtxt(f'ball_dribble/paths/rt_{r[0]}.csv', delimiter=',', skiprows=1, usecols=(0, 1))
    p = p - p.mean(0)
    ax.plot(np.r_[p[:, 0], p[0, 0]], np.r_[p[:, 1], p[0, 1]], color=acc, lw=2.2, solid_capstyle='round')
    ax.set_aspect('equal'); ax.margins(0.08)
    ax.set_title(names[r[0]], color=fg, fontsize=15, fontweight='bold', pad=4)
    ax.text(0.5, -0.07, f'{r[1]} m · {float(r[2]):.0f} s · {r[3]} m/s', transform=ax.transAxes, ha='center', va='top', color=mut, fontsize=12.5)
ax = axs.ravel()[-1]
ax.text(0.5, 0.62, '23 / 23', color=acc, fontsize=34, fontweight='bold', ha='center', transform=ax.transAxes)
ax.text(0.5, 0.36, 'laps finished\n0 collisions', color=fg, fontsize=14, ha='center', va='top', transform=ax.transAxes)
plt.subplots_adjust(left=0.01, right=0.99, top=0.95, bottom=0.04, wspace=0.12, hspace=0.42)
plt.savefig('presentation/media/tracks.png', dpi=110, facecolor=bg)

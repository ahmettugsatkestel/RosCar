# RosCar-Pi yerlesim taslagi (2026-12-16). Olculer mm. +Y on, X saga, Z yukari (yer = 0).
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch
W, L = 86, 100          # govde (Pi 85 uzun kenari X'te)
AXY = 2                 # teker ekseni y
HB, HT = 18, 26         # kasa alti yerden, kasa boyu
fig, ax = plt.subplots(1, 3, figsize=(18, 7))
def r(a, x0, y0, w, h, c, t, al=0.35, ls='-'):
    a.add_patch(Rectangle((x0, y0), w, h, fc=c, ec='k', alpha=al, ls=ls)); a.text(x0+w/2, y0+h/2, t, ha='center', va='center', fontsize=8)
# 1) kasa ici (alt kat)
a=ax[0]; a.set_title("1. kat: kasa içi (üstten)")
r(a,-W/2,-L/2,W,L,'none','',1)
for s in (-1,1):
    r(a, s*9.6 if s>0 else -41, AXY-6, 31.4, 12, 'tab:gray', 'N20+enk.')
    r(a, s*44.5 if s>0 else -55.5, AXY-25, 11, 50, 'tab:red', 'teker\nØ50×11')
r(a,-7,AXY-7,14,14,'tab:green','IMU')
r(a,-26.5,15,53,21,'tab:orange','XL4015\n53×21×14')
r(a,-35,38,20,8,'tab:purple','TB6612',0.5)
r(a,-35,-46,70,30,'tab:blue','ESP32 + pertinaks 30×70\n(sarhoş kaidesi üstünde)')
a.add_patch(Circle((0,-36),11,fc='none',ec='k',ls='--')); a.text(0,-36,'sarhoş Ø20 bilye\n(altta)',ha='center',fontsize=7)
# 2) ust kat
a=ax[1]; a.set_title("2. kat: kasa kapağı üstü")
r(a,-W/2,-L/2,W,L,'none','',1)
r(a,-42.5,-6,85,56,'tab:green','Raspberry Pi 4\n85×56 (USB sağa)')
r(a,-37.5,-48.5,75,41,'tab:olive','2×18650 yuvası\n75×41×20')
r(a,-12.5,48,25,4,'tab:cyan','Kamera 3',0.8)
for s in (-1,1): r(a, s*44.5 if s>0 else -55.5, AXY-25, 11, 50, 'tab:red', '', 0.15, '--')
# 3) yandan
a=ax[2]; a.set_title("Yandan (sağdan bakış, sol = arka)")
a.axhline(0,color='k')
a.add_patch(Circle((AXY,25),25,fc='tab:red',alpha=0.2,ec='k'))
r(a,-L/2,HB,L,HT,'none','kasa',1)
r(a,-46,HB+10,30,13,'tab:blue','ESP32',0.4)
r(a,15,HB+2,21,14,'tab:orange','XL4015',0.4)
a.add_patch(Circle((-36,10),10,fc='silver',ec='k')); r(a,-47,20,22,6,'w','kaide ⚠',0.6)
r(a,-48.5,HB+HT+2,41,20,'tab:olive','pil',0.4)
r(a,-6,HB+HT+5,56,1.6,'tab:green','',0.8); r(a,-6,HB+HT+6.6,56,16,'tab:green','Pi (USB 16)',0.25)
r(a,48,HB+HT+8,4,24,'tab:cyan','',0.8); a.text(53,HB+HT+20,'kamera',fontsize=8)
r(a,-L/2,HB+HT+2,L,26,'none','kapak',1,'--')
for a in ax: a.set_aspect('equal'); a.grid(alpha=.3)
ax[0].set_xlim(-60,60); ax[1].set_xlim(-60,60); ax[0].set_ylim(-55,55); ax[1].set_ylim(-55,55)
ax[2].set_xlim(-60,60); ax[2].set_ylim(-2,100)
plt.tight_layout(); plt.savefig("yerlesim_taslak.png", dpi=110)

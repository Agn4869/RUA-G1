from pathlib import Path
import math
import numpy as np
from scipy.interpolate import PchipInterpolator

OUT = Path(__file__).resolve().parents[1] / "assets/maidong"


def lathe(name, profile, n=128):
    # profile in mm (radius, elevation), clockwise around axis from base
    if name == "pet":
        # Shape-preserving interpolation avoids rounding away the recessed grip.
        r, h = np.array(profile).T
        d = np.r_[0, np.cumsum(np.hypot(np.diff(r), np.diff(h)))]
        profile = PchipInterpolator(d, profile)(
            np.unique(np.r_[d, np.arange(0, d[-1], 1.25)])
        )
    lines = []
    for j, (r, z) in enumerate(profile):
        for i in range(n + 1):
            a = 2 * math.pi * i / n - 1.94
            rr = r + (0.32 * (i % 2) if name == "cap" and r >= 18.6 else 0)
            # Shallow PET foot scallops taper out above the base.
            zz = z
            if name == "pet" and z < 11:
                lobe = (0.5 + 0.5 * math.cos(5 * a)) ** 2
                zz += 2.5 * lobe * (1 - z / 11) ** 2 * min(1, r / 15)
                rr -= 1.1 * lobe * (1 - z / 11) ** 2
            lines.append(
                "v %.8f %.8f %.8f"
                % (rr * math.cos(a) / 1000, rr * math.sin(a) / 1000, zz / 1000)
            )
            if j and i:
                stride = n + 1
                k = j * stride + i + 1
                lines.extend(
                    (f"f {k-stride-1} {k-stride} {k}", f"f {k-stride-1} {k} {k-1}")
                )
    (OUT / (name + ".obj")).write_text("\n".join(lines) + "\n")


def sleeve(radius):
    """Project the supplied 305 px front view onto the curved sleeve, including its raised logo."""
    lines = []
    n = 128
    angle = -0.55
    for side in range(2):
        start = side * 97 * (n + 1)
        for j in range(97):
            for i in range(n + 1):
                theta = math.pi * (i / n - 0.5)
                x = 152.5 + 44.2 * math.sin(theta)
                # Cut the sleeve above the shoulder around the circular lime emblem.
                top = np.interp(
                    x,
                    [
                        108,
                        116,
                        119,
                        122,
                        130,
                        148,
                        151,
                        154,
                        160,
                        166,
                        173,
                        181,
                        188,
                        192,
                        194,
                        197,
                    ],
                    [
                        151,
                        148,
                        122,
                        119,
                        119,
                        121,
                        121,
                        104,
                        97,
                        94,
                        93,
                        95,
                        101,
                        111,
                        139,
                        151,
                    ],
                )
                if side:
                    top = 151
                row = (
                    max(top + (96 - j) * 0.003, 262.5 - j * 170 / 96)
                    if not side
                    else 262.5 - j * 111.5 / 96
                )
                z = (288 - row) * 200 / 271
                r = float(radius(z)) + 0.53
                a = angle + theta + side * math.pi
                lines.append(
                    f"v {r*math.cos(a)/1000:.8f} {r*math.sin(a)/1000:.8f} {z/1000:.8f}"
                )
                # Use the same artwork on the unobserved reverse face.
                u = 152.5 + (x - 152.5) * min(1, r / 33)
                lines.append(f"vt {u/305:.7f} {1-row/305:.7f}")
                if i and j:
                    k = start + j * (n + 1) + i + 1
                    for tri in ((k - n - 2, k - n - 1, k), (k - n - 2, k, k - 1)):
                        lines.append("f " + " ".join(f"{v}/{v}" for v in tri))
    (OUT / "label.obj").write_text("\n".join(lines) + "\n")


def main():
    # (height, radius) in mm. Nominal height from the 600 ml task fixture.
    profile = [
        (0, 28),
        (1, 31),
        (3, 33),
        (7, 34.1),
        (12, 34.4),
        (15, 34),
        (16.8, 32.5),
        (18.4, 33.3),
        (20, 33.7),
        (96, 33.7),
        (99, 33.3),
        (102, 30.0),
        (104.4, 30),
        (107, 33.3),
        (110, 34.6),
        (114, 34.6),
        (118, 33.3),
        (119, 32.1),
        (120, 32.8),
        (124, 33.1),
        (129, 32.1),
        (136, 29.8),
        (142, 27.2),
        (144, 27.3),
        (150, 28.1),
        (155, 27.8),
        (160, 26.5),
        (165, 24),
        (170, 20),
        (174, 16),
        (178, 15.7),
        (180, 17),
        (193, 17),
    ]
    lathe(
        "pet",
        [(0.1, 4), (15, 4), (24, 1)]
        + [(r, z) for z, r in profile]
        + [(15, 193), (15, 177), (14, 175), (0.1, 174)],
    )
    sleeve(PchipInterpolator(*zip(*profile)))
    lathe(
        "cap",
        [
            (17.5, -8.9),
            (18.65, -8.9),
            (18.65, -8.0),
            (18.65, 6.8),
            (18.4, 7.8),
            (18.0, 8.5),
            (17.5, 9),
            (0.1, 9),
            (0.1, 7.6),
            (17.4, 7.6),
            (17.5, -8.9),
        ],
        192,
    )


if __name__ == "__main__":
    main()

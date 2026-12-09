"""Small helpers for scripts/make_football_video.py: fonts, team kits and a football sprite (pure Pillow, no image files)."""
import math

from PIL import Image, ImageDraw, ImageFont

SKY = (108, 172, 228)      # the car's striped number-10 livery
WHITE = (250, 250, 250)
INK = (20, 20, 20)

# defender kits: (shirt, trim / number colour)
KITS = [((205, 40, 45), WHITE), ((35, 70, 180), WHITE), ((245, 205, 40), INK), ((25, 25, 30), WHITE),
        ((240, 120, 30), INK), ((110, 50, 150), WHITE), ((0, 120, 80), WHITE), ((150, 20, 40), (245, 205, 40))]


def font(size):
    for name in ('DejaVuSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'):
        try:
            return ImageFont.truetype(name, max(6, int(size)))
        except OSError:
            pass
    return ImageFont.load_default()


def text_sprite(txt, height_px, fill, stroke):
    """Number on a transparent tile (rotated by the caller)."""
    f = font(height_px)
    d = ImageDraw.Draw(Image.new('RGBA', (1, 1)))
    sw = max(1, int(height_px / 9))
    x0, y0, x1, y1 = d.textbbox((0, 0), txt, font=f, stroke_width=sw)
    im = Image.new('RGBA', (x1 - x0 + 2, y1 - y0 + 2), (0, 0, 0, 0))
    ImageDraw.Draw(im).text((1 - x0, 1 - y0), txt, font=f, fill=fill + (255,), stroke_width=sw,
                            stroke_fill=stroke + (255,))
    return im


def football(angle_deg=0.0, size=120):
    """Classic black-and-white ball seen from above, turned by angle_deg (rolling)."""
    s = size * 3
    im = Image.new('RGBA', (s, s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c, r = s / 2, s / 2 - 4

    def pent(cx, cy, rad, rot):
        return [(cx + rad * math.cos(rot + k * 2 * math.pi / 5), cy + rad * math.sin(rot + k * 2 * math.pi / 5))
                for k in range(5)]

    d.ellipse([c - r, c - r, c + r, c + r], fill=(252, 252, 252, 255))
    a = math.radians(angle_deg)
    d.polygon(pent(c, c, r * 0.30, a - math.pi / 2), fill=(20, 20, 20, 255))
    for k in range(5):
        ang = a - math.pi / 2 + k * 2 * math.pi / 5
        px, py = c + r * 0.86 * math.cos(ang), c + r * 0.86 * math.sin(ang)
        d.polygon(pent(px, py, r * 0.26, ang + math.pi / 5), fill=(20, 20, 20, 255))
        d.line([c + r * 0.30 * math.cos(ang), c + r * 0.30 * math.sin(ang), c + r * 0.62 * math.cos(ang),
                c + r * 0.62 * math.sin(ang)], fill=(60, 60, 60, 255), width=5)
    mask = Image.new('L', (s, s), 0)
    ImageDraw.Draw(mask).ellipse([c - r, c - r, c + r, c + r], fill=255)
    im.putalpha(mask)
    ImageDraw.Draw(im).ellipse([c - r, c - r, c + r, c + r], outline=(20, 20, 20, 255), width=10)
    return im.resize((size, size), Image.LANCZOS)

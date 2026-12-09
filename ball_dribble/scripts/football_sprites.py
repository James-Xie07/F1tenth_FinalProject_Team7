"""Cartoon sprites for scripts/make_football_video.py: a striped number-10 player (the car), opponents (obstacles),
a football (the ball) and a goal (the target). Pure Pillow drawing, so no image files are needed.

Each player sprite is RGBA, front view, feet at the bottom edge; `stride` 0 / 1 gives two running poses.
"""
import math

from PIL import Image, ImageDraw, ImageFont

W, H = 200, 300          # player sprite size [px]; scaled to metres by the renderer

SKIN = (224, 172, 125, 255)
OUTLINE = (25, 25, 25, 255)


def _font(size):
    for name in ('DejaVuSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def _legs(d, stride, shorts, socks, boots):
    # two poses: legs apart / legs crossing
    lx = [(-30, -38), (-26, 6)][stride]      # left leg (hip x offset, foot x offset)
    rx = [(30, 38), (26, -6)][stride]
    cx = W // 2
    for hip, foot in (lx, rx):
        x0, x1 = cx + hip, cx + foot
        d.polygon([(x0 - 15, 190), (x0 + 15, 190), (x1 + 13, 272), (x1 - 13, 272)], fill=SKIN, outline=OUTLINE)
        d.polygon([(x0 - 15 + (x1 - x0) * 0.55, 235), (x0 + 15 + (x1 - x0) * 0.55, 235), (x1 + 14, 272),
                   (x1 - 14, 272)], fill=socks, outline=OUTLINE)
        d.ellipse([x1 - 20, 266, x1 + 22, 292], fill=boots, outline=OUTLINE)
    d.polygon([(cx - 52, 168), (cx + 52, 168), (cx + 58, 212), (cx + 4, 212), (cx, 200), (cx - 4, 212),
               (cx - 58, 212)], fill=shorts, outline=OUTLINE, width=2)


def _torso(d, shirt, stripes, number, number_col, sleeves):
    cx = W // 2
    body = [(cx - 50, 90), (cx + 50, 90), (cx + 54, 172), (cx - 54, 172)]
    d.polygon(body, fill=shirt)
    if stripes:                              # vertical stripes, clipped to the body
        mask = Image.new('L', (W, H), 0)
        ImageDraw.Draw(mask).polygon(body, fill=255)
        layer = Image.new('RGBA', (W, H), (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        for k, x in enumerate(range(cx - 60, cx + 60, 20)):
            if k % 2 == 0:
                ld.rectangle([x, 80, x + 10, 180], fill=stripes)
        d._image.paste(layer, (0, 0), Image.composite(layer, Image.new('RGBA', (W, H)), mask).split()[3])
    d.polygon(body, outline=OUTLINE, width=3)
    # arms (swinging a little), sleeves
    for side in (-1, 1):
        sx = cx + side * 50
        d.polygon([(sx, 92), (sx + side * 26, 104), (sx + side * 34, 168), (sx + side * 18, 170)], fill=SKIN,
                  outline=OUTLINE)
        d.polygon([(sx, 92), (sx + side * 26, 104), (sx + side * 30, 128), (sx + side * 8, 126)], fill=sleeves,
                  outline=OUTLINE)
        d.ellipse([sx + side * 26 - 9, 162, sx + side * 26 + 9, 180], fill=SKIN, outline=OUTLINE)
    if number:
        f = _font(40)
        tw = d.textlength(number, font=f)
        d.text((cx - tw / 2, 108), number, font=f, fill=number_col, stroke_width=2,
               stroke_fill=(255, 255, 255, 255) if number_col[0] < 128 else OUTLINE)


def _head(d, hair, beard, hair_long):
    cx = W // 2
    d.rectangle([cx - 11, 72, cx + 11, 94], fill=SKIN, outline=OUTLINE)
    if hair_long:
        d.ellipse([cx - 40, 8, cx + 40, 74], fill=hair, outline=OUTLINE)   # hair behind the face
    d.ellipse([cx - 32, 16, cx + 32, 84], fill=SKIN, outline=OUTLINE, width=2)
    d.chord([cx - 34, 10, cx + 34, 62], 180, 360, fill=hair, outline=OUTLINE)    # fringe / top
    if beard:
        d.chord([cx - 32, 36, cx + 32, 88], 0, 180, fill=beard, outline=OUTLINE)
        d.ellipse([cx - 14, 60, cx + 14, 70], fill=SKIN)                  # mouth area
        d.line([cx - 7, 65, cx + 7, 65], fill=OUTLINE, width=2)
    else:
        d.arc([cx - 12, 54, cx + 12, 70], 20, 160, fill=OUTLINE, width=2)
    for ex in (-12, 12):
        d.ellipse([cx + ex - 4, 44, cx + ex + 4, 52], fill=OUTLINE)


def player(kind='star', stride=0, number='10', name=None):
    """kind 'star': sky-blue/white stripes, long hair and beard; 'opp': plain dark-blue kit."""
    im = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    if kind == 'star':
        _legs(d, stride, shorts=(20, 20, 20, 255), socks=(250, 250, 250, 255), boots=(240, 120, 30, 255))
        _torso(d, (250, 250, 250, 255), (108, 172, 228, 255), number, (20, 20, 20, 255), (108, 172, 228, 255))
        _head(d, hair=(92, 58, 30, 255), beard=(92, 58, 30, 255), hair_long=True)
    else:
        hair = [(30, 25, 20, 255), (200, 160, 90, 255), (120, 70, 35, 255), (15, 15, 15, 255)][int(number) % 4]
        _legs(d, stride, shorts=(30, 50, 140, 255), socks=(30, 50, 140, 255), boots=(20, 20, 20, 255))
        _torso(d, (35, 70, 180, 255), None, number, (250, 250, 250, 255), (35, 70, 180, 255))
        _head(d, hair=hair, beard=None, hair_long=False)
    if name:
        f = _font(26)
        tw = d.textlength(name, font=f)
        big = Image.new('RGBA', (max(W, int(tw) + 16), H + 40), (0, 0, 0, 0))
        big.paste(im, ((big.width - W) // 2, 40))
        bd = ImageDraw.Draw(big)
        bd.rounded_rectangle([(big.width - tw) / 2 - 8, 2, (big.width + tw) / 2 + 8, 36], 8, fill=(0, 0, 0, 170))
        bd.text(((big.width - tw) / 2, 4), name, font=f, fill=(255, 255, 255, 255))
        im = big
    return im


def football(angle_deg=0.0, size=120):
    """Classic black-and-white ball, rotated by angle_deg (rolling)."""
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
        # seams from the centre pentagon to the outer ones
        d.line([c + r * 0.30 * math.cos(ang), c + r * 0.30 * math.sin(ang), c + r * 0.62 * math.cos(ang),
                c + r * 0.62 * math.sin(ang)], fill=(60, 60, 60, 255), width=5)
    # cut to the disc (outer pentagons overhang), then outline
    mask = Image.new('L', (s, s), 0)
    ImageDraw.Draw(mask).ellipse([c - r, c - r, c + r, c + r], fill=255)
    im.putalpha(mask)
    d = ImageDraw.Draw(im)
    d.ellipse([c - r, c - r, c + r, c + r], outline=(20, 20, 20, 255), width=8)
    return im.resize((size, size), Image.LANCZOS)


def goal(size=(300, 160)):
    """Front view of a goal: white posts and bar, netting."""
    w, h = size
    im = Image.new('RGBA', (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    for x in range(14, w - 14, 16):
        d.line([x, 14, x, h], fill=(235, 235, 235, 150), width=2)
    for y in range(14, h, 16):
        d.line([14, y, w - 14, y], fill=(235, 235, 235, 150), width=2)
    d.rectangle([0, 0, w, 14], fill=(255, 255, 255, 255), outline=OUTLINE)
    d.rectangle([0, 0, 14, h], fill=(255, 255, 255, 255), outline=OUTLINE)
    d.rectangle([w - 14, 0, w, h], fill=(255, 255, 255, 255), outline=OUTLINE)
    return im


if __name__ == '__main__':                  # preview sheet
    import sys
    sheet = Image.new('RGBA', (1000, 420), (60, 140, 60, 255))
    sheet.alpha_composite(player('star', 0, name='AnCARa Messi'), (0, 0))
    sheet.alpha_composite(player('star', 1), (220, 40))
    sheet.alpha_composite(player('opp', 0, number='4'), (420, 40))
    sheet.alpha_composite(player('opp', 1, number='7'), (600, 40))
    sheet.alpha_composite(football(0), (800, 80))
    sheet.alpha_composite(football(36), (800, 220))
    sheet.save(sys.argv[1] if len(sys.argv) > 1 else 'sprites.png')

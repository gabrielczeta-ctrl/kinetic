"""Draws the setup program's pictures from the game's own brass textures.

usage: python make-art.py <textures folder> <output folder>

Writes side-<width>.bmp (the tall picture of the first and last page),
small-<size>.bmp (the corner picture) and kinetic.ico. build-installer.ps1
runs it. Needs Pillow.
"""
import sys
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFont

# Inno Setup picks the size nearest to the screen's scaling (100 % to 250 %).
SIDES = [(164, 314), (202, 386), (240, 459), (315, 604), (403, 772), (534, 1022)]
SMALLS = [58, 77, 97, 124, 159]
ICONS = [16, 24, 32, 48, 64, 128, 256]
DARK = (18, 15, 11)
BRASS = (214, 176, 88)


def load(folder, name, size, tint=None):
    image = Image.open(folder / f"kinetic_brass_{name}.png").convert("RGBA")
    image = image.resize((size, size), Image.LANCZOS)
    if tint:
        # The reticle's parts are white: the game colours them when it draws them.
        colour = ImageChops.multiply(image.convert("RGB"), Image.new("RGB", image.size, tint))
        colour.putalpha(image.getchannel("A"))
        image = colour
    return image


def font(size):
    for name in ("georgiab.ttf", "georgia.ttf", "DejaVuSerif-Bold.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def side(folder, width, height):
    image = Image.new("RGB", (width, height), DARK)
    draw = ImageDraw.Draw(image)
    margin = max(4, width // 24)
    line = max(1, width // 160)
    draw.rectangle((margin, margin, width - margin - 1, height - margin - 1), outline=BRASS, width=line)
    inner = margin + 3 * line
    draw.rectangle((inner, inner, width - inner - 1, height - inner - 1), outline=(96, 76, 38), width=line)

    frame = int(width * 0.74)
    top = int(height * 0.13)
    sigil = load(folder, "sigil_frame", frame)
    image.paste(sigil, ((width - frame) // 2, top), sigil)
    maze = int(frame * 0.30)
    centre = load(folder, "sigil_maze", maze)
    image.paste(centre, ((width - maze) // 2, top + int(frame * 0.47)), centre)

    text = "KINETIC"
    size = width
    while draw.textlength(text, font=font(size)) > width * 0.72:
        size -= 1
    draw.text((width / 2, height * 0.64), text, font=font(size), fill=BRASS, anchor="mm")

    bar = load(folder, "bar", int(width * 0.5), BRASS)
    bar = bar.resize((bar.width, max(4, width // 24)), Image.LANCZOS)
    image.paste(bar, ((width - bar.width) // 2, int(height * 0.69)), bar)

    small = int(width * 0.13)
    row = ["sigil_star", "sigil_sun", "sigil_moon_4"]
    step = int(width * 0.2)
    for i, name in enumerate(row):
        part = load(folder, name, small, BRASS)
        image.paste(part, (width // 2 + (i - 1) * step - small // 2, int(height * 0.83)), part)
    return image


def badge(folder, size):
    image = Image.new("RGB", (size, size), DARK)
    maze = load(folder, "sigil_maze", size)
    image.paste(maze, (0, 0), maze)
    return image


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    folder, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for width, height in SIDES:
        side(folder, width, height).save(out / f"side-{width}.bmp")
    for size in SMALLS:
        badge(folder, size).save(out / f"small-{size}.bmp")
    icon = load(folder, "sigil_maze", 256)
    icon.save(out / "kinetic.ico", sizes=[(s, s) for s in ICONS], bitmap_format="bmp")


if __name__ == "__main__":
    main()

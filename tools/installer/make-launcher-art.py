"""Draws the launcher's KINETIC pictures from the game's own brass textures.

usage: python make-launcher-art.py <textures folder> <output folder>

Writes kinetic.png (the window and toolbar icon) and kinetic-header.png (the
logo in the toolbar, for light and dark themes). They are kept in
files/launcher/images: run this again only to change them. Needs Pillow.
"""
import importlib.util
import sys
from pathlib import Path

from PIL import Image, ImageDraw

spec = importlib.util.spec_from_file_location("make_art", Path(__file__).with_name("make-art.py"))
art = importlib.util.module_from_spec(spec)
spec.loader.exec_module(art)

HEADER = (588, 128)


def header(folder):
    image = Image.new("RGBA", HEADER, (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    draw.text((HEADER[0] - 32, 52), "KINETIC", font=art.font(92), fill=art.BRASS, anchor="rm")
    draw.text((HEADER[0] - 34, 112), "based on OpenMW", font=art.font(24), fill=(160, 130, 66), anchor="rm")
    return image


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    folder, out = Path(sys.argv[1]), Path(sys.argv[2])
    art.load(folder, "sigil_maze", 256).save(out / "kinetic.png", optimize=True)
    header(folder).save(out / "kinetic-header.png", optimize=True)


if __name__ == "__main__":
    main()

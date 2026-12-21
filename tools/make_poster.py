"""Draw poster.png (picture of the extension in the OhStem extension list). Run: python3 tools/make_poster.py"""
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 480, 320
TEAL = (15, 123, 108)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def main():
    im = Image.new("RGBA", (W, H), TEAL + (255,))
    d = ImageDraw.Draw(im)
    # robot: body, eyes, antenna, wheels, gripper
    d.rounded_rectangle((140, 60, 340, 180), radius=28, outline="white", width=10)
    d.ellipse((185, 100, 215, 130), fill="white")
    d.ellipse((265, 100, 295, 130), fill="white")
    d.line((240, 25, 240, 60), fill="white", width=10)
    d.ellipse((228, 15, 252, 39), fill="white")
    d.ellipse((150, 175, 200, 225), fill="white")
    d.ellipse((280, 175, 330, 225), fill="white")
    d.line((350, 150, 395, 115, 420, 135), fill="white", width=9, joint="curve")
    d.line((350, 165, 395, 200, 420, 180), fill="white", width=9, joint="curve")
    f1 = ImageFont.truetype(FONT, 44)
    f2 = ImageFont.truetype(FONT, 20)
    for text, font, y in (("VISION BOT", f1, 240), ("M2.1 · KDI", f2, 290)):
        w = d.textlength(text, font=font)
        d.text(((W - w) / 2, y), text, font=font, fill="white")
    im.save(os.path.join(ROOT, "poster.png"))
    print("poster.png %dx%d" % (W, H))


if __name__ == "__main__":
    main()

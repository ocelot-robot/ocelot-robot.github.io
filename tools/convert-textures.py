"""Resize textures to <= 1024 px and save as WebP: convert-textures.py SRC DST [SRC DST ...]."""
import sys
from PIL import Image
args = sys.argv[1:]
for src, dst in zip(args[::2], args[1::2]):
    im = Image.open(src).convert("RGB")
    s = 1024 / max(im.size)
    if s < 1:
        im = im.resize((round(im.width * s), round(im.height * s)), Image.LANCZOS)
    im.save(dst, "WEBP", quality=88, method=6)
    print(dst, im.size)

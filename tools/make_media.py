#!/usr/bin/env python3
"""Builds the images of the README from the originals in media/original.

  crom_logo.png        logo, cropped, transparent background, for light pages
  crom_logo_dark.png   the same with light lettering, for dark pages
  crom_icon.png        the mountain mark alone, square (and crom_icon_dark.png)
  crom_mascot.png      mascot, cropped, transparent background
  crom_mascot_small.png

Usage: python3 tools/make_media.py   (needs Pillow and numpy)
"""
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

MEDIA = Path(__file__).resolve().parent.parent / 'media'
RAMP = 48.0          # distance from white at which a pixel is fully opaque
SLACK = 6.0          # how far from white the background of the originals gets
LIGHT = (230, 237, 243)


def white_to_alpha(rgb, keep=None):
    """Alpha from the distance to white; colours corrected so edges do not keep a white halo.
    `keep` marks pixels that stay opaque whatever their colour."""
    c = rgb.astype(np.float32)
    # The background of the originals is not pure white: a few levels of slack.
    alpha = np.clip((255.0 - c.min(axis=2) - SLACK) / RAMP, 0.0, 1.0)
    if keep is not None:
        alpha = np.where(keep, 1.0, alpha)
    a = np.maximum(alpha, 1e-3)[..., None]
    colour = np.clip((c - (1.0 - a) * 255.0) / a, 0, 255)
    return np.dstack([colour, alpha[..., None] * 255.0]).astype(np.uint8)


def connected_to_border(mask):
    """The part of `mask` that touches the border of the image, through `mask` itself."""
    h, w = mask.shape
    seen = np.zeros_like(mask)
    stack = [(y, x) for y in range(h) for x in (0, w - 1)] + [(y, x) for x in range(w) for y in (0, h - 1)]
    while stack:
        y, x = stack.pop()
        if y < 0 or x < 0 or y >= h or x >= w or seen[y, x] or not mask[y, x]:
            continue
        seen[y, x] = True
        stack.extend(((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)))
    return seen


def crop(rgba, margin):
    ys, xs = np.nonzero(rgba[..., 3] > 8)
    top, bottom = max(ys.min() - margin, 0), min(ys.max() + margin + 1, rgba.shape[0])
    left, right = max(xs.min() - margin, 0), min(xs.max() + margin + 1, rgba.shape[1])
    return rgba[top:bottom, left:right]


def save(rgba, name, width=None):
    image = Image.fromarray(rgba, 'RGBA')
    if width and image.width > width:
        image = image.resize((width, round(image.height * width / image.width)), Image.LANCZOS)
    image.save(MEDIA / name, optimize=True)
    print(f'{name}: {image.width}x{image.height}, {(MEDIA / name).stat().st_size // 1024} KiB')


def for_dark_pages(rgba):
    """The navy becomes light; the orange dot stays."""
    dark = rgba.copy()
    navy = (dark[..., 0].astype(int) - dark[..., 2].astype(int)) < 60
    for channel, value in enumerate(LIGHT):
        dark[..., channel] = np.where(navy, value, dark[..., channel])
    return dark


def logo():
    rgb = np.asarray(Image.open(MEDIA / 'original' / 'crom_logo.png').convert('RGB'))
    rgba = crop(white_to_alpha(rgb), 24)
    save(rgba, 'crom_logo.png', 1200)

    dark = for_dark_pages(rgba)
    save(dark, 'crom_logo_dark.png', 1200)

    # The mark: everything left of the widest empty gap between mark and lettering.
    columns = (rgba[..., 3] > 8).any(axis=0)
    gaps, start = [], None
    for x, used in enumerate(columns):
        if not used and start is None:
            start = x
        elif used and start is not None:
            gaps.append((x - start, start))
            start = None
    # The mark ends at the first empty column past the left third: the lettering starts right after.
    cut = next(start for _, start in gaps if start > rgba.shape[1] * 0.3)
    mark = crop(rgba[:, :cut], 0)
    side = max(mark.shape[:2]) + 64
    square = np.zeros((side, side, 4), np.uint8)
    y, x = (side - mark.shape[0]) // 2, (side - mark.shape[1]) // 2
    square[y:y + mark.shape[0], x:x + mark.shape[1]] = mark
    save(square, 'crom_icon.png', 512)
    save(for_dark_pages(square), 'crom_icon_dark.png', 512)


def mascot():
    image = Image.open(MEDIA / 'original' / 'crom_mascot.png').convert('RGB')
    rgb = np.asarray(image)
    # Background: the near-white area connected to the border. White inside the drawing stays.
    near_white = rgb.min(axis=2) > 232
    background = connected_to_border(near_white)
    # Only the rim next to the background is blended; the rest is opaque.
    rim = np.asarray(Image.fromarray((background * 255).astype(np.uint8), 'L').filter(ImageFilter.MaxFilter(7))) > 0
    rgba = white_to_alpha(rgb, keep=~rim)
    rgba[background, 3] = 0
    rgba = crop(rgba, 16)
    save(rgba, 'crom_mascot.png', 900)
    save(rgba, 'crom_mascot_small.png', 256)


if __name__ == '__main__':
    logo()
    mascot()

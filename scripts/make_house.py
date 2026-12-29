#!/usr/bin/env python3
"""Draw the floor plan of the house, one centimetre per pixel: white is floor, black is not."""
from pathlib import Path

import cv2
import numpy as np

WIDTH, HEIGHT = 15.4, 10.2  # m
# Rectangles of floor: x and y of the lower left corner, then of the upper right one, in metres.
ROOMS = {
    'living room': (1.0, 1.0, 6.5, 6.0),
    'kitchen': (1.0, 6.2, 6.5, 9.2),
    'corridor': (6.7, 4.6, 14.4, 6.0),
    'bedroom': (6.7, 6.2, 10.3, 9.2),
    'bathroom': (10.5, 6.2, 12.2, 9.2),
    'study': (12.4, 6.2, 14.4, 9.2),
    'nursery': (6.7, 1.0, 10.5, 4.4),
    'dining room': (10.7, 1.0, 14.4, 4.4),
}
DOORS = [
    (3.2, 6.0, 4.4, 6.2),  # living room to kitchen
    (6.5, 4.7, 6.7, 5.9),  # living room to corridor
    (8.0, 6.0, 9.0, 6.2),  # corridor to bedroom
    (10.9, 6.0, 11.8, 6.2),  # corridor to bathroom
    (12.9, 6.0, 13.8, 6.2),  # corridor to study
    (8.1, 4.4, 9.1, 4.6),  # corridor to nursery
    (12.0, 4.4, 13.2, 4.6),  # corridor to dining room
    (10.5, 1.8, 10.7, 2.8),  # nursery to dining room
]
OUTPUT = Path(__file__).resolve().parents[1]/'src'/'cleaner_bringup'/'maps'/'house.png'


def main():
    image = np.zeros((round(HEIGHT*100), round(WIDTH*100)), np.uint8)
    for x0, y0, x1, y1 in [*ROOMS.values(), *DOORS]:
        image[round(y0*100):round(y1*100), round(x0*100):round(x1*100)] = 255
    cv2.imwrite(str(OUTPUT), np.flipud(image))  # rows of an image run downwards


if __name__ == '__main__':
    main()

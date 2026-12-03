"""Stereo saturation gate; RGB uint8 inputs, shared decision for both eyes."""
import numpy as np


def choose_pair(left_rgb, right_rgb, threshold=0.2):
    ratios = [float(np.mean(im[:, :, 2] >= 250)) for im in (left_rgb, right_rgb)]
    return ("raw" if max(ratios) > threshold else "mobileie"), ratios

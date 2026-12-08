"""Fit the SS1–SS7 firmware calibration from white and black ADC frames."""

from statistics import median


# Debugger captures at the calibration height, in SS1–SS7 order.
WHITE_FRAMES = (
    (271, 313, 244, 232, 242, 238, 646),
    (255, 273, 236, 231, 231, 221, 239),
    (264, 279, 232, 212, 206, 201, 223),
    (257, 288, 246, 228, 229, 220, 264),
    (277, 305, 249, 228, 230, 236, 320),
    (248, 285, 253, 233, 243, 234, 331),
    (237, 260, 231, 226, 227, 226, 277),
    (256, 287, 243, 228, 232, 229, 461),
)
BLACK_FRAMES = (
    (3391, 3464, 3315, 3246, 3198, 3256, 3506),
    (3371, 3458, 3182, 3225, 3256, 3186, 3478),
    (3255, 3324, 3262, 3229, 3371, 3295, 3577),
    (3322, 3348, 3158, 3277, 3121, 3201, 3433),
    (3489, 3499, 3291, 3405, 3249, 3095, 3601),
    (3357, 3483, 3357, 3389, 3146, 3297, 3274),
    (3403, 3376, 3303, 3386, 3252, 3277, 3314),
    (3425, 3358, 3378, 3452, 3028, 3292, 3488),
)


def weighted_average(samples):
    center = median(samples)
    scale = max(1.0, 2.0 * median(abs(value - center) for value in samples))
    weights = [1.0 / (1.0 + ((value - center) / scale) ** 2) for value in samples]
    return sum(value * weight for value, weight in zip(samples, weights)) / sum(weights)


def fit_calibration(white_frames, black_frames):
    for frames in (white_frames, black_frames):
        if not frames or any(len(frame) != 7 for frame in frames):
            raise ValueError("Supply seven ADC readings per frame for both surfaces.")
        if any(not 0 <= adc <= 4095 for frame in frames for adc in frame):
            raise ValueError("ADC readings must be in the 12-bit range 0 to 4095.")

    calibration = []
    white_by_sensor = zip(*white_frames)
    black_by_sensor = zip(*black_frames)
    for index, (white, black) in enumerate(zip(white_by_sensor, black_by_sensor), 1):
        white_max = max(white)
        gap = min(black) - white_max
        floor = round(weighted_average(white))
        line = round(weighted_average(black))
        release = round(white_max + 0.40 * gap)
        detect = round(white_max + 0.60 * gap)
        if not floor < release < detect < line:
            raise ValueError(f"SS{index} has too little separation for distinct thresholds.")
        calibration.append((floor, line, release, detect))
    return calibration


if __name__ == "__main__":
    for index, entry in enumerate(fit_calibration(WHITE_FRAMES, BLACK_FRAMES), 1):
        values = ", ".join(f"{adc}U" for adc in entry)
        print(f"  {{{values}}}, /* SS{index} */")

import cv2

import numpy as np


# Calibration parameters, add extra 3 element lists to the arrays to add more ideal colors

IDEAL_GREENS = np.array([[0, 182, 113], [0, 103, 45]], dtype=np.int16)


IDEAL_PURPLES = np.array([[168, 60, 185], [75, 0, 109]], dtype=np.int16)

# Increase N_GREEN or N_PURPLE for higher or lower tolerance 


N_GREEN = 70

N_PURPLE = 70

# Increase or decrease minimum blob size for it to be considered an artefact, i don't really recommend changing this

MIN_AREA = 150



def min_rgb_error(R, G, B, ideals):

    errors = []

    for c in ideals:

        errors.append(np.abs(R - c[0]) + np.abs(G - c[1]) + np.abs(B - c[2]))

    return np.minimum.reduce(errors)


def remove_small_blobs(mask, min_area):

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )

    cleaned = np.zeros_like(mask)

    for i in range(1, num_labels):

        if stats[i, cv2.CC_STAT_AREA] >= min_area:

            cleaned[labels == i] = 255

    return cleaned



def runPipeline(image, llrobot):

    img_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

    R = img_rgb[:, :, 0].astype(np.int16)

    G = img_rgb[:, :, 1].astype(np.int16)

    B = img_rgb[:, :, 2].astype(np.int16)

    green_error = min_rgb_error(R, G, B, IDEAL_GREENS)

    purple_error = min_rgb_error(R, G, B, IDEAL_PURPLES)

    green_mask = (green_error <= N_GREEN).astype(np.uint8) * 255

    purple_mask = (purple_error <= N_PURPLE).astype(np.uint8) * 255

    green_mask = remove_small_blobs(green_mask, MIN_AREA)

    purple_mask = remove_small_blobs(purple_mask, MIN_AREA)

    kernel = np.ones((3, 3), np.uint8)

    green_mask = cv2.dilate(green_mask, kernel, iterations=1)

    purple_mask = cv2.dilate(purple_mask, kernel, iterations=1)

    image[green_mask == 255] = [0, 255, 0]

    image[purple_mask == 255] = [255, 0, 255]

    colored_mask = (green_mask | purple_mask) > 0

    height, width = colored_mask.shape

    best_col = -1

    best_run = 0

    best_start_y = 0

    # Column scanning here

    for x in range(0, width, 5):

        run = 0

        start_y = 0

        for y in range(height):

            if colored_mask[y, x]:

                if run == 0:
                    start_y = y

                run += 1

                if run > best_run:

                    best_run = run

                    best_col = x

                    best_start_y = start_y

            else:

                run = 0

    llpython = [0, 0, 0, 0, 0, 0, 0, 0]

    largestContour = np.array([[]])

    if best_col != -1:

        center_x = width // 2

        distance_px = best_col - center_x

        cv2.putText(
            image,
            f"Dist: {distance_px} px",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )

        cv2.line(image, (best_col, 0), (best_col, height), (255, 0, 0), 2)

        marker_x = best_col

        marker_y = min(height - 1, best_start_y + best_run + 40)

        cv2.circle(image, (marker_x, marker_y), 5, (0, 255, 255), -1)

        # Homography calculations, not used right now but i'm scared to remove them

        h, w = height, width

        dst_pts = np.array(
            [[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], dtype=np.float32
        )

        src_pts = np.array(
            [[243, 329], [514, 337], [581, 469], [15, 437]], dtype=np.float32
        )

        H, _ = cv2.findHomography(src_pts, dst_pts)

        pt = np.array([[marker_x, marker_y, 1]], dtype=np.float32).T

        warped_pt = H @ pt

        warped_pt /= warped_pt[2]

        warped_x = int(round(warped_pt[0, 0]))

        warped_y = int(round(warped_pt[1, 0]))

        # this is the return section, the first parameter is either 1 or 0 depending on if the algorithm considers it saw an artefact
        # marker_y is the height of the yellow marker, we use it to slow down when getting close to artefacts
        # marker_x is the idel column that we chase
        # distance_px is the error between our current orientatiion and the ideal column

        llpython = [1, marker_x, marker_y, warped_x, warped_y, best_run, distance_px, 0]

        contours, _ = cv2.findContours(
            green_mask | purple_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        if len(contours) > 0:

            largestContour = max(contours, key=cv2.contourArea)

    else:

        cv2.putText(
            image,
            "Dist: N/A",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )

    return largestContour, image, llpython

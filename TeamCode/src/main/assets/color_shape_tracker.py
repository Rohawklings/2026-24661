import cv2
import numpy as np

# robot -> camera: llrobot[0] = lock number (0 = no lock, changes on each X press)
# camera -> robot: [lock number, found, x error (-1..1), area fraction, hue, shape]
MIN_SAT, MIN_VAL = 90, 60      # ignores gray, white, black
HUE_TOL = 10
MIN_AREA = 0.003               # fraction of the image
NAMES = {0: "none", 1: "triangle", 2: "rectangle", 3: "circle", 4: "other"}

lock_id = 0
hue = None
shape = 0
last_pos = None


def mask_for(hsv, h):
    diff = np.abs(hsv[:, :, 0].astype(np.int16) - h)
    diff = np.minimum(diff, 180 - diff)          # red wraps around
    m = (diff <= HUE_TOL) & (hsv[:, :, 1] >= MIN_SAT) & (hsv[:, :, 2] >= MIN_VAL)
    return cv2.morphologyEx(m.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))


def blobs(mask):
    found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    return [c for c in found if cv2.contourArea(c) >= MIN_AREA * mask.size]


def classify(c):
    p = cv2.arcLength(c, True)
    sides = len(cv2.approxPolyDP(c, 0.035 * p, True))
    roundness = 4 * np.pi * cv2.contourArea(c) / (p * p)
    if sides == 3:
        return 1
    if sides == 4:
        return 2
    if sides > 4 and roundness > 0.75:
        return 3
    return 4


def runPipeline(image, llrobot):
    global lock_id, hue, shape, last_pos
    height, width = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    wanted = int(llrobot[0])

    if wanted == 0:
        lock_id, hue, last_pos = 0, None, None
    elif wanted != lock_id:
        # Learn from the middle of the view so the background matters less
        mid = hsv[height // 5: 4 * height // 5, width // 5: 4 * width // 5]
        good = (mid[:, :, 1] >= MIN_SAT) & (mid[:, :, 2] >= MIN_VAL)
        if np.count_nonzero(good) > MIN_AREA * width * height:
            h = int(np.argmax(np.bincount(mid[:, :, 0][good], minlength=180)))
            found = blobs(mask_for(hsv, h))
            if found:
                biggest = max(found, key=cv2.contourArea)
                lock_id, hue, shape, last_pos = wanted, h, classify(biggest), None

    contour = np.array([[]])
    out = [lock_id, 0, 0, 0, 0 if hue is None else hue, shape, 0, 0]

    if hue is not None and wanted == lock_id:
        matches = []
        for c in blobs(mask_for(hsv, hue)):
            x, y, w, h = cv2.boundingRect(c)
            center = (x + w / 2.0, y + h / 2.0)
            near = last_pos is not None and np.hypot(center[0] - last_pos[0], center[1] - last_pos[1]) < width * 0.12
            if classify(c) == shape or near:     # "near" rides out shape flicker
                matches.append((c, center, near))
        if matches:
            pool = [m for m in matches if m[2]] or matches
            contour, last_pos, _ = max(pool, key=lambda m: cv2.contourArea(m[0]))
            out[1] = 1
            out[2] = (last_pos[0] - width / 2.0) / (width / 2.0)
            out[3] = cv2.contourArea(contour) / float(width * height)
            cv2.drawContours(image, [contour], -1, (255, 255, 255), 2)

    label = "press X" if hue is None else "hue %d %s" % (hue, NAMES[shape])
    cv2.putText(image, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return contour, image, out
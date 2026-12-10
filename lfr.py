import sensor, image

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA) # 320x240 pixels
sensor.skip_frames(time=2000)

sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
range = 80

# Colour thresholds: L min/max, A min/max, B min/max
blue   = (20, 100, -60, 0, -60, -5)      # perfect, unchanged
yellow = (28, 100, -12, 10, 14, 80)      # in between loose and strict

sensor.set_auto_exposure(True)   # LOWER = darker

COLOURS = [
    ("Blue",   blue,   (255, 0, 0)),      # red cross
    ("Yellow", yellow, (255, 0, 255)),    # purple cross
]

while True:
    img = sensor.snapshot()

    # Horizontal line right across the middle (y = 120)
    img.draw_line((0, 120, 320, 120), color=(255, 255, 255), thickness=1)

    # ---- Measuring tool: LAB colour at the centre ----


    # 1. Gather the largest blob for each colour
    candidates = []
    for name, threshold, box_colour in COLOURS:
        blobs = img.find_blobs([threshold], pixels_threshold=500, area_threshold=500, merge=True)
        if blobs:
            biggest = max(blobs, key=lambda b: b.pixels)
            candidates.append((biggest, name, box_colour))

    # 2. Pick ONLY the single largest blob overall (max box = 1)
    if candidates:
        best_blob, name, box_colour = max(candidates, key=lambda item: item[0].pixels)
        cx = best_blob.cx
        cy = best_blob.cy

        # Convert X from (0..320) to (-50..50), with 0 at center (160)


        # Draw cross at detected center and pink marker box on the middle line
        img.draw_cross((cx, cy), color=box_colour)
        img.draw_rectangle((cx - 5, 115, 10, 10), color=(255, 192, 203), thickness=1, fill=False)

        if cx > 180 - (range/ 2 ) and cx < 180 + (range/2):
            print("Forward")
        elif cx > 180 - range / 2 :
            print ("Right")
        else :
            print ("Left")





    # Small white square marking the center measuring spot (160, 120)

import cv2

def main():
    # Initialize webcam (0 = default camera)
    cam = cv2.VideoCapture(1)

    # Capture one frame
    ret, frame = cam.read()

    if ret:
        cv2.imwrite("captured_image.png", frame)

    else:
        print("Failed to capture image.")

    cam.release()
    return "captured_image.png"

import cv2
import numpy as np
from ultralytics import YOLO
import copy
from scipy import signal
import time
import matplotlib.pyplot as plt
import math

TABLE_WIDTH = 255  # (cm)
TABLE_HEIGHT = 129  # (cm)
SCREEN_WIDTH = TABLE_WIDTH * 4
SCREEN_HEIGHT = TABLE_HEIGHT * 4


# ->
def remove_no_green_pixels(img):
    x_p = int(960 / 2 + 60)
    x_m = int(960 / 2 - 60)
    y_p = int(1280 / 2 + 60)
    y_m = int(1280 / 2 - 60)

    green_test = copy.deepcopy(img)[x_m: x_p, y_m: y_p]

    b = green_test[:, :, 0]
    g = green_test[:, :, 1]
    r = green_test[:, :, 2]

    b_mean = np.mean(b)
    g_mean = np.mean(g)
    r_mean = np.mean(r)

    mask = ((int(b_mean - 20) < img[:, :, 0]) & (img[:, :, 0] < int(b_mean + 20)) &
            (int(g_mean - 20) < img[:, :, 1]) & (img[:, :, 1] < int(g_mean + 20)) &
            (int(r_mean - 20) < img[:, :, 2]) & (img[:, :, 2] < int(r_mean + 20)))

    out = np.zeros(img.shape[0:3], dtype=int)
    out[mask] = 255
    return out

def preProcessing(imgGray):
    """ A function used to pre-process gray images to make it suitable to work with.

        Parameters: gray img (matrix): matrix image
        Returns: imgThres(matrix): Processed matrix image
    """
    img_uint8 = imgGray.astype(np.uint8)
    imgGray = cv2.cvtColor(img_uint8, cv2.COLOR_BGR2GRAY)
    # 2 - Denoise image
    imgBlur = cv2.fastNlMeansDenoising(imgGray, h=10)
    # imgBlur2 = cv2.GaussianBlur(imgGray,(5,5),1)  # another way of denoising

    # 3 - Removing unnecessary details such as writing
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (50, 50))
    morph = cv2.morphologyEx(imgBlur, cv2.MORPH_CLOSE, kernel, iterations=3)

    # 4 - Edge detection using canny
    imgCanny = cv2.Canny(morph, 75, 200)
    # imgCanny2 = cv2.Canny(imgBlur,75,200) # without morph

    # 5- Extra preprocessing Dilation and Erosion( Mostly we don't needs them )
    kernel = np.ones((5, 5))
    imgDial = cv2.dilate(imgCanny, kernel, iterations=1)
    imgThres = cv2.erode(imgDial, kernel, iterations=1)
    return imgThres

def cornerDetector(img):
    """ A function used to highlight all the contours in the image and
        find the corners of the biggest one.

        Parameters: img (matrix): matrix image
        Returns: corners(Array): return the biggest contours corner pixel points
    """
    # biggest contours corner points saved in an array
    corners = np.array([])
    # initalize the max area
    maxArea = 0
    # calling method find contours to find all contours in the image
    contours, _ = cv2.findContours(img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

    # loop through each contour in the image
    for cnt in contours:
        # svae its area size
        area = cv2.contourArea(cnt)
        # if area smaller than 6k ignore it
        if area > 6000:
            # if we want to see all contours uncomment this
            # cv2.drawContours(imgCopy, cnt, -1, (0, 0, 255), 2)
            # Calculate the contour curves length we need it for approximation points (the bigger the accurate)
            epsilon = 0.05 * cv2.arcLength(cnt, True)
            # An approximation of the edges points ( corner points)
            approx = cv2.approxPolyDP(cnt, epsilon, True)
            # if this contour has bigger area and it has 4 points edges ( meaning it is a square such as paper)
            if area > maxArea and len(approx) == 4:
                corners = approx
                maxArea = area
    return corners

# ->
def binary_kernel(img):
    '''
    gets a gray scaled image
    finds areas with white
    returns gray scaled image (with binary values 0 or 255)
    '''

    PIXEL_AMOUNT_THRESHOLD = 5

    K_SIZE = 15

    kernel = np.ones((K_SIZE, K_SIZE, K_SIZE))

    sum_mat = signal.convolve(img, kernel, mode="same")
    # sum_mat = signal.convolve2d(img, kernel, mode="same")
    # sum_mat = (K_SIZE**2) * cv2.blur(img, K_SIZE)

    mask = sum_mat[:, :] >= PIXEL_AMOUNT_THRESHOLD * 255

    img[mask] = 255
    return img

def format_corners(corners):
    output = []
    for i in range(corners.shape[0]):
        output.append([int(corners[i, 0, 0]), int(corners[i, 0, 1])])
    return [output[1]] + [output[2]] + [output[0]] + [output[3]]

def sort_corners(corners):
    corners_sorted = [(0, 0) for i in range(0, 4)]

    for corner in corners:
        if corner[0] < 960 / 2 and corner[1] < 1280 / 2:
            corners_sorted[0] = corner

        if corner[0] > 960 / 2 and corner[1] < 1280 / 2:
            corners_sorted[1] = corner

        if corner[0] < 960 / 2 and corner[1] > 1280 / 2:
            corners_sorted[2] = corner

        if corner[0] > 960 / 2 and corner[1] > 1280 / 2:
            corners_sorted[3] = corner

    return corners_sorted

def corners_detection(img):
    # Output images size
    width = 960
    height = 1280
    # Reading input images
    new_img = remove_no_green_pixels(img)

    image = binary_kernel(new_img)
    # resizing image (for better quality)
    # img = cv2.resize(img, (width, height))
    # Process image before detecting
    processedImg = preProcessing(image)

    # Get corners points
    corners = cornerDetector(processedImg)
    corners = format_corners(corners)
    for corner in corners:
        cv2.circle(img, (corner[0], corner[1]), 2, (0, 255, 0), 20)

    return sort_corners(corners)

# ---------------------------------------------
# Image Transformation
# ---------------------------------------------
def four_point_perspective_transformation(src_img, corners):
    pts1 = np.float32(corners)
    pts2 = np.float32([[0, 0], [SCREEN_WIDTH, 0], [0, SCREEN_HEIGHT], [SCREEN_WIDTH, SCREEN_HEIGHT]])

    M = cv2.getPerspectiveTransform(pts1, pts2)

    dst = cv2.warpPerspective(src_img, M, (SCREEN_WIDTH, SCREEN_HEIGHT))
    return dst

def crop_image(image, corners):
    image_arr = np.array(image)

    # Crop image
    image = image_arr[corners[0][1]:corners[2][1], corners[0][0]:corners[1][0]]

    # Convert array to image
    # image1 = Image.fromarray(image_arr)

    return image

def straighten_image(image, corners):
    height, width = image.shape[:2]

    # Define the rotation center
    center = (width // 2, height // 2)

    # Define the rotation angle
    angle = math.degrees(math.atan((corners[0][0] - corners[2][0]) / (corners[2][1] - corners[0][1])))

    # Define the scaling factor
    scale = 1.0  # No scaling

    # Get the rotation matrix
    rotation_matrix = cv2.getRotationMatrix2D(center, angle, scale)

    # Perform the rotation
    rotated_image = cv2.warpAffine(image, rotation_matrix, (width, height))
    return rotated_image

# ---------------------------------------------
# Ball Detection
# ---------------------------------------------
def yolo_find_balls(img, model):
    results = model(img, conf=0.4)
    result = results[0]
    result.names[0] = ""
    result.show()
    return result

def separate_balls(result, img):
    lst_images = []
    for box in result.boxes:
        corners = box.xyxy[0].int().tolist()
        x1 = corners[0]
        y1 = corners[1]
        x2 = corners[2]
        y2 = corners[3]
        sep_ball_img = img[y1:y2, x1:x2]
        lst_images.append([sep_ball_img, box, box.conf.item()])

    return lst_images

def find_center_box(box):
    corners = box.xyxy[0].int().tolist()
    x1 = corners[0]
    y1 = corners[1]
    x2 = corners[2]
    y2 = corners[3]
    center_x = (x1 + x2) / 2
    center_y = (y1 + y2) / 2
    return (center_x, center_y)

def shade_check(lst_ball_images_and_boxes):
    for img_and_box1 in lst_ball_images_and_boxes:
        ball_box1 = img_and_box1[1]
        center1 = find_center_box(ball_box1)
        for img_and_box2 in lst_ball_images_and_boxes:
            ball_box2 = img_and_box2[1]
            center2 = find_center_box(ball_box2)
            if center1 != center2 and abs(center1[0] - center2[0]) < 50 and abs(center1[1] - center2[1]) < 50:
                # print("shade detected")
                if ball_box1.conf.item() < img_and_box2[2]:
                    img_and_box1 = None
                else:
                    img_and_box2 = None

    return lst_ball_images_and_boxes

# ->
def convert_to_binary_img_white(img, thresh):
    rows, cols = img.shape[:2]
    img_RGB = img.copy()
    img = cv2.cvtColor(img_RGB, cv2.COLOR_BGR2GRAY)
    for i in range(rows):
        for j in range(cols):
            sum_pixel = int(img_RGB[i, j][0]) + int(img_RGB[i, j][1]) + int(img_RGB[i, j][2])
            if sum_pixel >= thresh:
                img[i, j] = 255
            else:
                img[i, j] = 0

    return img

# ->
def convert_to_binary_img_black(img):
    '''
    gets an rgb image
    return grayscaled image (binary values 0 or 255)
    '''
    mask = img[:, :, 0] + img[:, :, 1] + img[:, :, 2] > 150

    out = np.zeros(img.shape[0:2])

    out[mask] = 255

    return out

# ->

def detect_striped_or_full(img):
    hsv_img = cv2.cvtColor(img, cv2.COLOR_BGR2HSV_FULL)
    white_pixels_counter = 0

    for i in range(hsv_img.shape[0]):
        for j in range(hsv_img.shape[1]):
            if hsv_img[i, j, 2] >= 230 and hsv_img[i, j, 1] <= 60:
                white_pixels_counter += 1

    # print(white_pixels_counter)
    # cv2.imshow('b', img)
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()

    return white_pixels_counter

def striped_full_or_white(lst_ball_images_and_boxes, black_ball):
    striped = {}
    full = {}

    for i in range(len(lst_ball_images_and_boxes)):
        ball_box = lst_ball_images_and_boxes[i][1]
        center = find_center_box(ball_box)
        im = lst_ball_images_and_boxes[i][0]
        white_value = detect_striped_or_full(im)
        if center != black_ball:
            if white_value > 20:
                striped[white_value] = center
            else:
                full[white_value] = center

    striped = [x[1] for x in sorted(striped.items(), key=lambda item: -item[0])]
    full = [x[1] for x in sorted(full.items(), key=lambda item: item[0])]
    return striped[1:], full, striped[0]

# ->
def detect_black(lst_ball_images):
    min_white = 100000000
    black_ball = (0, 0)
    for ball_img in lst_ball_images:
        bi_img = convert_to_binary_img_black(ball_img[0])  # only black and white
        sum_white = np.sum(bi_img)
        ball_box = ball_img[1]
        corners = ball_box.xyxy[0].int().tolist()
        x1 = corners[0]
        y1 = corners[1]
        x2 = corners[2]
        y2 = corners[3]

        if sum_white < min_white:
            min_white = sum_white
            black_ball = ((x1 + x2) / 2, (y1 + y2) / 2)

    return black_ball


def ball_detection(img, model):
    black_ball = (0, 0)
    result = yolo_find_balls(img, model)
    lst_ball_images_and_boxes = separate_balls(result, img)
    lst_ball_images_and_boxes = shade_check(lst_ball_images_and_boxes)
    black_ball = detect_black(lst_ball_images_and_boxes)

    lst_stripped_balls, lst_full_balls, white_ball = striped_full_or_white(lst_ball_images_and_boxes, black_ball)
    print(lst_stripped_balls)
    print(lst_full_balls)
    print(white_ball)
    print(black_ball)

    return (ball_lst_from_pixel_to_cm(lst_stripped_balls), ball_lst_from_pixel_to_cm(lst_full_balls),
            ball_from_pixel_to_cm(white_ball), ball_from_pixel_to_cm(black_ball))

# TO DO : FIX TO ACTUAL PIXEL TO CM BY IMG DATA
def ball_from_pixel_to_cm(ball):
    return (ball[0] / 4, ball[1] / 4)

def ball_lst_from_pixel_to_cm(lst_all_balls_pixels):
    new_lst = []
    for i in range(len(lst_all_balls_pixels)):
        new_lst.append((lst_all_balls_pixels[i][0] / 4, lst_all_balls_pixels[i][1] / 4))
    return new_lst


def main():
    tot_time = time.time()

    yolo_time = time.time()
    model = YOLO("yoloe-26n-seg.pt")
    model.set_classes(["billiard ball on green background maybe near other balls"])
    end_yolo_time = time.time()
    print(f'yolo time: {end_yolo_time - yolo_time:.2f} seconds')

    src_path = input("Enter the source image path: ")
    src_img = cv2.imread(src_path)


    corners_time = time.time()
    corners1 = corners_detection(copy.deepcopy(src_img))
    image = straighten_image(copy.deepcopy(src_img), corners1)
    image = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    corners = corners_detection(image)
    end_corners_time = time.time()
    print(f'find corners time: {end_corners_time - corners_time:.2f} seconds')

    trian_time = time.time()
    s_img = crop_image(image, corners)
    end_trian_time = time.time()
    print(f'triangulation time: {end_trian_time - trian_time:.2f} seconds')

    detect_balls_time = time.time()
    ball_detected = ball_detection(s_img, model)
    print("ball detection: ", ball_detected)
    end_ball_detect_time = time.time()
    print(f'ball detect time: {end_ball_detect_time - detect_balls_time:.2f} seconds')

    end_tot_time = time.time()
    print(f'total algorithem time: {end_tot_time - tot_time:.2f} seconds')
    return ball_detected


if __name__ == '__main__':
    main()
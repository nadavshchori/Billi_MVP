import cv2
import numpy as np
from ultralytics import YOLO
import copy
from scipy import signal
import time
import matplotlib.pyplot as plt
import math

TABLE_WIDTH = 280  # (cm)
TABLE_HEIGHT = 150  # (cm)
SCREEN_WIDTH = TABLE_WIDTH * 4
SCREEN_HEIGHT = TABLE_HEIGHT * 4

CORNER_OFFSETS = [(53, -45), (-46, -45), (46, 48), (-53, 48)]

# ---------------------------------------------
# Image Transformation
# ---------------------------------------------
def four_point_perspective_transformation(src_img, corners):
    pts1 = np.float32(corners)
    pts2 = np.float32([[0, 0], [SCREEN_WIDTH, 0], [0, SCREEN_HEIGHT], [SCREEN_WIDTH, SCREEN_HEIGHT]])

    M = cv2.getPerspectiveTransform(pts1, pts2)

    dst = cv2.warpPerspective(src_img, M, (SCREEN_WIDTH, SCREEN_HEIGHT))
    return dst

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

def rearrange(corners):
    good_order = [0,0,0,0]
    for cor in corners:
        if cor[0][0][1] > 960/2:

            if cor[0][0][0] < 1280/2:
                good_order[0] = cor

            else:
                good_order[1] = cor

        else:
            if cor[0][0][0] < 1280/2:
                good_order[2] = cor

            else:
                good_order[3] = cor
    return good_order



def find_corners(image):
    if image is None:
        raise ValueError("Image not loaded. Please check the image path.")

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    aruco_dict = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_6X6_250
    )
    parameters = cv2.aruco.DetectorParameters()

    detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

    corners, ids, rejected = detector.detectMarkers(gray)
    corners = rearrange(corners)
    corners_table = []
    for i in range(len(corners)):
        corners_table.append((corners[i][0, 0, 0] + CORNER_OFFSETS[i][0], corners[i][0, 0 ,1] + CORNER_OFFSETS[i][1]))
    return corners_table


def crop_image(image, corners):
    image_arr = np.array(image)

    # Crop image
    image = image_arr[corners[0][0]:corners[1][0], corners[0][1]:corners[3][1]]
    # Convert array to image
    # image1 = Image.fromarray(image_arr)

    return image

def four_point_perspective_transformation(src_img, corners):
    pts1 = np.float32([corners[3], corners[2], corners[1], corners[0]])
    pts2 = np.float32([[0, 0], [SCREEN_WIDTH, 0], [0, SCREEN_HEIGHT], [SCREEN_WIDTH, SCREEN_HEIGHT]])

    M = cv2.getPerspectiveTransform(pts1, pts2)

    dst = cv2.warpPerspective(src_img, M, (SCREEN_WIDTH, SCREEN_HEIGHT))

    plt.imshow(dst)
    plt.show()
    return dst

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
def calc_white(img):
    hsv_img = cv2.cvtColor(img, cv2.COLOR_BGR2HSV_FULL)
    white_pixels_counter = 0

    for i in range(hsv_img.shape[0]):
        for j in range(hsv_img.shape[1]):
            if hsv_img[i, j, 2] >= 230 and hsv_img[i, j, 1] <= 100:
                white_pixels_counter += 1

    print(white_pixels_counter)
    cv2.imshow('b', img)
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    return white_pixels_counter

def striped_full_or_white(lst_ball_images_and_boxes, black_ball):
    striped = {}
    full = {}

    for i in range(len(lst_ball_images_and_boxes)):
        ball_box = lst_ball_images_and_boxes[i][1]
        center = find_center_box(ball_box)
        im = lst_ball_images_and_boxes[i][0]
        white_value = calc_white(im)
        if center != black_ball:
            if white_value > 20:
                striped[(white_value, i)] = center
            else:
                full[(white_value, i)] = center

    striped = [x[1] for x in sorted(striped.items(), key=lambda item: -item[0][0])]
    full = [x[1] for x in sorted(full.items(), key=lambda item: item[0][0])]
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
    return (ball_lst_from_pixel_to_cm(lst_stripped_balls), ball_lst_from_pixel_to_cm(lst_full_balls),
            ball_from_pixel_to_cm(white_ball), ball_from_pixel_to_cm(black_ball))

def ball_from_pixel_to_cm(ball):
    return (ball[0] / 4, ball[1] / 4)

def ball_lst_from_pixel_to_cm(lst_all_balls_pixels):
    new_lst = []
    for i in range(len(lst_all_balls_pixels)):
        new_lst.append((lst_all_balls_pixels[i][0] / 4, lst_all_balls_pixels[i][1] / 4))
    return new_lst

def main(src_path):
    model = YOLO("yoloe-26n-seg.pt")
    model.set_classes(["billiard ball on green background maybe near other balls"])
    src_img = cv2.imread(src_path)
    corners = find_corners(src_img)
    im = four_point_perspective_transformation(src_img, corners)
    ball_detected = ball_detection(im, model)
    return ball_detected

if __name__ == '__main__':
    main("photo1.jpg")
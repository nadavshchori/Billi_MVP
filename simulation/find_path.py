import math
import random
from typing import List,Union
import numpy as np
import heapq
from simulation.path_planner import *
import time

# ============================================================================
# CONFIGURATION CONSTANTS
# ============================================================================

MAX_FULL_BALLS_NUMBER = 7
MAX_STRIPED_BALLS_NUMBER = 7

TABLE_WIDTH = 255  # (cm)
TABLE_LENGTH = 129  # (cm)

BALL_DIAMETER = 6  # Ball diameter (cm)
BALL_RADIUS = BALL_DIAMETER / 2  # Ball radius (cm)
SAFETY_DISTANCE_BALL = 5  #distance to stay away from the balls (cm)

ROBOT_WIDTH = 27.67 # cm
ROBOT_LENGTH = 27.67 # cm
ROBOT_RADIUS = max(ROBOT_LENGTH, ROBOT_WIDTH)/2 #cm

WHEEL_WIDTH = 7.0 # cm
WHEEL_LENGTH = 8.15 # cm
WHEEL_RADIUS = max(WHEEL_WIDTH, WHEEL_LENGTH)/2 #cm

LENGTH_DISTANCE_BETWEEN_WHEELS = 17.77 # cm
WIDTH_DISTANCE_BETWEEN_WHEELS = 17.77 # cm


CUE_OFFSET = 10 # cm


# ============================================================================
# Input
# ============================================================================

# input_positions = [
#      (random.randint(int(BALL_RADIUS), int(TABLE_WIDTH - BALL_RADIUS)), random.randint(int(BALL_RADIUS), int(TABLE_HEIGHT - BALL_RADIUS)))
#          for _ in range(16) ]

# If a ball is off the table his position is (0, 0)


# ============================================================================
# Utilities
# ============================================================================
class Point:
    def __init__ (self, x: float, y: float):
        self.x = x
        self.y = y
        self.r = math.sqrt(x*x + y*y)
        self.theta = math.atan2(y, x)

    def distance_to(self, point):
        return math.sqrt(self.r**2 + point.r**2)

    def __str__(self):
        return f'({self.x}, {self.y})'

class Line:
    def __init__(self, p1 : Point, p2 : Point):
        self.p1 = p1
        self.p2 = p2

class Ball:
    def __init__(self, pos : Point):
        self.pos = pos

    def get_pos(self):
        return self.pos

    def set_pos(self, pos):
            self.pos = pos

    def __str__(self):
        return f"X {self.pos.x}, Y {self.pos.y}"

class Circle:
    def __init__(self, center : Point, radius: float):
        self.center = center
        self.radius = radius

class Pocket:
    def __init__(self, pos: Point):
        self.pos = pos

    def __str__(self):
        return f"X {self.pos.x}, Y {self.pos.y}"


def if_valid_robot_location(pos: Point):
    return (ROBOT_WIDTH  / 2 <= pos.x <= TABLE_WIDTH - ROBOT_WIDTH / 2  and
            ROBOT_LENGTH  / 2 <= pos.y <= TABLE_LENGTH - ROBOT_LENGTH / 2)

class Robot:
    def __init__(self):
        self.pos = (ROBOT_WIDTH / 2, ROBOT_LENGTH / 2) # center of the robot
        self.theta = 0 # Angle between the robot's orientation and the x-axis
    def get_pos(self):
        return self.pos
    def set_pos(self, pos):
        self.pos = pos
    def get_theta(self):
        return self.theta
    def set_theta(self, theta):
        self.theta = theta

class Table:
    def __init__(self, corners : List[Point], pockets : List[Pocket],
                 cue_ball : Ball, full_balls : List[Ball],
                 striped_balls : List[Ball], black_ball : Ball,
                 off_table_balls : int, robot : Robot):
        self.corners = corners
        self.pockets = pockets
        self.cue_ball = cue_ball
        self.full_balls = full_balls
        self.striped_balls = striped_balls
        self.black_ball = black_ball
        self.on_table_balls = self.full_balls + self.striped_balls + [self.black_ball]
        self.off_table_balls = off_table_balls
        self.robot = robot


    def is_edge_valid(self, v1: Point, v2 : Point, forbidden_areas : List[Union[Circle, Line]]):
        for area in forbidden_areas:
            if isinstance(area, Circle):
                if v1.x - v2.x == 0:
                    intersection = find_intersections_vertical_line_circle(area.center, area.radius, v1.x)
                else:
                    m = (v1.y - v2.y) / (v1.x - v2.x)
                    b = v1.y - m * v1.x
                    intersection = find_intersections_line_with_circle(area.center, area.radius, m, b)

                if len(intersection) == 1:
                    if is_between_two_points(intersection[0], v1, v2):
                        return False

                elif len(intersection) == 2:
                    if is_between_two_points(intersection[0], v1, v2):
                        return False
                    if is_between_two_points(intersection[1], v1, v2):
                        return False
                    if is_between_two_points(v1, intersection[0], intersection[1]):
                        return False
                    if is_between_two_points(v2, intersection[0], intersection[1]):
                        return False

        return True

    def get_wheels_position(self, pos: Point, theta: float):
        half_l = LENGTH_DISTANCE_BETWEEN_WHEELS / 2
        half_w = WIDTH_DISTANCE_BETWEEN_WHEELS / 2
        local_offsets = [
            (half_l, half_w),
            (half_l, -half_w),
            (-half_l, half_w),
            (-half_l, -half_w),
        ]

        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        wheels = []
        for lx, ly in local_offsets:
            wx = pos.x + lx * cos_t - ly * sin_t
            wy = pos.y + lx * sin_t + ly * cos_t
            wheels.append(Point(wx, wy))
        return wheels

    def can_robot_pass(self, v1: Point, v2: Point, forbidden_areas : List[Union[Circle, Line]]) -> bool:
        wheels_pos_v1 = self.get_wheels_position(v1, 0)
        wheels_pos_v2 = self.get_wheels_position(v2, 0)

        return (self.is_edge_valid(wheels_pos_v1[0], wheels_pos_v2[0], forbidden_areas)
                and self.is_edge_valid(wheels_pos_v1[1], wheels_pos_v2[1], forbidden_areas)
                and self.is_edge_valid(wheels_pos_v1[2], wheels_pos_v2[2], forbidden_areas)
                and self.is_edge_valid(wheels_pos_v1[3], wheels_pos_v2[3], forbidden_areas))

    def find_shortest_path(self, chosen_point = Point(-1, -1)):
        HEIGHT_DELTA = 8 #cm
        WIDTH_DELTA = 8 #cm

        initial = Point(self.robot.get_pos()[0], self.robot.get_pos()[1])
        cue = self.cue_ball.get_pos()
        end = (cue.x, cue.y)

        forbidden_areas = find_forbidden_areas(self, WHEEL_RADIUS, False)
        G = Graph()
        initial_node = G.add_node(initial)
        end_node = G.add_node(cue)
        curr_edge = Edge(initial_node, end_node, two_point_dist(initial_node.point, end_node.point))

        if self.can_robot_pass(curr_edge.v1.point, curr_edge.v2.point, forbidden_areas):
            G.add_edge(curr_edge)

        for x in range(int(ROBOT_RADIUS), int(TABLE_WIDTH) - int(ROBOT_RADIUS), WIDTH_DELTA):
            for y in range(int(ROBOT_RADIUS), int(TABLE_LENGTH) - int(ROBOT_RADIUS), HEIGHT_DELTA):
                curr_point = Point(x, y)
                curr_node = G.add_node(curr_point)

                for node in G.nodes:
                    curr_edge = Edge(curr_node, node, two_point_dist(curr_node.point, node.point))
                    if self.can_robot_pass(curr_edge.v1.point, curr_edge.v2.point, forbidden_areas):
                        G.add_edge(curr_edge)
        predecessors = G.dijkstra()

        path = retrace(predecessors)

        if path != -9999:
            point_path = []

            for index in path:
                point_path.append(G.get_node_from_id(index).point)

            coor_path = []
            for point in point_path:
                coor_path.append((point.x, point.y))

            return G.edges, G.nodes, coor_path
        return G.edges, G.nodes, path

def add_rotation_to_the_end_of_path(path, target_ball):
    end_point = path[-1][0]
    print(end_point)
    target_point = (target_ball.pos.x, target_ball.pos.y)
    theta = math.atan2(target_point[1] - end_point[1], target_point[0] - end_point[0])
    new_path = []
    for lst in path:
        new_path.append(lst)
    return new_path + [[(-1, theta)]]

def retrace(lst):
    try:
        output = [1]
        i = 1
        while lst[int(i)] != 0:
            i = lst[i]
            output.append(i)
        output.append(lst[i])
        return output[::-1]
    except:
        return -9999

def get_normalized_direction(p1: Point, p2: Point):
    size = two_point_dist(p1, p2)
    norm_dir = ((p2.x - p1.x)/size, (p2.y - p1.y)/size)
    return norm_dir

def two_point_dist(p1, p2):
    return math.sqrt((p1.x - p2.x)**2 + (p1.y - p2.y)**2)

def make_ball_from_pos(pos):
    return Ball(Point(pos[0], pos[1]))

def initialise_table(lst_stripped_balls, lst_full_balls, white_ball, black_ball) -> Table:
    corners = [Point(0, 0),
               Point(0, TABLE_LENGTH),
               Point(TABLE_WIDTH, TABLE_LENGTH),
               Point(TABLE_WIDTH, 0)]

    pockets = [Pocket(Point(0, 0)),
               Pocket(Point(TABLE_WIDTH / 2, 0)),
               Pocket(Point(TABLE_WIDTH, 0)),
               Pocket(Point(0, TABLE_LENGTH)),
               Pocket(Point(TABLE_WIDTH / 2, TABLE_LENGTH)),
               Pocket(Point(TABLE_WIDTH, TABLE_LENGTH))]

    off_the_table =  14 - len(lst_full_balls) - len(lst_stripped_balls)

    return Table(corners, pockets, make_ball_from_pos(white_ball), [make_ball_from_pos(ball) for ball in lst_full_balls],
                 [make_ball_from_pos(ball) for ball in lst_stripped_balls], make_ball_from_pos(black_ball), off_the_table, Robot())

# ============================================================================
# Choose ball algorithm
# ============================================================================

def find_forbidden_areas(table : Table, safety_distance: float, cue_ball : bool = False) -> List[Union[Circle, Line]]:
    forbidden_areas = []
    for ball in table.full_balls + table.striped_balls + [table.black_ball]:
        forbidden_areas.append(Circle(ball.pos, BALL_RADIUS + safety_distance))

    if cue_ball:
        forbidden_areas.append(Circle(table.cue_ball.pos, CUE_OFFSET))

    forbidden_areas.append(Line(table.corners[0], table.corners[1]))
    forbidden_areas.append(Line(table.corners[1], table.corners[2]))
    forbidden_areas.append(Line(table.corners[2], table.corners[3]))
    forbidden_areas.append(Line(table.corners[3], table.corners[0]))

    return forbidden_areas

def calc_difficulty(d1: float, d2: float, theta : float) -> float:
    if theta >= 60:
        return math.inf
    return d1 * d2 /  (2 * math.cos(math.radians(theta)))

def calc_distance(point1: Point, point2: Point) -> float:
    return math.sqrt((point1.x - point2.x)**2 + (point1.y - point2.y)**2)

def calc_theta(cue_pos: Point, ball_pos : Point, pocket_pos : Point) -> float:
    ab = calc_distance(cue_pos, ball_pos)
    bc = calc_distance(ball_pos, pocket_pos)
    ac = calc_distance(cue_pos, pocket_pos)
    theta = 180 - math.degrees(math.acos((ab**2 + bc**2 - ac**2) / (2*ab*bc)))
    return theta

def find_intersections_line_with_circle(center : Point, r : float, m : float, b : float) -> List[Point]:
    A = 1 + m**2
    B = 2 * (m * (b - center.y) - center.x)
    C = center.x**2 + (b - center.y)**2 - r**2

    discriminant = B**2 - 4 * A * C

    if discriminant < 0:
        return []
    elif discriminant == 0:
        x = -B / (2 * A)
        y = m * x + b
        return [Point(x, y)]
    else:
        sqrt_discriminant = math.sqrt(discriminant)
        x1 = (-B + sqrt_discriminant) / (2 * A)
        x2 = (-B - sqrt_discriminant) / (2 * A)
        y1 = m * x1 + b
        y2 = m * x2 + b
        return [Point(x1, y1), Point(x2, y2)]

def find_intersections_vertical_line_circle(center : Point, radius : float, line_x : float) -> List[Point]:
    dx = line_x - center.x
    discriminant = radius**2 - dx**2
    if discriminant < 0:
        return []

    if math.isclose(discriminant, 0, abs_tol=1e-9):
        return [Point(line_x, center.y)]

    dy = math.sqrt(discriminant)
    y1 = center.y + dy
    y2 = center.y - dy

    return [Point(line_x, y1), Point(line_x, y2)]

def find_intersections_two_lines(point1 : Point, point2 : Point, point3 : Point, point4  :Point) -> List[Point]:
    a1 = point2.y - point1.y
    b1 = point1.x - point2.x
    c1 = a1 * point1.x + b1 * point1.y

    a2 = point4.y - point3.y
    b2 = point3.x - point4.x
    c2 = a2 * point3.x + b2 * point3.y

    determinant = a1*b2 - a2*b1

    if determinant == 0:
        return []
    else:
        x = (b2*c1 - b1*c2)/determinant
        y = (a1*c2 - a2*c1)/determinant
        return [Point(x, y)]

def is_between_two_points(point : Point, p1 : Point, p2 : Point) -> bool:
    if p2.x >= point.x >= p1.x or p1.x >= point.x >= p2.x:
        if p2.y >= point.y >= p1.y or p1.y >= point.y >= p2.y:
            return True
    return False

def is_free_way(point1 : Point, point2 : Point, forbidden_areas : List[Union[Circle, Line]]) -> bool:
    if (point1.x - point2.x) == 0:
        for area in forbidden_areas:
            if isinstance(area, Circle):
                if area.center == point2 or area.center == point1:  # if the forbidden area is the ball itself skip
                    continue

                intersections = find_intersections_vertical_line_circle(area.center, area.radius, point1.x)
                if len(intersections) == 1:
                    if is_between_two_points(intersections[0], point1, point2):
                        return False

                elif len(intersections) == 2:
                    intersection_point_1 = intersections[0]
                    intersection_point_2 = intersections[1]
                    if is_between_two_points(intersection_point_1, point1, point2):
                        return False
                    if is_between_two_points(intersection_point_2, point1, point2):
                        return False
        return True

    m = (point1.y - point2.y) / (point1.x - point2.x)
    b = point1.y - m * point1.x

    for area in forbidden_areas:
        if isinstance(area, Circle):
            if area.center == point2 or area.center == point1: # if the forbidden area is the ball itself skip
                continue

            intersections = find_intersections_line_with_circle(area.center, area.radius, m, b)
            if len(intersections) == 1:
                if is_between_two_points(intersections[0], point1, point2):
                    return False

            elif len(intersections) == 2:
                intersection_point_1 = intersections[0]
                intersection_point_2 = intersections[1]
                if is_between_two_points(intersection_point_1, point1, point2):
                    return False
                if is_between_two_points(intersection_point_2, point1, point2):
                    return False
    return True

def is_way_free_of_lines(point1 : Point, point2 : Point, forbidden_areas : List[Union[Circle, Line]]) -> bool:
    for area in forbidden_areas:
        if isinstance(area, Line):
            intersections = find_intersections_two_lines(area.p1, area.p2, point1, point2)

            if len(intersections) == 1:
                if is_between_two_points(intersections[0], point1, point2):
                    return False
    return True

def is_hitable(cue_ball_pos, ball_pos, forbidden_areas_list):
    dir = get_normalized_direction(ball_pos, cue_ball_pos)
    hitting_point = Point(cue_ball_pos.x + ROBOT_RADIUS * dir[0], cue_ball_pos.y + ROBOT_RADIUS * dir[1])
    return is_free_way(cue_ball_pos, hitting_point, forbidden_areas_list) and is_way_free_of_lines(cue_ball_pos, hitting_point, forbidden_areas_list)

def choose_ball_and_pocket_to_heat(table : Table, full_or_stripped = 0) -> List[Union[Ball, Pocket]]:
    closest_ball_to_white = ''
    shortest_distance = math.inf
    chosen_ball = ''
    chosen_pocket  = ''
    best_difficulty = math.inf
    cue_ball_pos = table.cue_ball.pos

    forbidden_areas_list = find_forbidden_areas(table, SAFETY_DISTANCE_BALL)

    my_balls = []
    if full_or_stripped == 0:
        my_balls = table.full_balls
    elif full_or_stripped == 1:
        my_balls = table.striped_balls
    else:
        my_balls = [table.black_ball]

    for ball in my_balls:
        ball_pos = ball.pos
        d1 = calc_distance(cue_ball_pos, ball_pos)
        if not closest_ball_to_white:
            closest_ball_to_white = ball
        elif shortest_distance > d1:
            closest_ball_to_white = ball
        if is_free_way(cue_ball_pos, ball_pos, forbidden_areas_list) and is_hitable(cue_ball_pos, ball_pos, forbidden_areas_list):
            for pocket in table.pockets:
                if is_free_way(ball_pos, pocket.pos, forbidden_areas_list):
                    d2 = calc_distance(ball_pos, pocket.pos)
                    theta = calc_theta(cue_ball_pos, ball_pos, pocket.pos)
                    diff = abs(calc_difficulty(d1, d2, theta))
                    if diff < best_difficulty:
                        best_difficulty = diff
                        chosen_ball = ball
                        chosen_pocket = pocket


    if chosen_ball == '':
        closest_pocket = ''
        closest_d = math.inf
        for pocket in table.pockets:
                d2 = calc_distance(closest_ball_to_white.pos, pocket.pos)
                if d2 < closest_d:
                    closest_d = d2
                    closest_pocket = pocket
        if closest_pocket == '':
            closest_pocket = table.pockets[0]
        return [closest_ball_to_white, closest_pocket]

    return [chosen_ball, chosen_pocket]

# ============================================================================
# Main
# ============================================================================
def generate_random_positions():
    return [
        (
            random.randint(int(BALL_RADIUS + ROBOT_LENGTH), int(TABLE_WIDTH - BALL_RADIUS)),
            random.randint(int(BALL_RADIUS + ROBOT_WIDTH), int(TABLE_LENGTH - BALL_RADIUS)),
        )
        for _ in range(16)
    ]

def format_input_positions(positions, ball_to_hit):
    lst_stripped_balls, lst_full_balls, white_ball, black_ball = positions
    unknown_balls = lst_stripped_balls[MAX_STRIPED_BALLS_NUMBER - 1:]
    lst_stripped_balls = lst_stripped_balls[:MAX_STRIPED_BALLS_NUMBER]
    unknown_balls += lst_full_balls[MAX_FULL_BALLS_NUMBER - 1:]
    lst_full_balls = lst_full_balls[:MAX_FULL_BALLS_NUMBER]
    if ball_to_hit == 0:
        lst_stripped_balls += unknown_balls
    else:
        lst_full_balls += unknown_balls
    return lst_stripped_balls, lst_full_balls, white_ball, black_ball

def main(input_positions, ball_to_hit = 0):
    lst_stripped_balls, lst_full_balls, white_ball, black_ball = format_input_positions(input_positions, ball_to_hit)
    table = initialise_table(lst_stripped_balls, lst_full_balls, white_ball, black_ball)

    t1 = time.time()
    chosen = choose_ball_and_pocket_to_heat(table, ball_to_hit)
    t2 = time.time()

    if chosen:
        path = table.find_shortest_path(chosen[0].get_pos())
        path = add_rotation_to_the_end_of_path(path, chosen[0])
        t3 = time.time()
        print(f"choose time: {t2-t1} \n path time: {t3-t2}")
        return [[lst_stripped_balls, lst_full_balls, white_ball, black_ball], [(chosen[0].pos.x,chosen[0].pos.y) , (chosen[1].pos.x, chosen[1].pos.y)], path]

    # else:
    #     path = table.find_shortest_path()
    #     path = add_rotation_to_the_end_of_path(path)
    #     t3 = time.time()
    #     print(f"choose time: {t2-t1} \n path time: {t3-t2}")
    #     return [[lst_stripped_balls, lst_full_balls, white_ball, black_ball], [] , path]


# ============================================================================
# Run
# ============================================================================
if __name__ == "__main__":
    input_positions = generate_random_positions()
    t = initialise_table(input_positions[0:8], input_positions[8:14], input_positions[14], input_positions[15])





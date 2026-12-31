import sys
import math
import random
import pygame
import simulation.find_path as fp

def cm_to_pixel(cm_value):
    return cm_value * 4

# --- Window & Interface ---
TITLE = "Ball Selector & Approved Graph Edges Visualization"
SCREEN_WIDTH = int(cm_to_pixel(fp.TABLE_WIDTH))
SCREEN_HEIGHT = int(cm_to_pixel(fp.TABLE_LENGTH))
BALL_DIAMETER = int(cm_to_pixel(fp.BALL_DIAMETER))
BALL_RADIUS = BALL_DIAMETER / 2

ROBOT_WIDTH = int(cm_to_pixel(fp.ROBOT_WIDTH))
ROBOT_LENGTH = int(cm_to_pixel(fp.ROBOT_LENGTH))

WHEEL_LENGTH_PX = cm_to_pixel(fp.WHEEL_LENGTH)
WHEEL_WIDTH_PX = cm_to_pixel(fp.WHEEL_WIDTH)

BALL_COUNT = 16
BACKGROUND_COLOR = (50, 50, 50)

def normalize_angle(angle):
    """מנרמל זווית לטווח [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi

def lerp_angle(start_angle, end_angle, t):
    """אינטרפולציה קצרה וחלקה בין שתי זוויות."""
    diff = normalize_angle(end_angle - start_angle)
    return normalize_angle(start_angle + diff * t)

def compute_robot_wheels_world(pos_x, pos_y, theta):
    """מחשב את מיקום 4 הגלגלים במערכת הקואורדינטות של השולחן סביב מרכז הרובוט."""
    half_l = fp.LENGTH_DISTANCE_BETWEEN_WHEELS / 2
    half_w = fp.WIDTH_DISTANCE_BETWEEN_WHEELS / 2

    local_offsets = [
        ( half_l,  half_w),
        ( half_l, -half_w),
        (-half_l,  half_w),
        (-half_l, -half_w),
    ]

    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    wheels = []
    for lx, ly in local_offsets:
        wx = pos_x + lx * cos_t - ly * sin_t
        wy = pos_y + lx * sin_t + ly * cos_t
        wheels.append((wx, wy))
    return wheels

def draw_rotated_rect(surface, color, center_x, center_y, width, height, angle_rad, border_width=0):
    """מצייר מלבן מסובב עבור גוף הרובוט והגלגלים."""
    rect_surf = pygame.Surface((int(width), int(height)), pygame.SRCALPHA)
    if border_width == 0:
        rect_surf.fill(color)
    else:
        pygame.draw.rect(rect_surf, color, (0, 0, int(width), int(height)), border_width)
    rotated = pygame.transform.rotate(rect_surf, -math.degrees(angle_rad))
    rect = rotated.get_rect(center=(center_x, center_y))
    surface.blit(rotated, rect.topleft)

def draw_safety_circles(screen, input_positions):
    """מצייר את מעגלי אזורי הבטיחות של הכדורים."""
    safety_r = cm_to_pixel(fp.BALL_RADIUS + fp.WHEEL_RADIUS)
    overlay = pygame.Surface((SCREEN_WIDTH, SCREEN_HEIGHT), pygame.SRCALPHA)
    for pos in input_positions[1:]:
        if pos != (0, 0):
            pygame.draw.circle(
                overlay,
                (255, 165, 0, 45),
                (int(cm_to_pixel(pos[0])), int(cm_to_pixel(pos[1]))),
                int(safety_r)
            )
            pygame.draw.circle(
                overlay,
                (255, 165, 0, 120),
                (int(cm_to_pixel(pos[0])), int(cm_to_pixel(pos[1]))),
                int(safety_r),
                1
            )
    screen.blit(overlay, (0, 0))

def draw_approved_edges(screen, edges):
    """מצייר את כל הקשתות שאושרו ונכנסו לגרף לפני בחירת המסלול."""
    if not edges:
        return
    edges_surf = pygame.Surface((SCREEN_WIDTH, SCREEN_HEIGHT), pygame.SRCALPHA)
    for edge in edges:
        p1 = (int(cm_to_pixel(edge.v1.point.x)), int(cm_to_pixel(edge.v1.point.y)))
        p2 = (int(cm_to_pixel(edge.v2.point.x)), int(cm_to_pixel(edge.v2.point.y)))
        pygame.draw.line(edges_surf, (80, 170, 255, 75), p1, p2, 1)
    screen.blit(edges_surf, (0, 0))

def generate_random_positions():
    return [
        (
            random.randint(int(fp.BALL_RADIUS + fp.ROBOT_LENGTH), int(fp.TABLE_WIDTH - fp.BALL_RADIUS)),
            random.randint(int(fp.BALL_RADIUS + fp.ROBOT_WIDTH), int(fp.TABLE_LENGTH - fp.BALL_RADIUS)),
        )
        for _ in range(16)
    ]

def extract_path_and_rotation(raw_path):
    """מפריד בין נקודות הנסיעה לבין פקודת הסיבוב הסופית (-1, angle)."""
    if raw_path == -9999 or not raw_path:
        return raw_path, False, 0.0

    path_list = list(raw_path)
    has_rotation = False
    target_theta = 0.0
    if len(path_list) >= 2 and path_list[-1][0] == -1:
        has_rotation = True
        target_theta = path_list[-1][1]
        # אם הזווית אצלך בדמעלות ולא ברדיאנים, החליפי לשורה הבאה:
        # target_theta = math.radians(path_list[-1][1])
        path_list = path_list[:-1]

    return path_list, has_rotation, target_theta

def main(input_positions, input_ball_to_hit, chosen, path):
    lst_stripped_balls, lst_full_balls, white_ball, black_ball = input_positions
    pygame.init()
    screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
    pygame.display.set_caption(TITLE)
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Arial", 16)

    table_image = pygame.image.load("simulation\\assets\\images\\table.png").convert_alpha()
    table_image = pygame.transform.scale(table_image, (SCREEN_WIDTH, SCREEN_HEIGHT))

    ball_images = []
    for i in range(1, BALL_COUNT + 1):
        ball_image = pygame.image.load(f"simulation\\assets\\images\\ball_{i}.png").convert_alpha()
        ball_image = pygame.transform.scale(ball_image, (BALL_DIAMETER, BALL_DIAMETER))
        ball_images.append(ball_image)

    edges = path[0]
    final_path, has_final_rotation, target_theta = extract_path_and_rotation(path[2])

    seg_index = 0
    t = 0.0
    rotating_at_end = False
    rot_t = 0.0
    rot_speed_rad_per_sec = math.radians(120.0)  # מהירות סיבוב במקום 🔁
    speed_cm_per_sec = 35.0
    paused = False
    show_safety = True
    show_wheel_tracks = True
    show_edges = True  # הצגת כל הקשתות המאושרות כברירת מחדל ✨

    game_on = True
    while game_on:
        dt = clock.tick(60) / 1000.0

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                game_on = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_r:
                    seg_index = 0
                    t = 0.0
                    rotating_at_end = False
                    rot_t = 0.0
                elif event.key == pygame.K_s:
                    show_safety = not show_safety
                elif event.key == pygame.K_t:
                    show_wheel_tracks = not show_wheel_tracks
                elif event.key == pygame.K_e:
                    show_edges = not show_edges
                elif event.key == pygame.K_n:
                    input_positions = generate_random_positions()
                    input_positions, chosen, path = fp.main([input_positions[0:8], input_positions[8:14], input_positions[14], input_positions[15]], input_ball_to_hit)
                    edges = path[0]
                    final_path, has_final_rotation, target_theta = extract_path_and_rotation(path[2])
                    seg_index = 0
                    t = 0.0
                    rotating_at_end = False
                    rot_t = 0.0

        screen.fill(BACKGROUND_COLOR)
        screen.blit(table_image, (0, 0))

        if show_safety:
            draw_safety_circles(screen, lst_stripped_balls + lst_full_balls + [black_ball])

        if show_edges:
            draw_approved_edges(screen, edges)

        for ball in lst_full_balls:
            if ball != (0, 0):
                screen.blit(ball_images[0], (cm_to_pixel(ball[0]) - BALL_RADIUS, cm_to_pixel(ball[1]) - BALL_RADIUS))

        for ball in lst_stripped_balls:
            if ball != (0, 0):
                screen.blit(ball_images[9], (cm_to_pixel(ball[0]) - BALL_RADIUS, cm_to_pixel(ball[1]) - BALL_RADIUS))

        screen.blit(ball_images[7], (cm_to_pixel(black_ball[0]) - BALL_RADIUS, cm_to_pixel(black_ball[1]) - BALL_RADIUS))
        screen.blit(ball_images[15], (cm_to_pixel(white_ball[0]) - BALL_RADIUS, cm_to_pixel(white_ball[1]) - BALL_RADIUS))

        if chosen:
            chosen_ball = chosen[0]
            chosen_pocket = chosen[1]
            pygame.draw.circle(screen, (0, 255, 0), (int(cm_to_pixel(chosen_ball[0])), int(cm_to_pixel(chosen_ball[1]))), int(BALL_RADIUS + 4), 2)
            pygame.draw.circle(screen, (255, 215, 0), (int(cm_to_pixel(chosen_pocket[0])), int(cm_to_pixel(chosen_pocket[1]))), int(BALL_RADIUS + 6), 3)

            pygame.draw.line(screen, (255, 0, 0),
                             (cm_to_pixel(white_ball[0]), cm_to_pixel(white_ball[1])),
                             (cm_to_pixel(chosen_ball[0]), cm_to_pixel(chosen_ball[1])), 2)
            pygame.draw.line(screen, (255, 0, 0),
                             (cm_to_pixel(chosen_ball[0]), cm_to_pixel(chosen_ball[1])),
                             (cm_to_pixel(chosen_pocket[0]), cm_to_pixel(chosen_pocket[1])), 2)

        if final_path != -9999 and len(final_path) > 1:
            for i in range(len(final_path) - 1):
                p1 = final_path[i]
                p2 = final_path[i + 1]
                pygame.draw.line(screen, (255, 255, 255),
                                 (cm_to_pixel(p1[0]), cm_to_pixel(p1[1])),
                                 (cm_to_pixel(p2[0]), cm_to_pixel(p2[1])), 3)

                if show_wheel_tracks:
                    w1 = compute_robot_wheels_world(p1[0], p1[1], 0)
                    w2 = compute_robot_wheels_world(p2[0], p2[1], 0)
                    pygame.draw.line(screen, (0, 220, 255), (cm_to_pixel(w1[0][0]), cm_to_pixel(w1[0][1])), (cm_to_pixel(w2[0][0]), cm_to_pixel(w2[0][1])), 1)
                    pygame.draw.line(screen, (0, 220, 255), (cm_to_pixel(w1[2][0]), cm_to_pixel(w1[2][1])), (cm_to_pixel(w2[2][0]), cm_to_pixel(w2[2][1])), 1)
                    pygame.draw.line(screen, (255, 100, 200), (cm_to_pixel(w1[1][0]), cm_to_pixel(w1[1][1])), (cm_to_pixel(w2[1][0]), cm_to_pixel(w2[1][1])), 1)
                    pygame.draw.line(screen, (255, 100, 200), (cm_to_pixel(w1[3][0]), cm_to_pixel(w1[3][1])), (cm_to_pixel(w2[3][0]), cm_to_pixel(w2[3][1])), 1)

            p_start = final_path[seg_index]
            p_end = final_path[seg_index + 1]
            seg_len = math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])

            if not paused:
                if not rotating_at_end:
                    if seg_len > 0:
                        t += (speed_cm_per_sec * dt) / seg_len
                        if t >= 1.0:
                            if seg_index < len(final_path) - 2:
                                seg_index += 1
                                t = 0.0
                            else:
                                t = 1.0
                                if has_final_rotation:
                                    rotating_at_end = True
                                    rot_t = 0.0
                    elif seg_index < len(final_path) - 2:
                        seg_index += 1
                        t = 0.0
                    elif has_final_rotation:
                        rotating_at_end = True
                        rot_t = 0.0
                else:
                    angle_diff = abs(normalize_angle(target_theta - 0.0))
                    duration = max(angle_diff / rot_speed_rad_per_sec, 1e-6)
                    rot_t = min(1.0, rot_t + dt / duration)

            if rotating_at_end:
                cur_x, cur_y = final_path[-1]
                cur_theta = lerp_angle(0.0, target_theta, rot_t)
            else:
                cur_x = p_start[0] + (p_end[0] - p_start[0]) * t
                cur_y = p_start[1] + (p_end[1] - p_start[1]) * t
                cur_theta = 0.0

            draw_rotated_rect(
                screen,
                (100, 200, 255, 80),
                cm_to_pixel(cur_x),
                cm_to_pixel(cur_y),
                ROBOT_LENGTH,
                ROBOT_WIDTH,
                cur_theta,
                border_width=0
            )
            draw_rotated_rect(
                screen,
                (255, 255, 255, 220),
                cm_to_pixel(cur_x),
                cm_to_pixel(cur_y),
                ROBOT_LENGTH,
                ROBOT_WIDTH,
                cur_theta,
                border_width=2
            )

            wheels = compute_robot_wheels_world(cur_x, cur_y, cur_theta)
            for idx, (wx, wy) in enumerate(wheels):
                wheel_color = (0, 220, 255, 255) if idx in (0, 2) else (255, 100, 200, 255)
                draw_rotated_rect(
                    screen,
                    wheel_color,
                    cm_to_pixel(wx),
                    cm_to_pixel(wy),
                    WHEEL_LENGTH_PX,
                    WHEEL_WIDTH_PX,
                    cur_theta,
                    border_width=0
                )
        else:
            msg = font.render("CANT FIND PATH", True, (255, 50, 50))
            screen.blit(msg, (10, 35))

        rot_status = f" | Rot: {math.degrees(target_theta):.1f}°" if has_final_rotation else ""
        info = font.render(
            f"Edges: {len(edges)}{rot_status} | SPACE: Pause | R: Restart | S: Safety | T: Tracks | E: Edges | N: New Board",
            True,
            (255, 255, 255)
        )
        screen.blit(info, (10, 10))

        pygame.display.update()

    pygame.quit()
    sys.exit()

if __name__ == '__main__':
    input_ball_to_hit = int(input(f"Enter what kind of ball you want to heat: 0 - full, 1 - striped, 2 - black: "))
    input_positions = generate_random_positions()
    input_positions, chosen, path = fp.main([input_positions[0:8], input_positions[8:14], input_positions[14], input_positions[15]],
                                            input_ball_to_hit)
    main(input_positions, input_ball_to_hit, chosen, path)
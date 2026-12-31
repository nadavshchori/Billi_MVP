import np_image_processing
import simulation.find_path 
import simulation.edge_vis
import webcam

def formate_path(path):
    output = ''
    for i in range(len(path)):
        if path[i][0] != -1:
            output += f"{path[i][0]} {path[i][1]} 0 "
        else:
            output += f"{path[i-1][0]} {path[i-1][1]} {path[i][1]}\n"
    return output

def main():
    input_ball_to_hit = int(input(f"Enter what kind of ball you want to hit: 0 - full, 1 - striped, 2 - black: "))
    img = webcam.main()
    #img = "captured_image.png"
    lst_stripped_balls, lst_full_balls, white_ball, black_ball = np_image_processing.main(img)
    balls = (lst_stripped_balls, lst_full_balls, white_ball, black_ball)
    positions, chosen, path = simulation.find_path.main(balls, input_ball_to_hit)
    simulation.edge_vis.main(positions, input_ball_to_hit, chosen, path)
    return formate_path(path)

if __name__ == '__main__':
    print(main())

